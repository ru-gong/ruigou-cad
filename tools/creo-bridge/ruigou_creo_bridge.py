#!/usr/bin/env python3
"""RuiGou Creo-to-STEP bridge for a trusted Windows workstation, Python 3.9+."""

import argparse
from contextlib import suppress
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import hmac
import json
import os
from pathlib import Path
import re
import shlex
import shutil
import socket
import stat
import subprocess
import sys
import tempfile
import threading
import time
from urllib.parse import unquote, urlsplit
from urllib.request import Request, urlopen
import zipfile
import zlib


VERSION = "1.0"
MAX_BYTES = 1024 ** 3
MAX_ENTRIES = 20000
CONVERSION_LOCK = threading.Lock()
MODEL = re.compile(r"(?P<logical>.+\.(?:asm|prt))(?:\.(?P<version>[0-9]+))?", re.I)
STEP = re.compile(r"(?P<logical>.+\.ste?p)(?:\.(?P<version>[0-9]+))?", re.I)
DEVICE = re.compile(r"(?:con|prn|aux|nul|conin\$|conout\$|(?:com|lpt)[1-9¹²³]) *(?:\..*)?", re.I)
CONFIG = """step_export_format {format}
step_export_ap214_asm_def_mode single_file
intf3d_out_extend_surface yes
"""


class BadUpload(Exception):
    pass


class ConversionError(Exception):
    pass


def discover_creo(override):
    if override:
        creo = Path(override).expanduser()
        if not creo.is_file():
            raise ValueError(f"找不到指定的 Creo 程序 {creo}")
    else:
        base = Path(os.environ.get("ProgramW6432") or os.environ.get("ProgramFiles")
                    or r"C:\Program Files") / "PTC"
        installs = [p for pattern in ("Creo */Parametric/bin/parametric.exe",
                                      "Creo */*/Parametric/bin/parametric.exe")
                    for p in base.glob(pattern) if p.is_file()]
        if not installs:
            return "", ""
        creo = max(installs, key=lambda p: tuple(map(int, re.findall(r"\d+", str(p)))))
    creo = creo.resolve()
    candidates = []
    if os.environ.get("PRO_COMM_MSG_EXE"):
        candidates.append(Path(os.environ["PRO_COMM_MSG_EXE"]))
    candidates.extend([creo.parent / "pro_comm_msg.exe",
                       creo.parent.parent.parent / "Common Files" / "x86e_win64"
                       / "obj" / "pro_comm_msg.exe"])
    comm = next((str(p.resolve()) for p in candidates if p.is_file()), "")
    if comm:
        os.environ["PRO_COMM_MSG_EXE"] = comm
    return str(creo), comm


def creoson_url(override):
    if override is not None:
        return override.rstrip("/")
    try:
        with socket.create_connection(("127.0.0.1", 9056), timeout=0.3):
            return "http://127.0.0.1:9056"
    except OSError:
        return ""


def health(args):
    url = creoson_url(args.creoson_url)
    if args.custom_cmd:
        backend = "custom_cli"
    elif url:
        backend = "creoson"
    elif args.creo_exe:
        backend = "vb_api_headless"
    else:
        backend = "unavailable"
    return dict(ok=backend != "unavailable", service="ruigou-creo-bridge", version=VERSION,
                creoDetected=bool(args.creo_exe), creoExecutable=args.creo_exe,
                commMsgExecutable=args.comm, creosonUrl=url, backend=backend,
                message="已检测到候选转换后端" if backend != "unavailable"
                else "服务已启动，未找到 Creo。请指定 --creo-exe 或配置其他转换后端。")


def validate_path(name):
    # ZIP paths are POSIX, but Windows also interprets drive prefixes, ADS,
    # device names, trailing spaces/dots and backslashes specially.
    if not name or re.search(r'[\x00-\x1f\\:*?"<>|]', name):
        raise BadUpload("非法 ZIP 路径")
    for part in name.split("/"):
        if not part or part.endswith((" ", ".")) or DEVICE.fullmatch(part):
            raise BadUpload("ZIP 中包含不安全的文件名")


def unpack_models(archive, work, root):
    validate_path(root)
    names = set()
    selected = None
    total = 0
    with zipfile.ZipFile(archive) as source:
        if len(source.infolist()) > MAX_ENTRIES:
            raise BadUpload("ZIP 中的文件数量超出限制")
        for entry in source.infolist():
            name = entry.orig_filename
            if name != entry.filename:
                raise BadUpload("非法 ZIP 文件名")
            validate_path(name[:-1] if entry.is_dir() else name)
            if stat.S_ISLNK(entry.external_attr >> 16) or entry.flag_bits & 1:
                raise BadUpload("不支持符号链接或加密文件")
            if entry.is_dir():
                continue
            if entry.compress_type not in (zipfile.ZIP_STORED, zipfile.ZIP_DEFLATED):
                raise BadUpload("仅支持 Store 和 Deflate 压缩方式")
            model = MODEL.fullmatch(name.rsplit("/", 1)[-1])
            if not model or (model["version"] and not 1 <= int(model["version"]) <= 999999):
                raise BadUpload("ZIP 仅允许包含原生装配和零件文件")
            logical = model["logical"].casefold()
            if logical in names:
                raise BadUpload("模型名冲突，每个逻辑模型只允许上传一个版本")
            names.add(logical)
            total += entry.file_size
            if total > MAX_BYTES:
                raise BadUpload("解压数据超过 1 GiB")

            # Resolve the exact relative root before flattening. Creo searches
            # by logical name in its working directory, even for nested parts.
            path = work / name.rsplit("/", 1)[-1]
            if path.resolve().parent != work or path.exists():
                raise BadUpload("非法模型路径或重复文件")
            with source.open(entry) as data, path.open("xb") as out:
                shutil.copyfileobj(data, out, 1024 ** 2)
            if path.stat().st_size != entry.file_size:
                raise BadUpload("ZIP 文件不完整")
            if name == root:
                selected = path
    if selected is None:
        raise BadUpload("X-Root-Model 未指向 ZIP 中的模型")
    return selected


def remaining(deadline):
    seconds = deadline - time.monotonic()
    if seconds <= 0:
        raise TimeoutError("转换超时")
    return seconds


def find_step(work):
    files = [p for p in work.iterdir() if STEP.fullmatch(p.name)
             and not p.is_symlink() and p.is_file()]
    if not files:
        raise ConversionError("没有生成 STEP 文件")
    if len({STEP.fullmatch(p.name)["logical"].casefold() for p in files}) > 1:
        raise ConversionError("生成了多个 STEP，请将导出选项设为单文件")
    step = max(files, key=lambda p: int(STEP.fullmatch(p.name)["version"] or 0))
    with step.open("rb") as data:
        if b"ISO-10303-21" not in data.read(4096):
            raise ConversionError("输出缺少 STEP 文件头")
    return step


def run_program(argv, work, deadline, env=None):
    # No shell. Input filenames are passed as data, never interpolated into
    # executable code. Keep verbose converter diagnostics on the server.
    with (work / "converter.log").open("w+b") as log:
        try:
            result = subprocess.run(argv, cwd=work, stdin=subprocess.DEVNULL,
                                    stdout=log, stderr=subprocess.STDOUT,
                                    timeout=remaining(deadline), env=env)
        except subprocess.TimeoutExpired as exc:
            raise TimeoutError("转换进程超时") from exc
        if result.returncode:
            log.seek(max(0, log.tell() - 2000))
            print(log.read().decode("utf-8", "replace"), file=sys.stderr)
        return result.returncode


def custom_command(value):
    # Parse the trusted command only once, before substituting upload paths.
    parts = shlex.split(value, posix=os.name != "nt")
    if os.name == "nt":
        parts = [s[1:-1] if s.startswith('"') and s.endswith('"') else s for s in parts]
    executable = shutil.which(parts[0]) if parts else None
    if not executable or Path(executable).suffix.lower() in (".cmd", ".bat"):
        raise ValueError("--custom-cmd 必须指定可执行程序，例如 ExchangerConv.exe")
    return [str(Path(executable).resolve()), *parts[1:]]


def custom_convert(command, root, deadline):
    values = dict(input=str(root), root=str(root), output=str(root.parent / "ruigou.stp"),
                  workdir=str(root.parent), logical=MODEL.fullmatch(root.name)["logical"])
    marker = re.compile(r"\{(input|root|output|workdir|logical)\}")
    argv = [command[0], *(marker.sub(lambda m: values[m[1]], s) for s in command[1:])]
    code = run_program(argv, root.parent, deadline)
    if code:
        raise ConversionError(f"外部转换程序退出码 {code}")


def creoson_convert(url, root, deadline):
    endpoint = url if url.endswith("/creoson") else url + "/creoson"
    session_id = None

    def call(command, function, **data):
        request = dict(command=command, function=function, data=data)
        if session_id:
            request["sessionId"] = session_id
        post = Request(endpoint, json.dumps(request).encode(), {"Content-Type": "application/json"})
        with urlopen(post, timeout=remaining(deadline)) as response:
            result = json.load(response)
        status = result["status"]
        if status["error"]:
            raise ConversionError(status.get("message") or f"{command}.{function} 失败")
        if not session_id:
            return result["sessionId"]
        return result.get("data") or {}

    session_id = call("connection", "connect")
    logical = MODEL.fullmatch(root.name)["logical"]
    try:
        # Never erase, overwrite or accidentally export the operator's models.
        if call("file", "list", file="*").get("files"):
            raise ConversionError("Creoson 会话中已有模型，请使用空闲专用会话")
        previous = call("creo", "pwd")["dirname"]
        call("creo", "cd", dirname=str(root.parent))
        try:
            call("file", "open", file=logical, display=False, activate=False)
            call("interface", "export_file", file=logical, type="STEP",
                 dirname=str(root.parent), filename="ruigou.stp", geom_flags="solids")
        finally:
            with suppress(Exception):
                call("file", "erase", file=logical, erase_children=True)
            call("creo", "cd", dirname=previous)
    finally:
        with suppress(Exception):
            call("connection", "disconnect")


# The VB API's CCpfc* factories are exposed as pfcls.pfc* COM ProgIDs.
# The command is constant, with the logical name and paths passed via env.
VB_API = r"""
$ErrorActionPreference = 'Stop'
[Console]::OutputEncoding = [Text.Encoding]::UTF8
try {
    $factory = New-Object -ComObject pfcls.pfcAsyncConnection
} catch {
    [Console]::Error.WriteLine($_.Exception.Message)
    exit 42
}
$conn = $null
$owned = $false
$previous = $null
try {
    try { $conn = $factory.Connect('', '', '.', 3) } catch { $conn = $null }
    if ($conn -and $conn.Session.ListModels().Count -gt 0) {
        $conn.Disconnect(5)
        $conn = $null
    }
    if (!$conn) {
        $cmd = '"' + $env:RG_CREO + '" -g:no_graphics -i:rpc_input'
        $conn = $factory.Start($cmd, '.')
        $owned = $true
    }
    $session = $conn.Session
    $previous = $session.GetCurrentDirectory()
    $session.ChangeDirectory($env:RG_WORK)
    try {
        $descriptor = (New-Object -ComObject pfcls.pfcModelDescriptor).CreateFromFileName($env:RG_MODEL)
        $model = $session.RetrieveModel($descriptor)
        if (!$model) { throw 'RetrieveModel returned no model' }
        $flags = (New-Object -ComObject pfcls.pfcGeometryFlags).Create()
        $flags.AsSolids = $true
        $EpfcEXPORT_ASM_SINGLE_FILE = 1
        $instructions = (New-Object -ComObject pfcls.pfcSTEP3DExportInstructions).Create(
            $EpfcEXPORT_ASM_SINGLE_FILE, $flags)
        try {
            $model.Export('ruigou.stp', $instructions)
        } catch {
            # Newer Creo versions may require the default 3D export profile.
            $model.ExportIntf3D('ruigou', $instructions.GetFileType(), '')
        }
    } finally {
        $session.EraseUndisplayedModels()
    }
} finally {
    if ($conn) {
        if ($owned) {
            $conn.End()
        } else {
            try {
                if ($previous) { $session.ChangeDirectory($previous) }
            } finally { $conn.Disconnect(5) }
        }
    }
}
"""


def vb_convert(creo, root, deadline):
    exe = shutil.which("powershell.exe")
    if not exe:
        return False
    env = dict(os.environ, RG_WORK=str(root.parent), RG_CREO=creo,
               RG_MODEL=MODEL.fullmatch(root.name)["logical"])
    code = run_program([exe, "-NoProfile", "-NonInteractive", "-STA", "-Command", VB_API],
                       root.parent, deadline, env)
    if code == 42:
        return False
    if code:
        raise ConversionError("Creo VB API 导出失败，请检查服务端日志、许可及导出配置")
    return True


# Trail dialog names vary between datecodes. A trusted local recording may
# replace this template. Only a restricted logical name is substituted.
TRAIL = """!trail file version No. 1800
~ Command `ProCmdModelOpen`
~ Update `file_open` `Inputname` `{model}`
~ Activate `file_open` `Open`
~ Command `ProCmdModelSaveAs`
~ Open `file_saveas` `type_option`
~ Select `file_saveas` `type_option` 1 `db_539`
~ Update `file_saveas` `Inputname` `ruigou.stp`
~ Activate `file_saveas` `OK`
~ Activate `intf_export` `OkPushBtn`
~ Close `main_dlg_cur` `main_dlg_cur`
~ Activate `UI Message Dialog` `yes`
"""


def trail_convert(creo, template, root, deadline):
    logical = MODEL.fullmatch(root.name)["logical"]
    if not re.fullmatch(r"[\w. -]+", logical):
        raise ConversionError("此文件名不支持 Trail 回放，请注册 VB API")
    print("未能创建 VB API COM 对象，尝试 Trail 回放。", flush=True)
    trail = root.parent / "export_trail.txt"
    trail.write_text(template.replace("{model}", logical), encoding="utf-8")
    code = run_program([creo, "-g:no_graphics", "-i:rpc_input", trail.name],
                       root.parent, deadline)
    if code:
        raise ConversionError(f"Creo Trail 退出码 {code}，请注册 VB API")
    # The Parametric launcher may exit before its child has written the file.
    while True:
        with suppress(ConversionError, PermissionError):
            step = find_step(root.parent)
            with step.open("rb") as stream:
                stream.seek(max(0, step.stat().st_size - 4096))
                if b"END-ISO-10303-21" in stream.read():
                    return
        time.sleep(min(0.5, remaining(deadline)))


def convert(args, root):
    deadline = time.monotonic() + args.timeout
    work = root.parent
    (work / "config.pro").write_text(CONFIG.format(format=args.step_format), encoding="ascii")
    backends = []
    if args.custom_cmd:
        backends.append(("CLI", lambda: custom_convert(args.custom_cmd, root, deadline)))
    url = creoson_url(args.creoson_url)
    if url:
        backends.append(("Creoson", lambda: creoson_convert(url, root, deadline)))
    if args.creo_exe:
        def native():
            if not vb_convert(args.creo_exe, root, deadline):
                trail_convert(args.creo_exe, args.trail, root, deadline)

        backends.append(("Creo", native))

    failures = []
    for name, run in backends:
        try:
            run()
            return find_step(work)
        except TimeoutError:
            raise
        except (ConversionError, ValueError, OSError, KeyError, TypeError, AttributeError) as exc:
            failures.append(f"{name}：{str(exc)[:300]}")
            # A failed attempt may have left partial output behind.
            for file in work.iterdir():
                if STEP.fullmatch(file.name) and file.is_file():
                    file.unlink()
    raise ConversionError("。".join(failures) or "未发现可用后端，请配置 --creo-exe 或 --custom-cmd")


class BridgeHandler(BaseHTTPRequestHandler):
    server_version = "RuiGouCreoBridge/" + VERSION
    timeout = 60

    def send_json(self, code, data):
        body = json.dumps(data, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if urlsplit(self.path).path != "/api/v1/health":
            return self.send_json(404, {"error": "接口不存在"})
        self.send_json(200, health(self.server.args))

    def do_POST(self):
        args = self.server.args
        if urlsplit(self.path).path != "/api/v1/convert-creo":
            return self.send_json(404, {"error": "接口不存在"})
        token = self.headers.get("X-RuiGou-Token", "").encode("latin1")
        if args.token and not hmac.compare_digest(token, args.token.encode("utf-8")):
            return self.send_json(403, {"error": "桥接令牌无效"})
        if self.headers.get_content_type() != "application/zip":
            return self.send_json(415, {"error": "请上传 application/zip"})
        size = self.headers.get("Content-Length", "")
        if (self.headers.get("Transfer-Encoding") or not re.fullmatch(r"[0-9]{1,12}", size)
                or int(size) == 0):
            return self.send_json(411, {"error": "请指定有效的 Content-Length"})
        if int(size) > MAX_BYTES:
            return self.send_json(413, {"error": "ZIP 超过 1 GiB"})
        if not CONVERSION_LOCK.acquire(blocking=False):
            return self.send_json(503, {"error": "Creo 正在转换其他工程，请稍后重试"})
        try:
            self.handle_upload(int(size))
        finally:
            CONVERSION_LOCK.release()

    def handle_upload(self, length):
        directory = Path(tempfile.mkdtemp(prefix="rg_creo_")).resolve()
        try:
            try:
                header = self.headers.get("X-Root-Model", "")
                root_name = unquote(header.encode("latin1").decode("utf-8"), errors="strict")
                with tempfile.TemporaryFile() as archive:
                    while length:
                        chunk = self.rfile.read(min(length, 1024 ** 2))
                        if not chunk:
                            raise BadUpload("ZIP 上传中断")
                        archive.write(chunk)
                        length -= len(chunk)
                    root = unpack_models(archive, directory, root_name)
            except (BadUpload, zipfile.BadZipFile, ValueError, NotImplementedError,
                    zlib.error, EOFError) as exc:
                return self.send_json(400, {"error": f"无效工程包：{exc}"})

            try:
                step = convert(self.server.args, root)
            except TimeoutError:
                return self.send_json(504, {"error": "转换超时，请检查许可、VB API 注册和 Creo 进程"})
            except ConversionError as exc:
                return self.send_json(502, {"error": str(exc)})

            with step.open("rb") as data:
                self.send_response(200)
                self.send_header("Content-Type", "model/step")
                self.send_header("Content-Length", str(step.stat().st_size))
                self.end_headers()
                shutil.copyfileobj(data, self.wfile, 1024 ** 2)
        except (ConnectionError, socket.timeout):
            self.log_message("客户端已断开或传输超时")
        except OSError as exc:
            self.log_error("I/O 错误 %s", exc)
            self.send_json(500, {"error": "无法读写转换文件，请检查磁盘空间及临时目录权限"})
        finally:
            try:
                shutil.rmtree(directory)
            except OSError as exc:
                self.log_error("无法完全清理工作目录 %s：%s", directory, exc)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1", help="局域网使用 --host 0.0.0.0")
    parser.add_argument("--port", type=int, default=18765)
    parser.add_argument("--token", default=os.getenv("RUIGOU_CREO_BRIDGE_TOKEN", ""))
    parser.add_argument("--creo-exe", default=os.getenv("CREO_PARAMETRIC_EXE"))
    parser.add_argument("--creoson-url", help="默认探测本机 9056 端口，传空字符串禁用")
    parser.add_argument("--custom-cmd", type=custom_command,
                        help="外部程序及参数，可用 {input} {output} {workdir} {logical}")
    parser.add_argument("--step-format", choices=["ap242_e1", "ap214_is"], default="ap242_e1")
    parser.add_argument("--trail-template", type=Path, help="本机录制的 UTF-8 Trail，使用 {model} 占位")
    parser.add_argument("--timeout", type=int, default=300, help="转换超时秒数")
    args = parser.parse_args()
    if args.timeout < 1 or not 0 <= args.port <= 65535:
        parser.error("请指定有效的端口及超时时间")
    try:
        args.creo_exe, args.comm = discover_creo(args.creo_exe)
        args.trail = args.trail_template.read_text("utf-8-sig") if args.trail_template else TRAIL
    except (ValueError, OSError) as exc:
        parser.error(str(exc))
    if "{model}" not in args.trail:
        parser.error("Trail 文件必须包含 {model}")
    if args.host not in ("127.0.0.1", "localhost") and not args.token:
        print("警告：未启用令牌，请仅在可信隔离网络使用并限制防火墙来源。")
    with ThreadingHTTPServer((args.host, args.port), BridgeHandler) as server:
        server.args = args
        print("Creo Parametric:", args.creo_exe or "未找到，请检查 --creo-exe")
        print("PRO_COMM_MSG_EXE:", args.comm or "未找到")
        print("转换后端:", health(args)["backend"])
        print(f"睿构 Creo 桥接服务 http://{args.host}:{server.server_port}  按 Ctrl+C 停止", flush=True)
        with suppress(KeyboardInterrupt):
            server.serve_forever()


if __name__ == "__main__":
    main()
