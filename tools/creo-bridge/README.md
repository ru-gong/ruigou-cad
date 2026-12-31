# 睿构 CAD · Creo 本机直读与可选 Windows 桥接

## 在 Mac 上直接打开

睿构默认用本机 `cadmpeg` 离线读取 Creo 工程，无需 Windows 或桥接服务。拖入工程目录、`.asm.12`、`.prt.27` 或 Creo View 包（`.pvz`、`.pvz.2` 等）即可。选定旧版文件时，睿构会固定该逻辑模型并取同名最高版本。**Creo View 包只支持本机直读。**

在「文件 → 导入 → Creo 导入设置」查看本机引擎版本和路径。若未检测到引擎，在终端运行 `brew install cadmpeg/tap/cadmpeg`，或在设置中填写已有程序的完整路径。默认模式和「仅本机离线直读」均不会在缺少引擎或解析失败时自动上传模型。打开已有 STEP 文件无需引擎或桥接服务。

**检查导入提示。** 当无法恢复精确几何时，睿构可能使用显示网格近似表面。装配缺件或只有基准的骨架零件可能被跳过。若无法解出顶层装配关系，零件可能按各自原始坐标叠放。请核对组件数量、位置和关键尺寸，避免直接用近似结果加工或判定干涉。需要原厂转换时，可按下文配置 Windows 服务。

## 在 Windows 上首次启动

1. 将本目录复制到 Windows 本地磁盘，例如 `C:\RuiGou\creo-bridge`。安装 64 位 Python 3.9 或更高版本，并确保命令提示符中 `python --version` 可用。脚本仅使用标准库。
2. 用计划运行服务的账户启动一次 Creo Parametric，确认许可有效、能打开测试装配、能导出单文件 STEP。安装中要包含 VB API 组件。在对应版本的 `Parametric\bin` 中找到 `vb_api_register.bat`，右键以管理员身份运行一次。之后请以普通用户运行桥接服务。
3. 退出交互式 Creo，双击 `start_creo_bridge.bat`。控制台会列出本机 IPv4 地址、检测到的程序和候选后端。默认仅监听 `http://127.0.0.1:18765`。保留窗口，按 Ctrl+C 停止。
4. 在同一台机器的浏览器打开 [健康检查](http://127.0.0.1:18765/api/v1/health)。`ok` 表示检测到了候选后端，`creoDetected` 只表示找到了程序。请再用一套已知组件数量的小装配验证许可、依赖关系、几何和层级。
5. 在睿构选择「文件 → 导入 → Creo 导入设置」，将解析模式切换为「远程 Windows Creo 原厂无头桥接」，填写服务根地址和令牌，点击「测试连接」并保存。打开 Creo 工程时，客户端会向该主机发送最新版本的装配和零件，由服务端调用 Creo Parametric 或其他转换程序导出单文件 STEP。

服务自动查找 `C:\Program Files\PTC\Creo *\Parametric\bin\parametric.exe` 以及对应的 `Common Files\x86e_win64\obj\pro_comm_msg.exe`。多版本共存或自定义目录时可在 **cmd.exe** 中指定路径。

```bat
cd /d C:\RuiGou\creo-bridge
set "CREO_PARAMETRIC_EXE=C:\Program Files\PTC\Creo 10.0.0.0\Parametric\bin\parametric.exe"
set "PRO_COMM_MSG_EXE=C:\Program Files\PTC\Creo 10.0.0.0\Common Files\x86e_win64\obj\pro_comm_msg.exe"
start_creo_bridge.bat
```

`--creo-exe "完整路径"` 优先于 `CREO_PARAMETRIC_EXE`。如果设置了 `PRO_COMM_MSG_EXE`，请确保它指向同一版本。参考 [PTC 的 VB API 环境说明](https://support.ptc.com/help/creo_toolkit/vbapi_pma/r13/usascii/creo_toolkit/user_guide/Getting_Started.html)。

## 局域网电脑与 Mac 上的 Parallels Desktop

**Windows 局域网电脑**。在服务端命令提示符中设置独立的长随机令牌，替换下列示例值后启动。可将 `0.0.0.0` 换为需要监听的本机 IPv4 地址。

```bat
set "RUIGOU_CREO_BRIDGE_TOKEN=REPLACE_WITH_YOUR_OWN_RANDOM_TOKEN"
start_creo_bridge.bat --host 0.0.0.0 --port 18765
```

仅允许指定客户端 IP 通过 Windows 防火墙访问该 TCP 端口。若控制台显示 `192.168.1.40`，在客户端填写 `http://192.168.1.40:18765` 和相同令牌。`--token` 也可设置令牌，命令行参数可能出现在进程列表中。令牌只校验转换请求。健康检查会显示安装路径。HTTP 明文传输令牌和模型，请在可信隔离网络或已加密隧道内使用，禁止将端口直接映射至公网。

**Parallels Desktop**。先确认虚拟机中的 Windows、处理器架构、Creo 版本及许可可实际完成手工导出。使用共享网络或桥接网络，在 Windows 虚拟机中按上面的局域网步骤启动服务，选择虚拟机网卡的 IPv4 地址。在 Mac 浏览器访问 `http://虚拟机IP:18765/api/v1/health`，再将同一根地址填入睿构。Mac 的 `127.0.0.1` 指向 Mac 本机。若无法连接，检查虚拟机是否挂起、IP 是否变化、Windows 防火墙的网络配置文件和来源限制。无需共享工程盘符。

## 命令行调用

环境变量 `RUIGOU_CREO_MODE` 可设为 `local`（默认本机直读）、`local_only`（仅本机）或 `remote`（远程桥接）。`RUIGOU_CADMPEG_EXE` 可指定本机程序路径。以下为 Mac 终端示例。

```sh
RUIGOU_CREO_MODE=local_only RUIGOU_CADMPEG_EXE=/opt/homebrew/bin/cadmpeg rgcad-cli --inspect ./dock
RUIGOU_CREO_MODE=local rgcad-cli --convert ./dock.pvz ./dock.step
```

`--creo-bridge <url>` 会为本次调用选择远程模式并指定服务地址，不修改已保存的设置。仅设置地址或令牌不会启用远程模式。对话框保存的令牌会写入当前用户的 QSettings，建议通过环境变量提供敏感令牌。

```sh
export RUIGOU_CREO_BRIDGE_URL=http://192.168.1.40:18765
export RUIGOU_CREO_BRIDGE_TOKEN=REPLACE_WITH_YOUR_OWN_RANDOM_TOKEN
RUIGOU_CREO_MODE=remote rgcad-cli --inspect ./dock
rgcad-cli --convert ./dock/dock.asm.12 ./dock.step --creo-bridge "$RUIGOU_CREO_BRIDGE_URL"
```

## Windows 服务端转换顺序和排查

1. **自定义程序**。用 `--custom-cmd` 指定受信任的本地程序和参数。示例 `start_creo_bridge.bat --custom-cmd "C:\CAD\convert.exe {input} {output}"` 适用于接受两个位置参数的程序。使用 ExchangerConv 等程序时请按其实际参数调整。`{input}` 是含版本后缀的绝对路径，`{output}` 是临时目录下 `ruigou.stp` 的绝对路径，`{logical}` 是去掉版本号的文件名，`{workdir}` 是工作目录。程序应同步写完单文件 STEP 并以 0 退出。服务不执行 shell 命令。
2. **Creoson**。默认探测本机 `127.0.0.1:9056`，也可传 `--creoson-url http://127.0.0.1:9056`。Creoson 及其连接的 Creo 必须能访问同一临时目录，建议均在本机运行，并保留一个没有加载模型的专用会话。详见 [Creoson JSON 接口](https://www.creoson.com/functions.html)。
3. **VB API**。PowerShell 尝试连接空闲 Creo，会话已有模型时改为启动独立的无图形进程。新进程的 `config.pro` 默认使用 `ap242_e1`，旧版本可加 `--step-format ap214_is`。已有会话沿用其导出配置，请预先设为单文件。参见 [PTC STEP 导出接口](https://support.ptc.com/help/creo_toolkit/vbapi_pma/r12/usascii/creo_toolkit/api/dita/t-pfcExport-STEP3DExportInstructions.html)。
4. **Trail 回放**。无法创建 VB API COM 对象时尝试内置回放。不同版本的对话框和无图形回放能力有差异。若回放停滞，优先检查 VB API 注册。也可在目标机器录制打开模型、另存为单文件 `ruigou.stp` 并退出的 Trail，把输入文件名替换为 `{model}`，保存为 UTF-8 后通过 `--trail-template "C:\CAD\export.txt"` 加载。只使用自己审核过的本地模板。

服务串行处理转换，繁忙时返回 503。`--timeout 300` 指定服务端转换等待秒数，大型装配请同时调大客户端超时。客户端取消会断开连接，已启动的 Creo 仍可能运行。异常超时后请检查残留进程、许可占用和控制台提示的未清理临时目录。

## 接口与工程边界

- `GET /api/v1/health` 返回 JSON，含服务版本、Creo 路径、通信程序、Creoson 地址和候选后端。
- `POST /api/v1/convert-creo` 使用 `application/zip` 和 `Content-Length`。`X-Root-Model` 是 ZIP 内以 `/` 分隔的相对路径，可用 UTF-8 百分号编码。客户端还发送 `X-Logical-Name`，服务端从实际根文件推导逻辑名。设置令牌后必须传入 `X-RuiGou-Token`。成功返回 `model/step`，失败返回包含 `error` 的 JSON。
- 远程转换会上传扫描范围内每个装配和零件的最高版本，包括选定总成未引用的模型。请使用专用工程目录。服务端接受最多 20,000 项、压缩和展开均不超过 1 GiB 的 ZIP，仅允许 `.asm`、`.prt` 和相应数字版本。为便于 Creo 检索依赖，服务按相对路径定位根文件，将模型平铺至独立临时目录并拒绝重名。请确保所有必需零件均已下载到工程内。
- 客户端从选定目录或模型的父目录开始，最多扫描四层子目录。同名模型按版本号、修改时间依次选择。依赖识别依据每个总成前 16 MiB 内的名称匹配，压缩或缺失的引用可能影响推荐结果。检测到多个独立总成时可手动选择，命令行默认取排名第一项。直接指定模型文件可以固定根模型。
- 输出支持 `.stp.1` 等版本后缀。同一用户的桌面端和命令行共用默认缓存目录，本机直读和远程桥接的 STEP 缓存分开存储。本机缓存会一并保存导入提示。缓存键包含转换方式、根模型及相关文件的相对路径、版本、大小、毫秒修改时间和首尾各 4 KiB 的 SHA-256 指纹。若只改动文件中段且其余字段不变，缓存仍可能命中。遇到这种情况或切换导出配置后，请在「Creo 导入设置」中清空缓存或临时关闭缓存再打开。
