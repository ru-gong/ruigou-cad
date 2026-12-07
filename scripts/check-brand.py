#!/usr/bin/env python3
"""Cross-platform brand static gate (macOS / Linux / Windows mirror of check-brand.ps1)."""

import argparse
import pathlib
import re
import sys


TOKEN_RE = re.compile(
    r"//[^\r\n]*|/\*.*?\*/|"
    r'R"(?P<delimiter>[^\s()\\]{0,16})\((?P<raw>.*?)\)\1"|'
    r'"(?P<literal>(?:[^"\\]|\\.)*)"|'
    r"'(?:[^'\\\r\n]|\\.)*'",
    re.DOTALL,
)


def main() -> int:
    parser = argparse.ArgumentParser(description="Verify zero legacy brand strings in C++ string literals.")
    parser.add_argument("--root", type=pathlib.Path, default=pathlib.Path(__file__).resolve().parent.parent)
    parser.add_argument("--strict", action="store_true")
    args = parser.parse_args()

    root: pathlib.Path = args.root.resolve()
    allowlist_path = root / "scripts" / "brand-allowlist.txt"
    allowed = [
        line.strip()
        for line in allowlist_path.read_text(encoding="utf-8").splitlines()
        if line.strip() and not line.lstrip().startswith("#")
    ]
    strip_re = re.compile("|".join(allowed)) if allowed else None

    pattern = r"(?<![a-zA-Z0-9_])(UG|NX)(?![a-zA-Z0-9_])|UGNX|NX ?STUDIO|NX Studio|(?i:Siemens|Unigraphics|Teamcenter|西门子)"
    if args.strict:
        pattern += r"|WAVE"
    forbidden_re = re.compile(pattern)

    count = 0
    for directory in ("src", "include", "apps"):
        dir_path = root / directory
        if not dir_path.exists():
            continue
        for file_path in sorted(dir_path.rglob("*")):
            if not file_path.is_file():
                continue
            if not (file_path.name.endswith(".cpp") or file_path.name.endswith(".h") or file_path.name.endswith(".rc.in")):
                continue
            source = file_path.read_text(encoding="utf-8")
            for match in TOKEN_RE.finditer(source):
                val = match.group("literal")
                if val is None:
                    val = match.group("raw")
                if val is None:
                    continue
                cleaned = strip_re.sub("", val) if strip_re else val
                if forbidden_re.search(cleaned):
                    line_no = 1 + source[: match.start()].count("\n")
                    print(f"{file_path}:{line_no}: {val.strip()}")
                    count += 1

    print(f"brand gate: {count} violations")
    return 1 if count else 0


if __name__ == "__main__":
    sys.exit(main())
