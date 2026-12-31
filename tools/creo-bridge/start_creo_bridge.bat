@echo off
setlocal
chcp 65001 >nul
set "PYTHONUTF8=1"
echo.
echo   睿构 CAD   Creo 无头转换服务
echo   默认仅限本机 http://127.0.0.1:18765
echo   局域网模式请加入 --host 0.0.0.0 并配置令牌及防火墙。
echo   本机 IPv4 候选地址如下，端口如有修改请替换 18765。
powershell.exe -NoProfile -NonInteractive -Command "Get-NetIPAddress -AddressFamily IPv4 -AddressState Preferred | Where-Object { $_.IPAddress -notmatch '^(127\.|169\.254\.)' } | ForEach-Object { '    http://' + $_.IPAddress + ':18765  ' + $_.InterfaceAlias }"
echo.
echo   首次使用请在 Creo 的 Parametric\bin 目录以管理员身份运行 vb_api_register.bat。
echo   服务将在下方显示检测到的 Creo 路径，按 Ctrl+C 停止。
echo.
where python >nul 2>nul
if errorlevel 1 (
    echo 找不到 python。请安装 64 位 Python 3.9 或更高版本并勾选 Add Python to PATH。
    pause
    exit /b 1
)
python "%~dp0ruigou_creo_bridge.py" %*
set "RESULT=%ERRORLEVEL%"
if not "%RESULT%"=="0" pause
exit /b %RESULT%
