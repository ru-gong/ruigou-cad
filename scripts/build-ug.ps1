param(
    [switch]$RunTests,
    [switch]$PackageRelease,
    [string]$ToolchainRoot = 'C:\Users\rea\Documents\rea\cad'
)

$ErrorActionPreference = 'Stop'
$projRoot = Split-Path -Parent $PSScriptRoot
$outRoot = Join-Path $projRoot 'out'
$buildDir = Join-Path $outRoot 'build-release'
$tmpDir = Join-Path $outRoot 'tmp'
New-Item -ItemType Directory -Force -Path $outRoot, $buildDir, $tmpDir | Out-Null

# Load pinned MSVC 14.44 + WinSDK 10.0.26100 + Qt 6.10.3 environment
$origTemp = $env:TEMP
$origTmp = $env:TMP
. (Join-Path $ToolchainRoot 'build\v143-17.14.45\local-v143-env.ps1')

# Redirect compiler/linker temp files onto Z: so C: disk space is preserved
$env:TEMP = $tmpDir
$env:TMP = $tmpDir

$cmakeExe = Join-Path $ToolchainRoot '.venv\Lib\site-packages\cmake\data\bin\cmake.exe'
$ctestExe = Join-Path $ToolchainRoot '.venv\Lib\site-packages\cmake\data\bin\ctest.exe'
$ninjaExe = Join-Path $ToolchainRoot '.venv\Scripts\ninja.exe'
$windeployqt = Join-Path $ToolchainRoot 'tools\Qt\6.10.3\msvc2022_64\bin\windeployqt.exe'
$msvcRuntimeDir = Join-Path $ToolchainRoot 'build\g5-15d5836a6a\msvc-runtime'

$occtBin = Join-Path $projRoot 'deps\occt\opencascade-8.0.2-vc14-64\win64\vc14\bin'
$tpRoot  = Join-Path $projRoot 'deps\occt\3rdparty-vc14-64'
$tpBins  = @(
    (Join-Path $tpRoot 'tbb-2021.13.0-x64\bin'),
    (Join-Path $tpRoot 'jemalloc-vc14-64\bin'),
    (Join-Path $tpRoot 'freetype-2.13.3-x64\bin'),
    (Join-Path $tpRoot 'freeimage-3.18.0-x64\bin'),
    (Join-Path $tpRoot 'ffmpeg-3.3.4-64\bin'),
    (Join-Path $tpRoot 'openvr-1.14.15-64\bin\win64'),
    (Join-Path $tpRoot 'angle-gles2-2.1.0-vc14-64\bin'),
    (Join-Path $tpRoot 'zlib-1.2.8-vc14-64\bin'),
    (Join-Path $tpRoot 'lzma-5.2.2-vc14-64\bin'),
    (Join-Path $tpRoot 'draco-1.4.1-vc14-64\bin')
)

Write-Host "=== Configuring UG NX Studio (Release) on Z: ==="
& $cmakeExe -S $projRoot -B $buildDir -G Ninja `
    -DCMAKE_MAKE_PROGRAM="$($ninjaExe.Replace('\','/'))" `
    -DCMAKE_BUILD_TYPE=Release
if ($LASTEXITCODE -ne 0) { throw "CMake configure failed ($LASTEXITCODE)" }

Write-Host "=== Building UG NX Studio Targets ==="
& $cmakeExe --build $buildDir -j 16
if ($LASTEXITCODE -ne 0) { throw "Build failed ($LASTEXITCODE)" }

function Stage-RuntimeDlls {
    param([string]$TargetDir)
    # 1. MSVC 14.44 CRT + Explicit Qt6 PrintSupport/Concurrent DLLs
    if (Test-Path $msvcRuntimeDir) {
        Copy-Item (Join-Path $msvcRuntimeDir '*.dll') -Destination $TargetDir -Force
    }
    foreach ($qtDll in @('Qt6PrintSupport.dll','Qt6Concurrent.dll')) {
        $qSrc = Join-Path $ToolchainRoot "tools\Qt\6.10.3\msvc2022_64\bin\$qtDll"
        if (Test-Path $qSrc) { Copy-Item $qSrc -Destination $TargetDir -Force }
    }
    # 2. Required OCCT 8.0.2 TK*.dlls
    $tks = @(
        'TKernel','TKMath','TKG2d','TKG3d','TKGeomBase','TKBRep',
        'TKGeomAlgo','TKTopAlgo','TKPrim','TKBO','TKBool','TKShHealing',
        'TKFillet','TKOffset','TKFeat','TKHelix','TKHLR','TKMesh',
        'TKDE','TKXSBase','TKDESTEP','TKDEIGES','TKDESTL','TKDEOBJ','TKRWMesh',
        'TKCDF','TKLCAF','TKCAF','TKVCAF','TKXCAF','TKService','TKV3d'
    )
    foreach ($tk in $tks) {
        $dll = Join-Path $occtBin "$tk.dll"
        if (Test-Path $dll) { Copy-Item $dll -Destination $TargetDir -Force }
    }
    # 3. Required 3rdparty DLLs (exclude debug DLLs)
    foreach ($b in $tpBins) {
        if (Test-Path $b) {
            Get-ChildItem $b -Filter '*.dll' | Where-Object { $_.Name -notmatch '_debug\.dll$' } | ForEach-Object {
                Copy-Item $_.FullName -Destination $TargetDir -Force
            }
        }
    }
}

Remove-Item (Join-Path $buildDir '*_debug.dll') -Force -ErrorAction SilentlyContinue
Stage-RuntimeDlls -TargetDir $buildDir
& $windeployqt --release --no-translations --no-system-d3d-compiler --no-opengl-sw (Join-Path $buildDir 'ug_nx_studio.exe') | Out-Null
Copy-Item (Join-Path $ToolchainRoot 'tools\Qt\6.10.3\msvc2022_64\bin\Qt6Test.dll') -Destination $buildDir -Force -ErrorAction SilentlyContinue

if ($RunTests) {
    Write-Host "=== Running UX Acceptance Test Suite ==="
    $env:TEMP = $origTemp
    $env:TMP = $origTmp
    $env:QT_QPA_PLATFORM = 'windows'
    & (Join-Path $buildDir 'ugnx_ux_tests.exe')
    if ($LASTEXITCODE -ne 0) { throw "UX test suite failed ($LASTEXITCODE)" }

    Write-Host "=== Running Full UG NX Studio Test Suite ==="
    & (Join-Path $buildDir 'ugnx_full_tests.exe')
    if ($LASTEXITCODE -ne 0) { throw "Test suite failed ($LASTEXITCODE)" }
}

if ($PackageRelease) {
    Stop-Process -Name ug_nx_studio, ug_nx_cli -Force -ErrorAction SilentlyContinue
    Start-Sleep -Milliseconds 300
    foreach ($dirName in @('UG-NX-Studio-v2.0', 'UG-NX-Studio-v3.0', 'UG-NX-Studio-v4.0')) {
        $pkgDir = Join-Path $outRoot $dirName
        New-Item -ItemType Directory -Force -Path $pkgDir | Out-Null
        Copy-Item (Join-Path $buildDir 'ug_nx_studio.exe') -Destination $pkgDir -Force
        Copy-Item (Join-Path $buildDir 'ug_nx_cli.exe') -Destination $pkgDir -Force
        Stage-RuntimeDlls -TargetDir $pkgDir
        & $windeployqt --release --no-translations --no-system-d3d-compiler --no-opengl-sw (Join-Path $pkgDir 'ug_nx_studio.exe') | Out-Null
        $innerBat = @(
            '@echo off',
            'setlocal EnableExtensions',
            'set "APP_DIR=%~dp0"',
            'if "%APP_DIR:~-1%"=="\" set "APP_DIR=%APP_DIR:~0,-1%"',
            'powershell.exe -NoProfile -ExecutionPolicy Bypass -Command "$psi = New-Object System.Diagnostics.ProcessStartInfo; $psi.FileName = Join-Path $env:APP_DIR ''ug_nx_studio.exe''; $psi.WorkingDirectory = $env:APP_DIR; $psi.UseShellExecute = $false; [void][System.Diagnostics.Process]::Start($psi)"',
            'exit /b 0'
        ) -join "`r`n"
        [System.IO.File]::WriteAllBytes((Join-Path $pkgDir 'Launch-UG-NX-Studio.bat'), [System.Text.Encoding]::ASCII.GetBytes($innerBat + "`r`n"))
    }

    $pkgV4 = Join-Path $outRoot 'UG-NX-Studio-v4.0'
    $zipPath = Join-Path $outRoot 'UG-NX-Studio-Windows-x64-Standalone.zip'
    if (Test-Path $zipPath) { Remove-Item -Force $zipPath }
    & tar.exe -a -cf $zipPath -C $pkgV4 .
    $sizeMB = [math]::Round((Get-Item $zipPath).Length / 1MB, 2)
    Write-Host "=== Packaged Standalone Release v4.0: $zipPath ($sizeMB MB) ==="
}
