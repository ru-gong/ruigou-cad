param(
    [switch]$RunTests,
    [switch]$PackageRelease,
    [string]$ToolchainRoot = 'C:\Users\rea\Documents\rea\cad'
)

$ErrorActionPreference = 'Stop'
# Windows PowerShell 5.1 reads BOM-less scripts in the system code page.
$productZh = [regex]::Unescape('\u777F\u6784\u4E09\u7EF4 CAD') # 睿构三维 CAD
$projRoot = Split-Path -Parent $PSScriptRoot
$outRoot = Join-Path $projRoot 'out'
$buildDir = Join-Path $outRoot 'build-release'
$tmpDir = Join-Path $outRoot 'tmp'
New-Item -ItemType Directory -Force -Path $outRoot, $buildDir, $tmpDir | Out-Null

# Load pinned MSVC 14.44 + WinSDK 10.0.26100 + Qt 6.10.3 environment
$origTemp = $env:TEMP
$origTmp = $env:TMP
. (Join-Path $ToolchainRoot 'build\v143-17.14.45\local-v143-env.ps1')

# Keep compiler/linker temp files isolated inside project out\tmp
$env:TEMP = $tmpDir
$env:TMP = $tmpDir

$cmakeExe = Join-Path $ToolchainRoot '.venv\Lib\site-packages\cmake\data\bin\cmake.exe'
$ctestExe = Join-Path $ToolchainRoot '.venv\Lib\site-packages\cmake\data\bin\ctest.exe'
$ninjaExe = Join-Path $ToolchainRoot '.venv\Scripts\ninja.exe'
$windeployqt = Join-Path $ToolchainRoot 'tools\Qt\6.10.3\msvc2022_64\bin\windeployqt.exe'
$msvcRedistDir = Join-Path $ToolchainRoot 'build\v143-17.14.45\tools\VC\Redist\MSVC\14.44.35112\x64'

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

Write-Host "=== Configuring $productZh (RuiGou CAD) (Release) in $buildDir ==="
& $cmakeExe -S $projRoot -B $buildDir -G Ninja `
    -DCMAKE_MAKE_PROGRAM="$($ninjaExe.Replace('\','/'))" `
    "-DCMAKE_RC_COMPILER=$(((Get-Command rc.exe -ErrorAction Stop).Source).Replace('\','/'))" `
    -DCMAKE_BUILD_TYPE=Release
if ($LASTEXITCODE -ne 0) { throw "CMake configure failed ($LASTEXITCODE)" }

# Refresh the icon before either executable compiles its Windows resources.
& $cmakeExe --build $buildDir --target rg_icon_gen -j 16
if ($LASTEXITCODE) { throw "Icon generator build failed ($LASTEXITCODE)" }
$previousPath = $env:PATH
try {
    $env:PATH = (Split-Path -Parent $windeployqt) + ';' + $previousPath
    & (Join-Path $buildDir 'rg_icon_gen.exe') (Join-Path $projRoot 'apps/resources/ruigou_cad.ico')
    if ($LASTEXITCODE) { throw "Icon generation failed ($LASTEXITCODE)" }
} finally {
    $env:PATH = $previousPath
}

Write-Host "=== Building $productZh (RuiGou CAD) Targets ==="
& $cmakeExe --build $buildDir -j 16
if ($LASTEXITCODE -ne 0) { throw "Build failed ($LASTEXITCODE)" }

function Stage-RuntimeDlls {
    param([string]$TargetDir)
    # 1. MSVC 14.44 CRT + Explicit Qt6 PrintSupport/Concurrent/Network DLLs
    Copy-Item (Join-Path $msvcRedistDir 'Microsoft.VC143.CRT\*.dll') -Destination $TargetDir -Force
    Copy-Item -LiteralPath (Join-Path $msvcRedistDir 'Microsoft.VC143.OpenMP\vcomp140.dll') -Destination $TargetDir -Force
    foreach ($qtDll in @('Qt6PrintSupport.dll','Qt6Concurrent.dll','Qt6Network.dll')) {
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
function Deploy-QtRuntime([string]$TargetDir) {
    & $windeployqt --release --no-translations --no-system-d3d-compiler --no-opengl-sw (Join-Path $TargetDir 'RuiGouCAD.exe') | Out-Null
    if ($LASTEXITCODE) { throw "Qt deployment failed ($LASTEXITCODE)" }
    # Keep the supported offscreen test/CLI platform available under qt.conf as well.
    $offscreen = Join-Path $ToolchainRoot 'tools\Qt\6.10.3\msvc2022_64\plugins\platforms\qoffscreen.dll'
    Copy-Item -LiteralPath $offscreen -Destination (Join-Path $TargetDir 'platforms') -Force
    $icu = Join-Path $TargetDir 'icuuc.dll'
    if ((Test-Path -LiteralPath $icu) -and (Get-Item -LiteralPath $icu).Length -lt 100KB) {
        Remove-Item -LiteralPath $icu -Force
    }
}
Deploy-QtRuntime $buildDir
Copy-Item (Join-Path $ToolchainRoot 'tools\Qt\6.10.3\msvc2022_64\bin\Qt6Test.dll') -Destination $buildDir -Force -ErrorAction SilentlyContinue

if ($RunTests) {
    Write-Host "=== Running UX Acceptance Test Suite ==="
    New-Item -ItemType Directory -Force -Path $tmpDir | Out-Null
    $env:TEMP = $tmpDir
    $env:TMP = $tmpDir
    $env:QT_QPA_PLATFORM = 'windows'
    & (Join-Path $buildDir 'ugnx_ux_tests.exe')
    if ($LASTEXITCODE -ne 0) { throw "UX test suite failed ($LASTEXITCODE)" }

    Write-Host "=== Running Full $productZh (RuiGou CAD) Test Suite ==="
    & (Join-Path $buildDir 'ugnx_full_tests.exe')
    if ($LASTEXITCODE -ne 0) { throw "Test suite failed ($LASTEXITCODE)" }
    Write-Host "=== Running v4.2 Measurement and Performance Tests ==="
    & (Join-Path $buildDir 'ugnx_v42_tests.exe')
    if ($LASTEXITCODE) { throw "v4.2 suite failed ($LASTEXITCODE)" }
    Write-Host "=== Running Business Scenario Tests ==="
    & (Join-Path $buildDir 'ugnx_business_tests.exe')
    if ($LASTEXITCODE -ne 0) { throw "Business scenario suite failed ($LASTEXITCODE)" }

    # Run the static brand gate and any other registered tests exactly once.
    & $ctestExe --test-dir $buildDir --output-on-failure --no-tests=error -E '^ugnx_(ux|full|v42|business)_tests$'
    if ($LASTEXITCODE) { throw "CTest failed ($LASTEXITCODE)" }
}

if ($PackageRelease) {
    $cmakeContent = [IO.File]::ReadAllText((Join-Path $projRoot 'CMakeLists.txt'), [Text.Encoding]::UTF8)
    $verMatch = [regex]::Match($cmakeContent, 'project\(\s*ug_nx_studio\s+VERSION\s+([0-9]+\.[0-9]+\.[0-9]+)')
    $projVer = if ($verMatch.Success) { $verMatch.Groups[1].Value } else { '4.2.1' }
    $pkgName = "RuiGouCAD-$projVer-win64"
    $pkgDir = Join-Path $outRoot $pkgName
    New-Item -ItemType Directory -Force -Path $pkgDir | Out-Null
    Get-Process -Name RuiGouCAD, rgcad-cli -ErrorAction SilentlyContinue |
        Where-Object { $_.Path -like "*\$pkgName\*" } | Stop-Process -Force
    $usedFallbackStage = $false
    $stageCleanupRoot = $null
    try {
        foreach ($exe in 'RuiGouCAD.exe', 'rgcad-cli.exe') {
            Copy-Item -LiteralPath (Join-Path $buildDir $exe) -Destination $pkgDir -Force
        }
    } catch {
        Write-Warning "Primary folder $pkgDir has an executable open on SMB; staging clean archive and $pkgName-latest folder."
        $usedFallbackStage = $true
        $stageCleanupRoot = Join-Path $tmpDir ("pkg-" + [guid]::NewGuid())
        $pkgDir = Join-Path $stageCleanupRoot $pkgName
        New-Item -ItemType Directory -Force -Path $pkgDir | Out-Null
        foreach ($exe in 'RuiGouCAD.exe', 'rgcad-cli.exe') {
            Copy-Item -LiteralPath (Join-Path $buildDir $exe) -Destination $pkgDir -Force
        }
    }
    $bridgeDir = Join-Path $pkgDir 'tools\creo-bridge'
    New-Item -ItemType Directory -Force -Path $bridgeDir | Out-Null
    Copy-Item -Path (Join-Path $buildDir 'tools\creo-bridge\*') -Destination $bridgeDir -Force
    Stage-RuntimeDlls $pkgDir
    Deploy-QtRuntime $pkgDir
    if (!(Test-Path -LiteralPath (Join-Path $pkgDir 'vcomp140.dll'))) {
        throw 'FreeImage requires the x64 VC++ OpenMP runtime (vcomp140.dll).'
    }
    [IO.File]::WriteAllText((Join-Path $pkgDir 'qt.conf'),
        "[Paths]`r`nPrefix = .`r`nPlugins = .`r`n", [Text.Encoding]::ASCII)
    $launcher = @(
        '@echo off',
        'setlocal',
        'set "QT_PLUGIN_PATH="',
        'set "QT_QPA_PLATFORM_PLUGIN_PATH="',
        'set "QML2_IMPORT_PATH="',
        'pushd "%~dp0" >nul 2>&1',
        'if exist "RuiGouCAD.exe" (',
        '    start "" "RuiGouCAD.exe" %*',
        ') else (',
        '    start "" "%~dp0RuiGouCAD.exe" %*',
        ')',
        'popd >nul 2>&1'
    ) -join "`r`n"
    $launcherZh = [regex]::Unescape('\u542F\u52A8') + " $productZh.bat"
    foreach ($name in 'Launch-RuiGou-CAD.bat', $launcherZh) {
        [IO.File]::WriteAllText((Join-Path $pkgDir $name), $launcher + "`r`n", [Text.Encoding]::ASCII)
    }
    $legalNotice = [regex]::Unescape('\u7248\u6743\u4E0E\u8BB8\u53EF\u58F0\u660E.txt')
    foreach ($notice in $legalNotice, 'THIRD-PARTY-NOTICES.txt') {
        Copy-Item -LiteralPath (Join-Path $projRoot "apps/resources/$notice") -Destination $pkgDir -Force
    }
    $zipPath = Join-Path $outRoot "$pkgName.zip"
    # Explicit UTF-8 entry names preserve both Chinese filenames on other Windows locales.
    Add-Type -AssemblyName System.IO.Compression.FileSystem
    $stagedZip = Join-Path $outRoot ("$pkgName-" + [guid]::NewGuid() + ".zip")
    try {
        [AppContext]::SetSwitch('Switch.System.IO.Compression.ZipFile.UseBackslash', $false)
        [IO.Compression.ZipFile]::CreateFromDirectory($pkgDir, $stagedZip,
            [IO.Compression.CompressionLevel]::Optimal, $true, [Text.Encoding]::UTF8)
        Move-Item -LiteralPath $stagedZip -Destination $zipPath -Force
        if ($usedFallbackStage) {
            $latestDir = Join-Path $outRoot "$pkgName-latest"
            if (Test-Path -LiteralPath $latestDir) { Remove-Item -LiteralPath $latestDir -Recurse -Force }
            Copy-Item -LiteralPath $pkgDir -Destination $latestDir -Recurse -Force
            Write-Host "=== Staged live unlocked directory: $latestDir ==="
        }
    } finally {
        if (Test-Path -LiteralPath $stagedZip) { Remove-Item -LiteralPath $stagedZip -Force }
        if ($stageCleanupRoot -and (Test-Path -LiteralPath $stageCleanupRoot)) {
            Remove-Item -LiteralPath $stageCleanupRoot -Recurse -Force
        }
    }
    Write-Host "=== Packaged $zipPath ($([math]::Round((Get-Item $zipPath).Length / 1MB, 2)) MB) ==="
}
