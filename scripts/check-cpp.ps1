param(
    [Parameter(Mandatory=$true)][string[]]$SourceFiles,
    [string]$ToolchainRoot = 'C:\Users\rea\Documents\rea\cad'
)

$ErrorActionPreference = 'Stop'
$projRoot = Split-Path -Parent $PSScriptRoot
$tmpDir = Join-Path $projRoot 'out\tmp'
New-Item -ItemType Directory -Force -Path $tmpDir | Out-Null

. (Join-Path $ToolchainRoot 'build\v143-17.14.45\local-v143-env.ps1')
$env:TEMP = $tmpDir
$env:TMP = $tmpDir

$qtInc = Join-Path $ToolchainRoot 'tools\Qt\6.10.3\msvc2022_64\include'
$occtInc = Join-Path $projRoot 'deps\occt\opencascade-8.0.2-vc14-64\inc'
$vcpkgInc = Join-Path $projRoot 'deps\vcpkg_installed\x64-windows-static-md\include'
if (-not (Test-Path -LiteralPath $vcpkgInc)) {
    $vcpkgInc = Join-Path (Split-Path -Parent $projRoot) 'cad-dev\out\build-msvc-release\vcpkg_installed\x64-windows-static-md\include'
}
$projInc = Join-Path $projRoot 'include'
$genInc  = Join-Path $projRoot 'out\build-release\generated'

$incArgs = @(
    "/I$projInc",
    "/I$genInc",
    "/I$occtInc",
    "/I$vcpkgInc",
    "/I$qtInc",
    "/I$qtInc\QtCore",
    "/I$qtInc\QtGui",
    "/I$qtInc\QtWidgets",
    "/I$qtInc\QtOpenGL",
    "/I$qtInc\QtOpenGLWidgets",
    "/I$qtInc\QtPrintSupport",
    "/I$qtInc\QtConcurrent",
    "/I$qtInc\QtNetwork",
    "/I$qtInc\QtTest"
)

$defArgs = @(
    '/DNOMINMAX',
    '/DWIN32_LEAN_AND_MEAN',
    '/D_CRT_SECURE_NO_WARNINGS',
    '/D_USE_MATH_DEFINES',
    '/DOCCT_NO_DEPRECATED',
    '/D_ENABLE_EXTENDED_ALIGNED_STORAGE',
    '/DNDEBUG',
    '/DQT_NO_DEBUG'
)

foreach ($src in $SourceFiles) {
    $fullPath = if ([System.IO.Path]::IsPathRooted($src)) { $src } else { Join-Path $projRoot $src }
    if (-not (Test-Path -LiteralPath $fullPath -PathType Leaf)) {
        throw "C++ input file not found: $fullPath"
    }
    Write-Host "=== Type-checking $fullPath ==="
    & cl.exe /nologo /Zs /TP /std:c++20 /Zc:__cplusplus /permissive- /utf-8 /EHsc /MD /W3 /wd4996 /wd4251 /wd4275 /wd26812 @defArgs @incArgs $fullPath
    if ($LASTEXITCODE -ne 0) {
        throw "Syntax/type check failed for $fullPath (exit $LASTEXITCODE)"
    }
}
Write-Host "=== All checked files passed C++20 type-checking cleanly! ==="
