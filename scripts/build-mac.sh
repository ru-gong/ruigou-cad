#!/usr/bin/env bash
# ==============================================================================
# RuiGou CAD (睿构三维 CAD) — macOS (Apple Silicon & Intel) Native Build Script
# Usage:
#   ./scripts/build-mac.sh              # Release build
#   ./scripts/build-mac.sh --debug      # Debug build
#   ./scripts/build-mac.sh --test       # Build + run brand gate & test suites
#   ./scripts/build-mac.sh --package    # Build self-contained RuiGouCAD.app bundle
#   ./scripts/build-mac.sh --run        # Build + launch RuiGouCAD immediately
# ==============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJ_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

BUILD_TYPE="Release"
RUN_TESTS=0
PACKAGE_APP=0
LAUNCH_APP=0

for arg in "$@"; do
    case "$arg" in
        --debug)   BUILD_TYPE="Debug" ;;
        --test)    RUN_TESTS=1 ;;
        --package) PACKAGE_APP=1 ;;
        --run)     LAUNCH_APP=1 ;;
        -h|--help)
            sed -n '2,10p' "$0"
            exit 0
            ;;
        *)
            echo "Unknown option: $arg" >&2
            exit 1
            ;;
    esac
done

if ! command -v brew >/dev/null 2>&1; then
    echo "Error: Homebrew is required on macOS (https://brew.sh)." >&2
    exit 1
fi

BREW_PREFIX="$(brew --prefix)"
if CADMPEG_BIN="$(command -v cadmpeg)"; then
    echo "Offline Creo reader: ${CADMPEG_BIN}"
else
    echo "Tip: brew install cadmpeg/tap/cadmpeg enables offline native Creo folder opening"
fi

MISSING_PKGS=()
for formula in cmake ninja qt opencascade eigen nlohmann-json googletest; do
    if [[ ! -d "${BREW_PREFIX}/opt/${formula}" ]]; then
        MISSING_PKGS+=("$formula")
    fi
done

if (( ${#MISSING_PKGS[@]} > 0 )); then
    echo "=== Installing missing Homebrew dependencies: ${MISSING_PKGS[*]} ==="
    brew install "${MISSING_PKGS[@]}"
fi

if [[ ! -e "${BREW_PREFIX}/opt/opencascade/lib/libTKHelix.dylib" ]]; then
    echo "=== Upgrading OpenCASCADE to 8.x (TKHelix required) ==="
    brew upgrade opencascade
fi

python3 "${SCRIPT_DIR}/check-brand.py" --root "${PROJ_ROOT}" --strict

BUILD_DIR="${PROJ_ROOT}/out/build-mac-$(echo "${BUILD_TYPE}" | tr '[:upper:]' '[:lower:]')"
BUNDLE_FLAG="OFF"
if (( PACKAGE_APP == 1 )); then
    BUNDLE_FLAG="ON"
fi

echo "=== Configuring RuiGou CAD (${BUILD_TYPE}) in ${BUILD_DIR} ==="
cmake -S "${PROJ_ROOT}" -B "${BUILD_DIR}" -G Ninja \
    -DCMAKE_BUILD_TYPE="${BUILD_TYPE}" \
    -DRG_MACOS_BUNDLE="${BUNDLE_FLAG}"

echo "=== Building RuiGou CAD Targets ==="
cmake --build "${BUILD_DIR}" --parallel

if (( RUN_TESTS == 1 )); then
    echo "=== Running CTest Suites ==="
    ctest --test-dir "${BUILD_DIR}" --output-on-failure
fi

if (( PACKAGE_APP == 1 )); then
    APP_BUNDLE="${BUILD_DIR}/RuiGouCAD.app"
    MACDEPLOYQT="${BREW_PREFIX}/opt/qt/bin/macdeployqt"
    if [[ -x "${MACDEPLOYQT}" && -d "${APP_BUNDLE}" ]]; then
        echo "=== Bundling Qt & OpenCASCADE frameworks into ${APP_BUNDLE} ==="
        "${MACDEPLOYQT}" "${APP_BUNDLE}" -always-overwrite
    fi
    echo "=== Packaged macOS App Bundle: ${APP_BUNDLE} ==="
fi

if (( LAUNCH_APP == 1 )); then
    if [[ -d "${BUILD_DIR}/RuiGouCAD.app" ]]; then
        open "${BUILD_DIR}/RuiGouCAD.app"
    else
        "${BUILD_DIR}/RuiGouCAD"
    fi
fi
