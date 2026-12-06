cmake_minimum_required(VERSION 3.24)
if(POLICY CMP0219)
    cmake_policy(SET CMP0219 NEW)
endif()

project(ug_nx_studio VERSION 4.2.0 LANGUAGES CXX)

enable_language(RC)
string(TIMESTAMP RG_BUILD_DATE "%Y%m%d" UTC)
find_package(Git QUIET)
if(Git_FOUND)
    execute_process(COMMAND "${GIT_EXECUTABLE}" --git-dir=.git rev-parse --short=7 HEAD
        WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}" OUTPUT_VARIABLE RG_GIT_HASH
        OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
endif()
if(NOT RG_GIT_HASH)
    set(RG_GIT_HASH "local")
endif()
set(RG_BUILD_ID "RG-${PROJECT_VERSION}-${RG_BUILD_DATE}-${RG_GIT_HASH}")
set(RG_ICON_PATH "${CMAKE_CURRENT_SOURCE_DIR}/apps/resources/rugong_cad.ico")
foreach(resource IN ITEMS rugong_cad rgcad_cli)
    configure_file(apps/resources/${resource}.rc.in generated/${resource}.rc @ONLY)
    set_source_files_properties("${CMAKE_CURRENT_BINARY_DIR}/generated/${resource}.rc"
        PROPERTIES OBJECT_DEPENDS "${RG_ICON_PATH}")
endforeach()
configure_file(cmake/rg_build_info.h.in generated/rg_build_info.h @ONLY)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_AUTOMOC ON)

if(MSVC)
    add_compile_options("$<$<COMPILE_LANGUAGE:CXX>:/utf-8;/EHsc;/MP;/W3;/wd4996;/wd4251;/wd4275;/wd26812>")
    add_compile_definitions(NOMINMAX WIN32_LEAN_AND_MEAN _CRT_SECURE_NO_WARNINGS _USE_MATH_DEFINES OCCT_NO_DEPRECATED _ENABLE_EXTENDED_ALIGNED_STORAGE)
endif()

# External dependencies paths (all on Z: or read-only toolchain)
set(UGNX_OCCT_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/deps/occt/opencascade-8.0.2-vc14-64" CACHE PATH "OCCT 8.0.2 root")
set(UGNX_VCPKG_INSTALLED "Z:/Supply Chain/eric/new-ug/cad-dev/out/build-msvc-release/vcpkg_installed/x64-windows-static-md" CACHE PATH "vcpkg static headers root")
set(UGNX_QT_ROOT "C:/Users/rea/Documents/rea/cad/tools/Qt/6.10.3/msvc2022_64" CACHE PATH "Qt 6.10.3 MSVC root")

find_package(Qt6 6.10.3 EXACT CONFIG REQUIRED
    COMPONENTS Core Gui Widgets OpenGL OpenGLWidgets PrintSupport Concurrent Test
    PATHS "${UGNX_QT_ROOT}"
    NO_DEFAULT_PATH
)

# OpenCASCADE 8.0.2 libraries (lean industrial kernel + XCAF/STEP/IGES/HLR/Defeaturing/Helix/Fillet/Shell)
set(OCCT_INCLUDE_DIR "${UGNX_OCCT_ROOT}/inc")
set(OCCT_LIB_DIR "${UGNX_OCCT_ROOT}/win64/vc14/lib")
set(OCCT_TOOLKITS
    TKernel TKMath TKG2d TKG3d TKGeomBase TKBRep
    TKGeomAlgo TKTopAlgo TKPrim TKBO TKBool TKShHealing
    TKFillet TKOffset TKFeat TKHelix TKHLR TKMesh
    TKDE TKXSBase TKDESTEP TKDEIGES TKDESTL TKDEOBJ TKRWMesh
    TKCDF TKLCAF TKCAF TKXCAF TKService
)
set(OCCT_IMPORT_LIBS "")
foreach(tk IN LISTS OCCT_TOOLKITS)
    list(APPEND OCCT_IMPORT_LIBS "${OCCT_LIB_DIR}/${tk}.lib")
endforeach()

# Core Headless CAD Engine Library (Core + Kernel + Sketch + FREC Feature + Assembly + Drafting)
add_library(ugnx_engine STATIC
    src/core/core_math_and_expressions.cpp
    src/core/brand_identity.cpp
    src/core/standards_db.cpp
    src/core/workspace_archive.cpp
    src/kernel/brep_and_tessellator.cpp
    src/kernel/modeling_ops.cpp
    src/kernel/sync_and_surface_ops.cpp
    src/kernel/sync_ops_ext.cpp
    src/kernel/sheet_metal_ops.cpp
    src/kernel/analysis_and_exchange.cpp
    src/sketch/sketch_entities_and_solver.cpp
    src/feature/part_document.cpp
    src/assembly/assembly_and_reuse.cpp
    src/drafting/drafting_engine.cpp
)

target_include_directories(ugnx_engine PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
    "${OCCT_INCLUDE_DIR}"
    "${UGNX_VCPKG_INSTALLED}/include"
)

target_include_directories(ugnx_engine PRIVATE "${CMAKE_CURRENT_BINARY_DIR}/generated")

target_link_libraries(ugnx_engine PUBLIC
    ${OCCT_IMPORT_LIBS}
    Qt6::Core
    Qt6::Gui
    Qt6::PrintSupport
    Qt6::Concurrent
)

# UG Horizon Industrial UI Library (Theme + Vector Icons + Block UI + OpenGL 3.3 Viewport + 2D Drafting Canvas + MainWindow)
add_library(ugnx_ui STATIC
    include/ugnx/ui/horizon_theme.h
    include/ugnx/ui/vector_icons.h
    include/ugnx/ui/command_registry.h
    include/ugnx/ui/block_ui_panel.h
    include/ugnx/ui/measure_controller.h
    include/ugnx/ui/measure_widgets.h
    include/ugnx/ui/viewport_3d.h
    include/ugnx/ui/drafting_canvas.h
    include/ugnx/ui/main_window.h
    include/ugnx/ui/ui_design_tokens.h
    include/ugnx/ui/ui_widgets.h
    include/ugnx/ui/viewport_hud.h
    include/ugnx/ui/ribbon_bar.h
    include/ugnx/ui/command_finder.h
    src/ui/theme_icons_commands.cpp
    src/ui/brand_art.cpp
    src/ui/about_dialog.cpp
    src/ui/block_ui_panel.cpp
    src/ui/measure_controller.cpp
    src/ui/measure_widgets.cpp
    src/ui/viewport_3d.cpp
    src/ui/drafting_canvas.cpp
    src/ui/main_window.cpp
    src/ui/ui_widgets.cpp
    src/ui/viewport_hud.cpp
    src/ui/ribbon_bar.cpp
    src/ui/command_finder.cpp
)

target_link_libraries(ugnx_ui PUBLIC
    ugnx_engine
    Qt6::Widgets
    Qt6::OpenGL
    Qt6::OpenGLWidgets
    opengl32
)

# Desktop Application: RuGong 3D CAD (WIN32 GUI executable + CLI automation flags)
add_executable(ug_nx_studio WIN32
    apps/ugnx_studio_main.cpp
    "${CMAKE_CURRENT_BINARY_DIR}/generated/rugong_cad.rc"
)
set_target_properties(ug_nx_studio PROPERTIES OUTPUT_NAME RuGongCAD)
target_link_libraries(ug_nx_studio PRIVATE ugnx_ui)

# Headless CLI & Journal Runner
add_executable(ug_nx_cli
    apps/ugnx_cli_main.cpp
    "${CMAKE_CURRENT_BINARY_DIR}/generated/rgcad_cli.rc"
)
add_executable(rg_icon_gen EXCLUDE_FROM_ALL apps/tools/rg_icon_gen.cpp)
target_link_libraries(rg_icon_gen PRIVATE ugnx_ui)

set_target_properties(ug_nx_cli PROPERTIES OUTPUT_NAME rgcad-cli)
target_link_libraries(ug_nx_cli PRIVATE ugnx_engine)

# Full End-to-End Automated Test Suite (GTest / QtTest across M1-M8)
enable_testing()
add_test(NAME brand_static_gate COMMAND powershell -NoProfile -ExecutionPolicy Bypass
    -File "${CMAKE_CURRENT_SOURCE_DIR}/scripts/check-brand.ps1" -Root "${CMAKE_CURRENT_SOURCE_DIR}" -Strict)
add_executable(ugnx_full_tests
    tests/ugnx_full_suite_test.cpp
)
target_link_libraries(ugnx_full_tests PRIVATE
    ugnx_ui
    Qt6::Test
    "${UGNX_VCPKG_INSTALLED}/lib/gtest.lib"
)
add_test(NAME ugnx_full_tests COMMAND ugnx_full_tests)

add_executable(ugnx_ux_tests
    tests/ux/ux_main.cpp
    tests/ux/ux_brand_test.cpp
    tests/ux/ux_wp1_test.cpp
    tests/ux/ux_wp2_test.cpp
    tests/ux/ux_wp3_test.cpp
    tests/ux/ux_wp4_test.cpp
    tests/ux/ux_wp5_test.cpp
)
target_link_libraries(ugnx_ux_tests PRIVATE
    ugnx_ui
    Qt6::Test
    "${UGNX_VCPKG_INSTALLED}/lib/gtest.lib"
)
add_test(NAME ugnx_ux_tests COMMAND ugnx_ux_tests)

add_executable(ugnx_v42_tests tests/v42_perf_and_measure_test.cpp)
target_link_libraries(ugnx_v42_tests PRIVATE ugnx_ui Qt6::Test "${UGNX_VCPKG_INSTALLED}/lib/gtest.lib")
add_test(NAME ugnx_v42_tests COMMAND ugnx_v42_tests)
