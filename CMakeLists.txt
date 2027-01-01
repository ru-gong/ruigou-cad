cmake_minimum_required(VERSION 3.24)
if(POLICY CMP0219)
    cmake_policy(SET CMP0219 NEW)
endif()

project(ug_nx_studio VERSION 4.2.1 LANGUAGES CXX)

option(RG_MACOS_BUNDLE "Build RuiGouCAD as a macOS .app bundle" OFF)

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

set(RG_APP_WIN_RESOURCES "")
set(RG_CLI_WIN_RESOURCES "")
if(WIN32)
    enable_language(RC)
    set(RG_ICON_PATH "${CMAKE_CURRENT_SOURCE_DIR}/apps/resources/ruigou_cad.ico")
    foreach(resource IN ITEMS ruigou_cad rgcad_cli)
        configure_file(apps/resources/${resource}.rc.in generated/${resource}.rc @ONLY)
        set_source_files_properties("${CMAKE_CURRENT_BINARY_DIR}/generated/${resource}.rc"
            PROPERTIES OBJECT_DEPENDS "${RG_ICON_PATH}")
    endforeach()
    set(RG_APP_WIN_RESOURCES "${CMAKE_CURRENT_BINARY_DIR}/generated/ruigou_cad.rc")
    set(RG_CLI_WIN_RESOURCES "${CMAKE_CURRENT_BINARY_DIR}/generated/rgcad_cli.rc")
endif()
configure_file(cmake/rg_build_info.h.in generated/rg_build_info.h @ONLY)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_AUTOMOC ON)

if(MSVC)
    add_compile_options("$<$<COMPILE_LANGUAGE:CXX>:/utf-8;/EHsc;/MP;/W3;/wd4996;/wd4251;/wd4275;/wd26812>")
    add_compile_definitions(NOMINMAX WIN32_LEAN_AND_MEAN _CRT_SECURE_NO_WARNINGS _USE_MATH_DEFINES OCCT_NO_DEPRECATED _ENABLE_EXTENDED_ALIGNED_STORAGE)
else()
    add_compile_options("$<$<COMPILE_LANGUAGE:CXX>:-Wall;-Wextra;-Wno-unused-parameter;-Wno-deprecated-declarations;-Wno-missing-field-initializers>")
    add_compile_definitions(_USE_MATH_DEFINES OCCT_NO_DEPRECATED)
    if(APPLE)
        add_compile_definitions(GL_SILENCE_DEPRECATION)
    endif()
endif()

# OpenCASCADE 8.x toolkits (lean industrial kernel + XCAF/STEP/IGES/HLR/Defeaturing/Helix/Fillet/Shell)
set(OCCT_TOOLKITS
    TKernel TKMath TKG2d TKG3d TKGeomBase TKBRep
    TKGeomAlgo TKTopAlgo TKPrim TKBO TKBool TKShHealing
    TKFillet TKOffset TKFeat TKHelix TKHLR TKMesh
    TKDE TKXSBase TKDESTEP TKDEIGES TKDESTL TKDEOBJ TKRWMesh
    TKCDF TKLCAF TKCAF TKXCAF TKService
)

find_package(Threads REQUIRED)

if(WIN32)
    # Windows pinned toolchain & prebuilt OCCT / vcpkg static dependencies (100% local self-contained)
    set(UGNX_OCCT_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/deps/occt/opencascade-8.0.2-vc14-64" CACHE PATH "OCCT 8.0.2 root")
    set(_UGNX_DEFAULT_VCPKG "${CMAKE_CURRENT_SOURCE_DIR}/deps/vcpkg_installed/x64-windows-static-md")
    if(NOT EXISTS "${_UGNX_DEFAULT_VCPKG}/include")
        set(_UGNX_DEFAULT_VCPKG "${CMAKE_CURRENT_SOURCE_DIR}/../cad-dev/out/build-msvc-release/vcpkg_installed/x64-windows-static-md")
    endif()
    set(UGNX_VCPKG_INSTALLED "${_UGNX_DEFAULT_VCPKG}" CACHE PATH "vcpkg static headers root")
    set(UGNX_QT_ROOT "C:/Users/rea/Documents/rea/cad/tools/Qt/6.10.3/msvc2022_64" CACHE PATH "Qt 6.10.3 MSVC root")

    find_package(Qt6 6.10.3 EXACT CONFIG REQUIRED
        COMPONENTS Core Gui Widgets OpenGL OpenGLWidgets PrintSupport Concurrent Network Test
        PATHS "${UGNX_QT_ROOT}"
        NO_DEFAULT_PATH
    )

    set(OCCT_INCLUDE_DIR "${UGNX_OCCT_ROOT}/inc")
    set(OCCT_LIB_DIR "${UGNX_OCCT_ROOT}/win64/vc14/lib")
    set(OCCT_IMPORT_LIBS "")
    foreach(tk IN LISTS OCCT_TOOLKITS)
        list(APPEND OCCT_IMPORT_LIBS "${OCCT_LIB_DIR}/${tk}.lib")
    endforeach()
    set(EXTRA_HEADER_DIRS "${OCCT_INCLUDE_DIR}" "${UGNX_VCPKG_INSTALLED}/include")
    set(PLATFORM_GL_LIBS opengl32)
    set(GTEST_LINK_LIBS "${UGNX_VCPKG_INSTALLED}/lib/gtest.lib")
else()
    # macOS (Apple Silicon / Intel Homebrew) & Linux discovery
    if(APPLE)
        foreach(brew_root IN ITEMS "/opt/homebrew" "/usr/local")
            foreach(pkg IN ITEMS "qt" "qt@6" "opencascade" "eigen" "nlohmann-json" "googletest")
                if(EXISTS "${brew_root}/opt/${pkg}")
                    list(APPEND CMAKE_PREFIX_PATH "${brew_root}/opt/${pkg}")
                endif()
            endforeach()
            if(EXISTS "${brew_root}/include")
                list(APPEND EXTRA_HEADER_DIRS "${brew_root}/include")
            endif()
            if(EXISTS "${brew_root}/include/eigen3")
                list(APPEND EXTRA_HEADER_DIRS "${brew_root}/include/eigen3")
            endif()
        endforeach()
    endif()

    find_package(Qt6 CONFIG REQUIRED
        COMPONENTS Core Gui Widgets OpenGL OpenGLWidgets PrintSupport Concurrent Network Test
    )
    find_package(OpenCASCADE CONFIG REQUIRED)
    list(APPEND EXTRA_HEADER_DIRS "${OpenCASCADE_INCLUDE_DIR}")
    set(OCCT_IMPORT_LIBS ${OCCT_TOOLKITS})

    find_package(Eigen3 CONFIG QUIET)
    if(EIGEN3_INCLUDE_DIR)
        list(APPEND EXTRA_HEADER_DIRS "${EIGEN3_INCLUDE_DIR}")
    elseif(EXISTS "/usr/include/eigen3")
        list(APPEND EXTRA_HEADER_DIRS "/usr/include/eigen3")
    endif()
    find_package(nlohmann_json CONFIG QUIET)
    find_package(OpenGL REQUIRED)
    set(PLATFORM_GL_LIBS OpenGL::GL)

    find_package(GTest CONFIG QUIET)
    if(TARGET GTest::gtest)
        set(GTEST_LINK_LIBS GTest::gtest)
    else()
        find_package(GTest REQUIRED)
        set(GTEST_LINK_LIBS ${GTEST_LIBRARIES})
        list(APPEND EXTRA_HEADER_DIRS ${GTEST_INCLUDE_DIRS})
    endif()
endif()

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
    src/kernel/creo_bridge.cpp
    src/kernel/creo_cache.cpp
    src/kernel/creo_cgf.cpp
    src/kernel/creo_cgf_patch.cpp
    src/kernel/creo_cgf_polygon.cpp
    src/kernel/creo_cgf_graph.cpp
    src/kernel/creo_cgf_surface.cpp
    src/kernel/creo_local.cpp
    src/kernel/creo_psb.cpp
    src/kernel/creo_tessellation.cpp
    src/sketch/sketch_entities_and_solver.cpp
    src/feature/part_document.cpp
    src/feature/sketch_placement.cpp
    src/assembly/assembly_and_reuse.cpp
    src/drafting/drafting_engine.cpp
)

target_include_directories(ugnx_engine PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
    ${EXTRA_HEADER_DIRS}
)

target_include_directories(ugnx_engine PRIVATE "${CMAKE_CURRENT_BINARY_DIR}/generated")

target_link_libraries(ugnx_engine PUBLIC
    ${OCCT_IMPORT_LIBS}
    Qt6::Core
    Qt6::Gui
    Qt6::PrintSupport
    Qt6::Concurrent
    Qt6::Network
    Threads::Threads
)
if(TARGET Eigen3::Eigen)
    target_link_libraries(ugnx_engine PUBLIC Eigen3::Eigen)
endif()
if(TARGET nlohmann_json::nlohmann_json)
    target_link_libraries(ugnx_engine PUBLIC nlohmann_json::nlohmann_json)
endif()

# Industrial UI Library (Theme + Vector Icons + Block UI + OpenGL 3.3 Viewport + 2D Drafting Canvas + MainWindow)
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
    src/ui/creo_dialogs.cpp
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
    ${PLATFORM_GL_LIBS}
)

# Desktop Application: RuiGou CAD (WIN32 GUI executable / macOS app + CLI automation flags)
set(RG_EXE_PLATFORM_FLAG "")
if(WIN32)
    set(RG_EXE_PLATFORM_FLAG WIN32)
elseif(APPLE AND RG_MACOS_BUNDLE)
    set(RG_EXE_PLATFORM_FLAG MACOSX_BUNDLE)
endif()

add_executable(ug_nx_studio ${RG_EXE_PLATFORM_FLAG}
    apps/ugnx_studio_main.cpp
    ${RG_APP_WIN_RESOURCES}
)
set_target_properties(ug_nx_studio PROPERTIES OUTPUT_NAME RuiGouCAD)
if(APPLE AND RG_MACOS_BUNDLE)
    set_target_properties(ug_nx_studio PROPERTIES
        MACOSX_BUNDLE_GUI_IDENTIFIER "studio.rugong.ruigoucad"
        MACOSX_BUNDLE_BUNDLE_NAME "RuiGou CAD"
        MACOSX_BUNDLE_BUNDLE_VERSION "${PROJECT_VERSION}"
        MACOSX_BUNDLE_SHORT_VERSION_STRING "${PROJECT_VERSION}"
        MACOSX_BUNDLE_COPYRIGHT "Copyright (C) 2026 RuGong Studio"
    )
endif()
target_link_libraries(ug_nx_studio PRIVATE ugnx_ui)

# Keep the deployable Windows service available from the bridge settings dialog.
set(RG_BRIDGE_FILES
    tools/creo-bridge/ruigou_creo_bridge.py
    tools/creo-bridge/start_creo_bridge.bat
    tools/creo-bridge/README.md
)
if(APPLE AND RG_MACOS_BUNDLE)
    target_sources(ug_nx_studio PRIVATE ${RG_BRIDGE_FILES})
    set_source_files_properties(${RG_BRIDGE_FILES} PROPERTIES
        MACOSX_PACKAGE_LOCATION "Resources/tools/creo-bridge")
else()
    foreach(bridge_file IN LISTS RG_BRIDGE_FILES)
        configure_file("${bridge_file}" "${CMAKE_CURRENT_BINARY_DIR}/${bridge_file}" COPYONLY)
    endforeach()
endif()

# Headless CLI & Journal Runner
add_executable(ug_nx_cli
    apps/ugnx_cli_main.cpp
    ${RG_CLI_WIN_RESOURCES}
)
add_executable(rg_icon_gen EXCLUDE_FROM_ALL apps/tools/rg_icon_gen.cpp)
target_link_libraries(rg_icon_gen PRIVATE ugnx_ui)

set_target_properties(ug_nx_cli PROPERTIES OUTPUT_NAME rgcad-cli)
target_link_libraries(ug_nx_cli PRIVATE ugnx_engine)

# Full End-to-End Automated Test Suite (GTest / QtTest across M1-M8)
enable_testing()
if(WIN32)
    add_test(NAME brand_static_gate COMMAND powershell -NoProfile -ExecutionPolicy Bypass
        -File "${CMAKE_CURRENT_SOURCE_DIR}/scripts/check-brand.ps1" -Root "${CMAKE_CURRENT_SOURCE_DIR}" -Strict)
else()
    find_package(Python3 COMPONENTS Interpreter QUIET)
    if(Python3_Interpreter_FOUND)
        add_test(NAME brand_static_gate COMMAND "${Python3_EXECUTABLE}"
            "${CMAKE_CURRENT_SOURCE_DIR}/scripts/check-brand.py" --root "${CMAKE_CURRENT_SOURCE_DIR}" --strict)
    endif()
endif()

add_executable(ugnx_full_tests
    tests/ugnx_full_suite_test.cpp
)
target_link_libraries(ugnx_full_tests PRIVATE
    ugnx_ui
    Qt6::Test
    ${GTEST_LINK_LIBS}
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
    tests/ux/ux_sketch_placement_test.cpp
)
target_link_libraries(ugnx_ux_tests PRIVATE
    ugnx_ui
    Qt6::Test
    ${GTEST_LINK_LIBS}
)
add_test(NAME ugnx_ux_tests COMMAND ugnx_ux_tests)

add_executable(ugnx_v42_tests tests/v42_perf_and_measure_test.cpp)
target_link_libraries(ugnx_v42_tests PRIVATE ugnx_ui Qt6::Test ${GTEST_LINK_LIBS})
add_test(NAME ugnx_v42_tests COMMAND ugnx_v42_tests)

add_executable(ugnx_business_tests tests/business_scenarios_test.cpp)
target_link_libraries(ugnx_business_tests PRIVATE ugnx_ui Qt6::Test ${GTEST_LINK_LIBS})
add_dependencies(ugnx_business_tests ug_nx_cli)
add_test(NAME ugnx_business_tests COMMAND ugnx_business_tests)
