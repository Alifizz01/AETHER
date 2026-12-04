cmake_minimum_required(VERSION 3.21)
project(aether_studio LANGUAGES CXX)  # the version is the top-level project version

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)

find_package(Qt6 6.2 REQUIRED COMPONENTS Core Gui Widgets Svg Network SerialPort)

# Windows: the .rc file puts app_icon.ico into the exe (Explorer, taskbar).
set(AETHER_WIN_RC "")
if(WIN32)
    enable_language(RC)
    set(AETHER_WIN_RC resources/app.rc)
    set_source_files_properties(resources/app.rc PROPERTIES OBJECT_DEPENDS
        "${CMAKE_CURRENT_SOURCE_DIR}/resources/app_icon.ico")
endif()

# The repo's missions folder: the fallback when no `missions` folder lies next to the exe.
get_filename_component(AETHER_MISSIONS_PATH "${CMAKE_CURRENT_SOURCE_DIR}/../missions" ABSOLUTE)

add_executable(aether_studio WIN32
    src/main.cpp
    src/theme.cpp
    src/mainwindow.cpp
    src/toolstrip.cpp
    src/blockcanvas.cpp
    src/propertyinspector.cpp
    src/plotwidget.cpp
    src/scopewidget.cpp
    src/diagnosticviewer.cpp
    src/forcediagram.cpp
    src/paramtable.cpp
    src/paths.cpp
    src/vehiclemodel.cpp
    src/multirotor_model.cpp
    src/plane_model.cpp
    src/vtol_model.cpp
    src/session.cpp
    src/studio.cpp
    src/selftest.cpp
    src/selftest_studies.cpp
    src/selftest_bench.cpp
    src/selftest_serial.cpp
    src/selftest_bridge.cpp
    src/study.hpp
    src/studytab.cpp
    src/studies.cpp
    src/studies_maps.cpp
    src/missionstudy.cpp
    src/campaign.cpp
    src/analysiscontroller.cpp
    src/benchchannel.cpp
    src/benchstatus.cpp
    src/jogbutton.cpp
    src/benchlink.cpp
    src/serialbench.cpp
    src/benchserver.cpp
    src/shadowrun.cpp
    src/hardwarecontroller.cpp
    resources/resources.qrc
    ${AETHER_WIN_RC})

target_link_libraries(aether_studio PRIVATE aether_sim aether_analysis aether_hardware
    Qt6::Core Qt6::Gui Qt6::Widgets Qt6::Svg Qt6::Network Qt6::SerialPort)
# The self-test runs the firmware's own bridge logic (core of firmware/bench_bridge) on the PC.
if(TARGET aether_bridge_core)
    target_link_libraries(aether_studio PRIVATE aether_bridge_core)
    target_compile_definitions(aether_studio PRIVATE AETHER_HAVE_BRIDGE_CORE=1)
endif()
target_compile_definitions(aether_studio PRIVATE
    AETHER_STUDIO_VERSION="${CMAKE_PROJECT_VERSION}"
    AETHER_MISSIONS_DIR="${AETHER_MISSIONS_PATH}")
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(aether_studio PRIVATE -Wall -Wextra)
endif()

# Self-test: no window, offscreen Qt platform. The top level calls enable_testing() after this
# directory, so it is called here as well (same directory scope rules, harmless twice).
if(AETHER_BUILD_TESTS)
    enable_testing()
    add_test(NAME app_selftest COMMAND aether_studio --selftest)
    set_tests_properties(app_selftest PROPERTIES
        ENVIRONMENT "QT_QPA_PLATFORM=offscreen"
        LABELS "app")
endif()
