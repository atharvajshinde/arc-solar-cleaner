# Project A.R.C. Control Center: Qt 6 operator station for the PV-cleaning gantry. Linux and Windows.
#
#   cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release && cmake --build build
#   ctest --test-dir build --output-on-failure -C Release
#
# The robot's own logic (firmware/lib/arc_core) is compiled in as well. It drives
# the built-in simulator, and the firmware's thresholds (arc_config.h) are the
# single source for every limit the Control Center shows.

cmake_minimum_required(VERSION 3.21)
project(ArcControlCenter
    VERSION 3.0.0
    DESCRIPTION "Project A.R.C. Control Center"
    LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Build type" FORCE)
endif()

find_package(Qt6 6.5 REQUIRED COMPONENTS Core Gui Widgets Network WebSockets Svg)
# Linux desktops: notifications and keep-awake go over D-Bus. Windows uses the tray and SetThreadExecutionState.
if(UNIX AND NOT APPLE)
    find_package(Qt6 REQUIRED COMPONENTS DBus)
    set(ARC_HAVE_DBUS ON)
endif()

if(MSVC)
    # Sources are UTF-8 (°, Ø, ₹ in strings); report the real C++ version; standard-conforming mode.
    add_compile_options(/utf-8 /Zc:__cplusplus /permissive-)
    add_compile_definitions(NOMINMAX WIN32_LEAN_AND_MEAN _USE_MATH_DEFINES)
elseif(WIN32)
    add_compile_definitions(NOMINMAX WIN32_LEAN_AND_MEAN _USE_MATH_DEFINES)
endif()
qt_standard_project_setup()
include(GNUInstallDirs)

option(ARC_BUILD_TESTS "Build the unit and integration tests" ON)
# The proto robot (2S pack, no blower, no radio): limits, battery maths and the simulator follow
# the firmware's -DARC_PROTO config. Use a separate build folder for it.
option(ARC_PROTO "Build against the proto firmware configuration" OFF)
if(ARC_PROTO)
    add_compile_definitions(ARC_PROTO=1)
    message(STATUS "Proto build: firmware config with -DARC_PROTO (2S pack, no blower, no radio)")
endif()
option(ARC_BUILD_GUI "Build the desktop application" ON)
set(ARC_FIRMWARE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../firmware" CACHE PATH
    "Firmware source tree (arc_core logic and the carriage plant model)")
set(ARC_APP_ID "local.projectarc.ControlCenter")

if(NOT EXISTS "${ARC_FIRMWARE_DIR}/lib/arc_core/src/gantry_controller.cpp")
    message(FATAL_ERROR "ARC_FIRMWARE_DIR (${ARC_FIRMWARE_DIR}) does not contain lib/arc_core")
endif()

if(MSVC)
    set(ARC_WARNINGS /W3 /wd4100)   # 4100: unreferenced parameter (same as -Wno-unused-parameter)
else()
    set(ARC_WARNINGS -Wall -Wextra -Wpedantic -Wno-unused-parameter)
endif()

# ---------------------------------------------------------------------------
# Firmware logic, compiled for the PC (no Arduino code in it)
# ---------------------------------------------------------------------------
# The firmware's command parser needs ArduinoJson, which PlatformIO downloads
# into .pio/libdeps. When it is there the simulator uses the firmware's real
# parser and telemetry formatter; otherwise a faithful Qt port stands in.
find_path(ARC_ARDUINOJSON_INCLUDE ArduinoJson.h
    PATHS
        "${ARC_FIRMWARE_DIR}/.pio/libdeps/native/ArduinoJson/src"
        "${ARC_FIRMWARE_DIR}/.pio/libdeps/esp32dev/ArduinoJson/src"
    NO_DEFAULT_PATH)

add_library(arc_firmware_core STATIC
    "${ARC_FIRMWARE_DIR}/lib/arc_core/src/gantry_controller.cpp")
# "${ARC_FIRMWARE_DIR}/lib" lets the Control Center write #include "arc_core/src/protocol.h": a bare
# "protocol.h" matches src/core/Protocol.h first on case-insensitive file systems (Windows, macOS).
target_include_directories(arc_firmware_core PUBLIC
    "${ARC_FIRMWARE_DIR}/lib"
    "${ARC_FIRMWARE_DIR}/lib/arc_core/src"
    "${ARC_FIRMWARE_DIR}/test")
if(ARC_ARDUINOJSON_INCLUDE)
    message(STATUS "Simulator uses the firmware's own protocol.cpp (ArduinoJson: ${ARC_ARDUINOJSON_INCLUDE})")
    target_sources(arc_firmware_core PRIVATE "${ARC_FIRMWARE_DIR}/lib/arc_core/src/protocol.cpp")
    target_include_directories(arc_firmware_core PRIVATE "${ARC_ARDUINOJSON_INCLUDE}")
    target_compile_definitions(arc_firmware_core PUBLIC ARC_SIM_FIRMWARE_PROTOCOL=1)
else()
    message(STATUS "ArduinoJson not found (run `pio test -e native` once): simulator uses the Qt protocol port")
    target_sources(arc_firmware_core PRIVATE src/sim/ProtocolPort.cpp)
    target_link_libraries(arc_firmware_core PRIVATE Qt6::Core)
    target_compile_definitions(arc_firmware_core PUBLIC ARC_SIM_FIRMWARE_PROTOCOL=0)
endif()
set_target_properties(arc_firmware_core PROPERTIES AUTOMOC OFF POSITION_INDEPENDENT_CODE ON)

# ---------------------------------------------------------------------------
# Core: link, model, recording, automation (no widgets, unit-tested)
# ---------------------------------------------------------------------------
add_library(arc_cc_core STATIC
    src/core/AppInfo.h
    src/core/AppPaths.h src/core/AppPaths.cpp
    src/core/BatteryEstimator.h src/core/BatteryEstimator.cpp
    src/core/Commissioning.h src/core/Commissioning.cpp
    src/core/EventJournal.h src/core/EventJournal.cpp
    src/core/FirmwareImage.h src/core/FirmwareImage.cpp
    src/core/FirmwareUpdater.h src/core/FirmwareUpdater.cpp
    src/core/PositionTracker.h src/core/PositionTracker.cpp
    src/core/ProgramRunner.h src/core/ProgramRunner.cpp
    src/core/Protocol.h src/core/Protocol.cpp
    src/core/Recording.h src/core/Recording.cpp
    src/core/ReplayTransport.h src/core/ReplayTransport.cpp
    src/core/RobotConnection.h src/core/RobotConnection.cpp
    src/core/RobotModel.h src/core/RobotModel.cpp
    src/core/RobotProfile.h src/core/RobotProfile.cpp
    src/core/SerialTransport.h src/core/SerialTransport.cpp
    src/core/SessionRecorder.h src/core/SessionRecorder.cpp
    src/core/SessionStore.h src/core/SessionStore.cpp
    src/core/TelemetryHistory.h src/core/TelemetryHistory.cpp
    src/core/Transport.h
    src/core/WebSocketTransport.h src/core/WebSocketTransport.cpp)
target_include_directories(arc_cc_core PUBLIC src/core "${ARC_FIRMWARE_DIR}/lib/arc_core/src")
target_link_libraries(arc_cc_core PUBLIC Qt6::Core Qt6::Network Qt6::WebSockets)
if(WIN32)
    target_link_libraries(arc_cc_core PRIVATE advapi32)   # serial port list from the registry
endif()
target_compile_definitions(arc_cc_core PUBLIC
    ARC_CC_VERSION="${PROJECT_VERSION}"
    ARC_CC_APP_ID="${ARC_APP_ID}")
target_compile_options(arc_cc_core PRIVATE ${ARC_WARNINGS})

# ---------------------------------------------------------------------------
# Simulator: the firmware's GantryController driving the carriage plant model,
# served on the same WebSocket + HTTP endpoints as the real robot
# ---------------------------------------------------------------------------
add_library(arc_cc_sim STATIC
    src/sim/SimBattery.h src/sim/SimBattery.cpp
    src/sim/SimRobot.h src/sim/SimRobot.cpp
    src/sim/SimServer.h src/sim/SimServer.cpp
    src/sim/SimHost.h src/sim/SimHost.cpp)
target_include_directories(arc_cc_sim PUBLIC src/sim)
target_link_libraries(arc_cc_sim PUBLIC arc_cc_core arc_firmware_core Qt6::Network Qt6::WebSockets)
target_compile_options(arc_cc_sim PRIVATE ${ARC_WARNINGS})

# ---------------------------------------------------------------------------
# The desktop application
# ---------------------------------------------------------------------------
if(ARC_BUILD_GUI)
# The UI as a library, so the GUI smoke test can drive the real main window.
add_library(arc_cc_ui STATIC
    src/ui/AppContext.h src/ui/AppContext.cpp
    src/ui/MainWindow.h src/ui/MainWindow.cpp
    src/ui/Notifier.h src/ui/Notifier.cpp
    src/ui/ReportBuilder.h src/ui/ReportBuilder.cpp
    src/ui/Theme.h src/ui/Theme.cpp
    src/ui/dialogs/ProfileDialog.h src/ui/dialogs/ProfileDialog.cpp
    src/ui/dialogs/SettingsDialog.h src/ui/dialogs/SettingsDialog.cpp
    src/ui/pages/CommissioningPage.h src/ui/pages/CommissioningPage.cpp
    src/ui/pages/ConsolePage.h src/ui/pages/ConsolePage.cpp
    src/ui/pages/FirmwarePage.h src/ui/pages/FirmwarePage.cpp
    src/ui/pages/JournalPage.h src/ui/pages/JournalPage.cpp
    src/ui/pages/OverviewPage.h src/ui/pages/OverviewPage.cpp
    src/ui/pages/ProgramPage.h src/ui/pages/ProgramPage.cpp
    src/ui/pages/SessionsPage.h src/ui/pages/SessionsPage.cpp
    src/ui/pages/SimulatorPage.h src/ui/pages/SimulatorPage.cpp
    src/ui/pages/TelemetryPage.h src/ui/pages/TelemetryPage.cpp
    src/ui/widgets/Card.h src/ui/widgets/Card.cpp
    src/ui/widgets/GantryView.h src/ui/widgets/GantryView.cpp
    src/ui/widgets/MessageBar.h src/ui/widgets/MessageBar.cpp
    src/ui/widgets/MetricTile.h src/ui/widgets/MetricTile.cpp
    src/ui/widgets/StateBanner.h src/ui/widgets/StateBanner.cpp
    src/ui/widgets/StatusPill.h src/ui/widgets/StatusPill.cpp
    src/ui/widgets/StripChart.h src/ui/widgets/StripChart.cpp)
qt_add_resources(arc_cc_ui "arc_resources"
    PREFIX "/arc"
    BASE resources
    FILES
        resources/icons/arc-control-center.svg
        resources/icons/arc_mark.svg)
target_include_directories(arc_cc_ui PUBLIC src/ui)
target_link_libraries(arc_cc_ui PUBLIC arc_cc_core arc_cc_sim Qt6::Widgets Qt6::Svg)
if(ARC_HAVE_DBUS)
    target_link_libraries(arc_cc_ui PUBLIC Qt6::DBus)
    target_compile_definitions(arc_cc_ui PRIVATE ARC_HAVE_DBUS=1)
endif()
target_compile_options(arc_cc_ui PRIVATE ${ARC_WARNINGS})

qt_add_executable(arc-control-center WIN32 src/main.cpp)
target_link_libraries(arc-control-center PRIVATE arc_cc_ui)
target_compile_options(arc-control-center PRIVATE ${ARC_WARNINGS})
set_target_properties(arc-control-center PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}/bin")
endif()

# Headless simulator: a virtual robot for other machines, scripts and tests
qt_add_executable(arc-robot-sim src/sim/sim_main.cpp)
target_link_libraries(arc-robot-sim PRIVATE arc_cc_sim)
target_compile_options(arc-robot-sim PRIVATE ${ARC_WARNINGS})
set_target_properties(arc-robot-sim PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}/bin")

# ---------------------------------------------------------------------------
# Install (desktop entry, AppStream metadata, icon)
# ---------------------------------------------------------------------------
if(ARC_BUILD_GUI)
    install(TARGETS arc-control-center RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
endif()
install(TARGETS arc-robot-sim RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
if(UNIX AND NOT APPLE)
    # Linux menu entry, AppStream metadata and icon. (Windows: `windeployqt` next to the .exe makes a portable folder.)
    configure_file(packaging/arc-control-center.desktop.in "${PROJECT_BINARY_DIR}/${ARC_APP_ID}.desktop" @ONLY)
    configure_file(packaging/arc-control-center.metainfo.xml.in "${PROJECT_BINARY_DIR}/${ARC_APP_ID}.metainfo.xml" @ONLY)
    install(FILES "${PROJECT_BINARY_DIR}/${ARC_APP_ID}.desktop" DESTINATION ${CMAKE_INSTALL_DATADIR}/applications)
    install(FILES "${PROJECT_BINARY_DIR}/${ARC_APP_ID}.metainfo.xml" DESTINATION ${CMAKE_INSTALL_DATADIR}/metainfo)
    install(FILES resources/icons/arc-control-center.svg
        DESTINATION ${CMAKE_INSTALL_DATADIR}/icons/hicolor/scalable/apps
        RENAME ${ARC_APP_ID}.svg)
endif()

# ---------------------------------------------------------------------------
# Tests
# ---------------------------------------------------------------------------
if(ARC_BUILD_TESTS)
    find_package(Qt6 REQUIRED COMPONENTS Test)
    enable_testing()
    function(arc_add_test name)
        qt_add_executable(${name} tests/${name}.cpp)
        target_link_libraries(${name} PRIVATE arc_cc_sim Qt6::Test)
        target_compile_options(${name} PRIVATE ${ARC_WARNINGS})
        set_target_properties(${name} PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}/tests")
        add_test(NAME ${name} COMMAND ${name})
        set_tests_properties(${name} PROPERTIES ENVIRONMENT "QT_QPA_PLATFORM=offscreen" TIMEOUT 240)
    endfunction()
    arc_add_test(tst_protocol)
    arc_add_test(tst_estimators)
    arc_add_test(tst_recording)
    arc_add_test(tst_simlink)
    arc_add_test(tst_program)
    arc_add_test(tst_firmwareupdate)
    if(ARC_BUILD_GUI)
        arc_add_test(tst_ui)
        target_link_libraries(tst_ui PRIVATE arc_cc_ui)
    endif()
endif()
