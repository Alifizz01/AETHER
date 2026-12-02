cmake_minimum_required(VERSION 3.16)
project(aether VERSION 0.2.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Layers, each one a static library that only links the layers above it in this list:
#   model     cell, pack, BMS, inverter, motor, propeller, powertrain   (aether_model)
#   sim       mission simulator, multirotor, fixed wing, VTOL           (aether_sim)
#   hardware  bench protocol, virtual bench, shadow run                 (aether_hardware)
#   analysis  motor and inverter sweeps, validation against a spec      (aether_analysis)
#   app       AETHER Studio, the Qt 6 desktop program                   (aether_studio)
option(AETHER_BUILD_SIM "Build the sim layer" ON)
option(AETHER_BUILD_HARDWARE "Build the hardware layer" ON)
option(AETHER_BUILD_ANALYSIS "Build the analysis layer" ON)
option(AETHER_BUILD_APP "Build AETHER Studio (needs Qt 6)" ON)
option(AETHER_BUILD_TESTS "Build the C++ tests" ON)

add_subdirectory(model)
# The bench bridge firmware core (plain C99, no dependencies), built for the PC: always, so that the tests and
# the Qt app can link aether_bridge_core. The STM32 firmware itself is built by firmware/bench_bridge/build.ps1.
add_subdirectory(firmware/bench_bridge)
foreach(layer sim hardware analysis app)
  string(TOUPPER ${layer} LAYER)
  if(AETHER_BUILD_${LAYER} AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/${layer}/CMakeLists.txt")
    add_subdirectory(${layer})
  endif()
endforeach()

if(AETHER_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests/cpp)
endif()
