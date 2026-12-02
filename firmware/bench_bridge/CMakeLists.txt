# The hardware independent core of the bench bridge, built for the PC. The tests (tests/cpp/test_bridge.cpp) and the
# Qt app link it. The STM32 firmware itself is NOT built by CMake: use firmware/bench_bridge/build.ps1.
add_library(aether_bridge_core STATIC
  core/proto.c
  core/supervisor.c
  core/bridge.c
  core/conv.c)
target_include_directories(aether_bridge_core PUBLIC core)
set_target_properties(aether_bridge_core PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED ON C_EXTENSIONS OFF)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(aether_bridge_core PRIVATE -Wall -Wextra -Wpedantic)
endif()
