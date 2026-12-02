add_library(aether_hardware STATIC
  src/pyformat.cpp
  src/protocol.cpp
  src/emulator.cpp
  src/wire.cpp
  src/summary.cpp
  src/shadow.cpp)

target_include_directories(aether_hardware PUBLIC include)
target_compile_features(aether_hardware PUBLIC cxx_std_17)
target_link_libraries(aether_hardware PUBLIC aether_model)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(aether_hardware PRIVATE -Wall -Wextra)
endif()
