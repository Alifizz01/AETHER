add_library(aether_analysis STATIC
  src/motor_analyser.cpp
  src/inverter_analyser.cpp
  src/validate.cpp
  src/figures.cpp
  src/bench_demos.cpp)

target_include_directories(aether_analysis PUBLIC include)
target_compile_features(aether_analysis PUBLIC cxx_std_17)
target_link_libraries(aether_analysis PUBLIC aether_hardware aether_model)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(aether_analysis PRIVATE -Wall -Wextra)
endif()
