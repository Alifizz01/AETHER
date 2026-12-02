add_library(aether_sim STATIC
  src/mission.cpp
  src/simulator.cpp
  src/flight.cpp
  src/fixedwing.cpp
  src/vtol.cpp)

target_include_directories(aether_sim PUBLIC include)
target_compile_features(aether_sim PUBLIC cxx_std_17)
target_link_libraries(aether_sim PUBLIC aether_model)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(aether_sim PRIVATE -Wall -Wextra)
endif()
