find_package(nlohmann_json QUIET)
if(NOT nlohmann_json_FOUND)
  include(FetchContent)
  FetchContent_Declare(nlohmann_json
    GIT_REPOSITORY https://github.com/nlohmann/json
    GIT_TAG v3.11.3)
  FetchContent_MakeAvailable(nlohmann_json)
endif()

add_library(aether_model STATIC
  src/numeric.cpp
  src/data.cpp
  src/cell.cpp
  src/pack.cpp
  src/motor.cpp
  src/inverter.cpp
  src/loads.cpp
  src/propeller.cpp
  src/propeller_table.cpp
  src/powertrain.cpp
  src/shared_pack.cpp
  src/supply.cpp
  src/bms.cpp
  src/vehicle.cpp)

target_include_directories(aether_model PUBLIC include)
target_compile_features(aether_model PUBLIC cxx_std_17)
target_link_libraries(aether_model PUBLIC nlohmann_json::nlohmann_json)

# the repo's data folder, used by aether::data_dir() when AETHER_DATA_DIR is not set
get_filename_component(AETHER_REPO_DATA_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../data" ABSOLUTE)
target_compile_definitions(aether_model PRIVATE AETHER_DEFAULT_DATA_DIR="${AETHER_REPO_DATA_DIR}")

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(aether_model PRIVATE -Wall -Wextra)
endif()
