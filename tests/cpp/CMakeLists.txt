# One golden test per layer: tests/cpp/test_<layer>.cpp recomputes every number in
# tests/golden/<layer>.json, which tests/golden/dump_<layer>.py wrote from the Python reference.
get_filename_component(AETHER_GOLDEN_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../golden" ABSOLUTE)
get_filename_component(AETHER_MISSIONS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../missions" ABSOLUTE)

function(aether_golden_test layer)
  if(TARGET aether_${layer} AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test_${layer}.cpp")
    add_executable(test_${layer} test_${layer}.cpp)
    target_link_libraries(test_${layer} PRIVATE aether_${layer})
    target_compile_definitions(test_${layer} PRIVATE
      AETHER_GOLDEN_JSON="${AETHER_GOLDEN_DIR}/${layer}.json"
      AETHER_MISSIONS_DIR="${AETHER_MISSIONS_DIR}")
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
      target_compile_options(test_${layer} PRIVATE -Wall -Wextra)
    endif()
    add_test(NAME ${layer}_golden COMMAND test_${layer})
  endif()
endfunction()

aether_golden_test(model)
aether_golden_test(sim)
aether_golden_test(hardware)
aether_golden_test(analysis)

# The bench bridge core (firmware/bench_bridge/core, plain C) against the C++ protocol library, plus
# the supervisor scenarios and a randomized invariant test. No golden file: the checks are in the test.
if(TARGET aether_bridge_core AND TARGET aether_hardware AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test_bridge.cpp")
  add_executable(test_bridge test_bridge.cpp)
  target_link_libraries(test_bridge PRIVATE aether_bridge_core aether_hardware)
  if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_bridge PRIVATE -Wall -Wextra)
  endif()
  add_test(NAME bridge_core COMMAND test_bridge)
endif()
