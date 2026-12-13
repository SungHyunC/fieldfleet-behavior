cmake_minimum_required(VERSION 3.16)
project(fieldfleet_behavior_embedding LANGUAGES CXX)

add_subdirectory(../.. fieldfleet_behavior)
if(FIELDFLEET_BEHAVIOR_BUILD_TESTS OR FIELDFLEET_BEHAVIOR_BUILD_EXAMPLES
   OR TARGET fieldfleet_behavior_tests OR TARGET fieldfleet_behavior_example)
    message(FATAL_ERROR "Embedded behavior must build the library alone by default")
endif()

add_executable(fieldfleet_behavior_embedding_smoke ../../examples/mission.cpp)
target_link_libraries(fieldfleet_behavior_embedding_smoke PRIVATE fieldfleet::behavior)
