cmake_minimum_required(VERSION 3.21)
project(mission_planning_core LANGUAGES CXX)

option(MISSION_PLANNING_CORE_BUILD_TESTS "Build the standalone Catch2 tests" OFF)

add_library(mission_planning_core STATIC
    src/model/Load.cpp
    src/planning/MissionPlanner.cpp
    src/planning/Validation.cpp
)
add_library(mission_planning_core::mission_planning_core ALIAS mission_planning_core)
target_compile_features(mission_planning_core PUBLIC cxx_std_23)
set_target_properties(mission_planning_core PROPERTIES CXX_EXTENSIONS OFF)
target_include_directories(mission_planning_core PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
)

if(MISSION_PLANNING_CORE_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()
