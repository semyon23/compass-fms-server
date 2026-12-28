cmake_minimum_required(VERSION 3.21)
project(traffic_planning_core LANGUAGES CXX)

option(TRAFFIC_PLANNING_CORE_BUILD_TESTS "Build the standalone Catch2 tests" OFF)

add_library(traffic_planning_core STATIC
    src/planning/TrafficPlanner.cpp
)
add_library(traffic_planning_core::traffic_planning_core ALIAS traffic_planning_core)
target_compile_features(traffic_planning_core PUBLIC cxx_std_23)
set_target_properties(traffic_planning_core PROPERTIES CXX_EXTENSIONS OFF)
target_include_directories(traffic_planning_core PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
)

if(TRAFFIC_PLANNING_CORE_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()
