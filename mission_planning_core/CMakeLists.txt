cmake_minimum_required(VERSION 3.21)
project(mission_planning_core LANGUAGES CXX)

option(MISSION_PLANNING_CORE_BUILD_TESTS "Build the standalone Catch2 tests" OFF)

find_package(Boost REQUIRED COMPONENTS headers)

add_library(mission_planning_core STATIC
    src/algorithms/MinCostMaxFlow.cpp
    src/allocation/SlotAllocator.cpp
    src/assignment/AssignmentPlan.cpp
    src/assignment/AssignmentPolicy.cpp
    src/assignment/AssignmentSolver.cpp
    src/assignment/PartialAssignment.cpp
    src/candidates/Access.cpp
    src/candidates/CandidateFilter.cpp
    src/candidates/Cargo.cpp
    src/candidates/LoadCompatibility.cpp
    src/estimation/EstimateSelector.cpp
    src/model/Load.cpp
    src/planning/MissionPlanner.cpp
    src/planning/Validation.cpp
    src/priority/ConfirmedSkips.cpp
    src/priority/QueuePolicy.cpp
)
add_library(mission_planning_core::mission_planning_core ALIAS mission_planning_core)
target_link_libraries(mission_planning_core PRIVATE Boost::headers)
target_compile_features(mission_planning_core PUBLIC cxx_std_23)
set_target_properties(mission_planning_core PROPERTIES CXX_EXTENSIONS OFF)
target_include_directories(mission_planning_core PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src"
)

if(MISSION_PLANNING_CORE_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

option(MISSION_PLANNING_CORE_BUILD_BENCHMARK "Build the standalone assignment benchmark" OFF)
if(MISSION_PLANNING_CORE_BUILD_BENCHMARK)
    add_executable(mission_planning_core_benchmark benchmarks/DispatchBenchmark.cpp)
    target_link_libraries(mission_planning_core_benchmark PRIVATE mission_planning_core::mission_planning_core)
    target_include_directories(mission_planning_core_benchmark PRIVATE tests/scenarios)
    set_target_properties(mission_planning_core_benchmark PROPERTIES CXX_EXTENSIONS OFF)
endif()
