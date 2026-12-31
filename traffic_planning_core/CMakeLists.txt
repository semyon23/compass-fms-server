cmake_minimum_required(VERSION 3.21)
project(traffic_planning_core LANGUAGES CXX)

option(TRAFFIC_PLANNING_CORE_BUILD_TESTS "Build the standalone Catch2 tests" OFF)

add_library(traffic_planning_core STATIC
    src/admission/Candidates.cpp
    src/admission/Selection.cpp
    src/conflicts/ConflictDetector.cpp
    src/coordination/Clearance.cpp
    src/coordination/Departures.cpp
    src/coordination/Forward.cpp
    src/coordination/GroupSearch.cpp
    src/coordination/IndividualRoutes.cpp
    src/coordination/ManeuverDetector.cpp
    src/coordination/Passages.cpp
    src/coordination/Pbs.cpp
    src/coordination/PriorityPolicy.cpp
    src/coordination/Selection.cpp
    src/coordination/deadlocks/Dependencies.cpp
    src/coordination/deadlocks/Escape.cpp
    src/coordination/deadlocks/Resolution.cpp
    src/coordination/deadlocks/Returns.cpp
    src/coordination/deadlocks/WaitGraph.cpp
    src/coordination/flow/Approach.cpp
    src/coordination/flow/BaseChecks.cpp
    src/coordination/flow/Direction.cpp
    src/coordination/flow/Review.cpp
    src/coordination/flow/SectionGeometry.cpp
    src/coordination/flow/Traffic.cpp
    src/coordination/flow/Trial.cpp
    src/geometry/Footprint.cpp
    src/geometry/Polygon.cpp
    src/geometry/SweptArea.cpp
    src/motion/Continuation.cpp
    src/motion/Forecast.cpp
    src/motion/Progress.cpp
    src/motion/Stopping.cpp
    src/network/MapGeometry.cpp
    src/network/NetworkBuilder.cpp
    src/network/Passages.cpp
    src/network/Topology.cpp
    src/network/TransportNetwork.cpp
    src/planning/DecisionDependencies.cpp
    src/planning/DecisionValidation.cpp
    src/planning/TrafficPlanner.cpp
    src/reservations/ReservationTable.cpp
    src/reservations/Protection.cpp
    src/reservations/Resources.cpp
    src/reservations/SafeIntervals.cpp
    src/routing/Junctions.cpp
    src/routing/RouteSearch.cpp
    src/routing/Sipp.cpp
    src/routing/StaticRouting.cpp
    src/routing/TimedRouting.cpp
    src/routing/Trajectory.cpp
    src/state/PassageQueue.cpp
    src/state/CommandFeedback.cpp
    src/state/PlanningCycle.cpp
    src/state/Reconnection.cpp
)
add_library(traffic_planning_core::traffic_planning_core ALIAS traffic_planning_core)
target_compile_features(traffic_planning_core PUBLIC cxx_std_23)
set_target_properties(traffic_planning_core PROPERTIES CXX_EXTENSIONS OFF)
target_include_directories(traffic_planning_core PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src"
)

if(TRAFFIC_PLANNING_CORE_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()
