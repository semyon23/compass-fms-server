cmake_minimum_required(VERSION 3.21)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    project(fleet_control_planning LANGUAGES CXX)
    option(FMS_BUILD_TESTS "Build Control planning tests" ON)
    if(FMS_BUILD_TESTS)
        enable_testing()
    endif()
    add_subdirectory(../../mission_planning_core mission_planning_core)
    add_subdirectory(../../traffic_planning_core traffic_planning_core)
    add_subdirectory(../../vda5050 vda5050)
    find_package(Boost REQUIRED COMPONENTS headers)
    find_package(nlohmann_json CONFIG REQUIRED)
endif()

add_library(fleet_control_planning STATIC
    PlanningCoordinator.cpp
    assignment/Selection.cpp
    assignment/Application.cpp
    assignment/Step.cpp
    assignment/Cargo.cpp
    service/Frame.cpp
    service/Space.cpp
    service/Demand.cpp
    service/Planning.cpp
    dispatch/Commands.cpp
    dispatch/Passages.cpp
    movement/Requests.cpp
    movement/Status.cpp
    movement/Traffic.cpp
    metrics/Observations.cpp
    metrics/PlanningMetrics.cpp
    metrics/Timeline.cpp
    maps/MapPlanningContext.cpp
    maps/Dispatch.cpp
    maps/CommandFeedback.cpp
    maps/ReviewSchedule.cpp
    recovery/Recovery.cpp
    recovery/Verification.cpp
    maps/RobotRecords.cpp
    maps/StepProgress.cpp
    maps/EnvironmentChange.cpp
    snapshots/ObservationHistory.cpp
    snapshots/BuildSnapshots.cpp
)
target_compile_features(fleet_control_planning PUBLIC cxx_std_23)
set_target_properties(fleet_control_planning PROPERTIES CXX_EXTENSIONS OFF)
target_include_directories(fleet_control_planning PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(fleet_control_planning PUBLIC
    mission_planning_core::mission_planning_core
    traffic_planning_core::traffic_planning_core
)

find_package(Threads REQUIRED)
add_library(fleet_control_planning_runtime STATIC
    runtime/MapJob.cpp
    runtime/PlanningRuntime.cpp
    runtime/ScheduledMap.cpp
)
target_link_libraries(fleet_control_planning_runtime PUBLIC
    fleet_control_planning Boost::headers Threads::Threads
)
# The runtime reads the validated settings model. It does not load YAML.
target_include_directories(fleet_control_planning_runtime PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/../../shared/compass_config/include"
)
set_target_properties(fleet_control_planning_runtime PROPERTIES CXX_EXTENSIONS OFF)

add_library(fleet_control_map_adapter STATIC
    environment/MapAdapter.cpp
    environment/MapFields.cpp
    environment/MapPoints.cpp
    environment/MapRoads.cpp
)
target_include_directories(fleet_control_map_adapter PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(fleet_control_map_adapter PUBLIC
    traffic_planning_core::traffic_planning_core
    nlohmann_json::nlohmann_json
)
set_target_properties(fleet_control_map_adapter PROPERTIES CXX_EXTENSIONS OFF)

add_library(fleet_control_robot_adapter STATIC
    robot/RobotProfile.cpp
    robot/LoadGeometry.cpp
)
target_include_directories(fleet_control_robot_adapter PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(fleet_control_robot_adapter
    PUBLIC mission_planning_core::mission_planning_core traffic_planning_core::traffic_planning_core
    PRIVATE vda5050 nlohmann_json::nlohmann_json
)
set_target_properties(fleet_control_robot_adapter PROPERTIES CXX_EXTENSIONS OFF)

if(FMS_BUILD_TESTS)
    find_package(Catch2 3 CONFIG REQUIRED)
    include(Catch)
    add_executable(fleet_control_planning_tests
        tests/test_planning_coordinator.cpp
        tests/test_planning_runtime.cpp
        tests/test_runtime_shutdown.cpp
        tests/test_review_schedule.cpp
        tests/test_scheduled_maps.cpp
        tests/test_assignment_selection.cpp
        tests/test_assignment_application.cpp
        tests/test_movement_requests.cpp
        tests/test_decision_validation.cpp
        tests/test_dispatch.cpp
        tests/test_command_feedback.cpp
        tests/test_recovery.cpp
        tests/test_base_admission.cpp
        tests/test_planning_metrics.cpp
        tests/test_planning_load.cpp
        tests/test_map_adapter.cpp
        tests/test_editor_maps.cpp
        tests/test_robot_profile.cpp
        tests/test_load_geometry.cpp
        tests/test_observation_history.cpp
        tests/test_snapshots.cpp
        tests/test_map_planning_context.cpp
        tests/test_environment_change.cpp
    )
    set_target_properties(fleet_control_planning_tests PROPERTIES CXX_EXTENSIONS OFF)
    target_compile_definitions(fleet_control_planning_tests PRIVATE
        EDITOR_MAPS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/tests/maps"
    )
    target_link_libraries(fleet_control_planning_tests PRIVATE
        fleet_control_planning_runtime fleet_control_map_adapter fleet_control_robot_adapter
        vda5050 nlohmann_json::nlohmann_json Catch2::Catch2WithMain
    )
    catch_discover_tests(fleet_control_planning_tests TEST_PREFIX "control.planning.")
endif()
