set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Boost REQUIRED COMPONENTS headers)
find_package(asio-grpc CONFIG REQUIRED)
find_package(nlohmann_json CONFIG REQUIRED)

add_subdirectory(planning)

add_library(fleet_control_missions STATIC
        missions/Mission.cpp
        missions/MissionTrace.cpp
        missions/Visits.cpp
        missions/MissionCatalog.cpp
        missions/MissionLifecycle.cpp
        missions/MissionLoads.cpp
)
target_include_directories(fleet_control_missions PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(fleet_control_missions PUBLIC nlohmann_json::nlohmann_json)

add_library(fleet_control_mission_adapters STATIC
        missions/MissionRecords.cpp
        missions/DispatchStatus.cpp
        maps/MissionStops.cpp
)
target_link_libraries(fleet_control_mission_adapters
        PUBLIC fleet_control_missions proto_lib traffic_planning_core::traffic_planning_core
)

add_library(fleet_control_dispatch_adapter STATIC
        fleet/PlanningInputs.cpp
        fleet/PlanningObservations.cpp
        fleet/DispatchCommands.cpp
        fleet/DispatchReplies.cpp
        fleet/CommandJournal.cpp
        fleet/ExecutionRecovery.cpp
        fleet/DispatchRoute.cpp
)
target_include_directories(fleet_control_dispatch_adapter PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(fleet_control_dispatch_adapter
        PUBLIC fleet_control_planning fleet_control_robot_adapter proto_lib
        PRIVATE nlohmann_json::nlohmann_json vda5050
)

add_library(fleet_control_planning_inputs STATIC
        alarms/AlarmRules.cpp
        alarms/MovementWarnings.cpp
        journal/RobotEvents.cpp
        assignment/PlanningAssignments.cpp
        assignment/AssignmentReports.cpp
        assignment/ServiceSchedule.cpp
        assignment/ServiceGuard.cpp
        assignment/ServiceStatus.cpp
        planning/assignment/Itinerary.cpp
        fleet/DispatchMission.cpp
        fleet/CommandChannel.cpp
        fleet/LegacyJournal.cpp
        fleet/RecoverySnapshot.cpp
        fleet/RecoveryCycle.cpp
        assignment/Requirements.cpp
        fleet/Availability.cpp
        fleet/PlanningFleet.cpp
        maps/PlanningMaps.cpp
        maps/MapValidation.cpp
        api/MapApplicationJson.cpp
        api/TrafficJson.cpp
        api/PlanningMetricsJson.cpp
        api/StationSummary.cpp
        api/ServiceJson.cpp
        api/TrafficResources.cpp
        maps/Connectivity.cpp
        maps/DraftMap.cpp
)
target_link_libraries(fleet_control_planning_inputs
        PUBLIC fleet_control_dispatch_adapter fleet_control_map_adapter
               fleet_control_mission_adapters fleet_control_planning_runtime
        PRIVATE Boost::headers api_json
)

add_library(fleet_control_settings STATIC
        settings/Parameters.cpp
        settings/ConfigEditor.cpp
        api/ConfigApi.cpp
        api/ConfigJson.cpp
)
target_include_directories(fleet_control_settings PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(fleet_control_settings PUBLIC
        compass_config::compass_config http_server nlohmann_json::nlohmann_json
)

add_executable(fleet_control fc_main.cpp
        control/PlanningControl.cpp
        control/MapSession.cpp
        control/Execution.cpp
        control/Automation.cpp
        services/Services.cpp
        services/PlanningRpc.cpp
        services/RecoveryRpc.cpp
        services/ServiceMissions.cpp
        fleet/FleetSync.cpp
        fleet/FetchProfile.cpp
        fleet/AvailabilityTracker.cpp
        maps/MapStore.cpp
        missions/MissionStore.cpp
        api/ApiCommon.cpp
        api/HealthApi.cpp
        api/RobotApi.cpp
        api/OperatorApi.cpp
        api/OperatorAssessment.cpp
        api/OperatorDispatch.cpp
        api/MapApi.cpp
        api/MissionApi.cpp
        api/RouteApi.cpp
        api/TrafficApi.cpp
        api/AlarmApi.cpp
        alarms/AlarmEngine.cpp
        journal/Journal.cpp
)
target_include_directories(fleet_control PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(fleet_control PRIVATE
        fleet_control_settings
        fleet_control_mission_adapters
        fleet_control_planning_runtime
        fleet_control_planning_inputs
        http_server
        api_json
        compass_config::compass_config
        proto_lib
        gRPC::grpc++
        asio-grpc::asio-grpc
        Boost::headers
        nlohmann_json::nlohmann_json
        spdlog::spdlog
)

if(FMS_BUILD_TESTS)
    find_package(Catch2 3 CONFIG REQUIRED)
    include(Catch)

    add_executable(fleet_control_unit
            unit_tests/test_config_api.cpp
            unit_tests/test_planning_inputs.cpp
            unit_tests/test_planning_maps.cpp
            unit_tests/warehouse.cpp
            unit_tests/test_planning_fleet.cpp
            unit_tests/test_traffic_json.cpp
            unit_tests/test_planning_metrics_json.cpp
            unit_tests/test_operator_policy.cpp
            unit_tests/test_control_assignments.cpp
            unit_tests/test_movement_warnings.cpp
            unit_tests/test_assignment_requirements.cpp
            unit_tests/test_planning_observations.cpp
            unit_tests/test_dispatch_commands.cpp
            unit_tests/test_command_channel.cpp
            unit_tests/test_planning_recovery.cpp
            unit_tests/test_recovery_cycle.cpp
            unit_tests/test_service_missions.cpp
            unit_tests/test_mission_steps.cpp
            unit_tests/test_mission.cpp
            unit_tests/test_mission_lifecycle.cpp
            unit_tests/test_mission_records.cpp
            unit_tests/test_dispatch_status.cpp
            unit_tests/test_mission_stops.cpp
            unit_tests/test_alarm_rules.cpp
            unit_tests/test_robot_events.cpp
    )
    target_include_directories(fleet_control_unit PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    target_compile_definitions(fleet_control_unit PRIVATE FMS_CONFIG_EXAMPLE="${CMAKE_CURRENT_SOURCE_DIR}/../deploy/fms_config.example.yaml")
    target_compile_definitions(fleet_control_unit PRIVATE EDITOR_MAPS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/planning/tests/maps")
    target_link_libraries(fleet_control_unit PRIVATE
            fleet_control_settings
            fleet_control_mission_adapters
            Catch2::Catch2WithMain
            fleet_control_planning_inputs
            vda5050
            Boost::headers
            nlohmann_json::nlohmann_json
            proto_lib
    )
    catch_discover_tests(fleet_control_unit)

    add_executable(fleet_control_planning_scenarios
            scenarios/DispatchDouble.cpp
            scenarios/PlanningScenario.cpp
            scenarios/test_mission_cycle.cpp
    )
    target_link_libraries(fleet_control_planning_scenarios PRIVATE
            Catch2::Catch2WithMain
            fleet_control_planning_inputs
            vda5050
            nlohmann_json::nlohmann_json
    )
    catch_discover_tests(fleet_control_planning_scenarios PROPERTIES LABELS planning_e2e)
endif()
