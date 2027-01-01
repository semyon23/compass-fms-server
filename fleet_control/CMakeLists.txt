set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Boost REQUIRED COMPONENTS headers)
find_package(asio-grpc CONFIG REQUIRED)
find_package(nlohmann_json CONFIG REQUIRED)

add_subdirectory(planning)

add_library(fleet_control_missions STATIC
        missions/Mission.cpp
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
        alarms/MovementWarnings.cpp
        assignment/PlanningAssignments.cpp
        assignment/ServiceSchedule.cpp
        assignment/ServiceGuard.cpp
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
        maps/Connectivity.cpp
)
target_link_libraries(fleet_control_planning_inputs
        PUBLIC fleet_control_dispatch_adapter fleet_control_map_adapter
               fleet_control_mission_adapters fleet_control_planning_runtime
        PRIVATE Boost::headers
)

add_executable(fleet_control fc_main.cpp
        services/Services.cpp
        services/PlanningRpc.cpp
        services/RecoveryRpc.cpp
        services/ServiceMissions.cpp
        api/HealthApi.cpp
        api/RobotApi.cpp
        fleet/FleetSync.cpp
        fleet/FetchProfile.cpp
        fleet/AvailabilityTracker.cpp
        api/ApiCommon.cpp
        maps/Graph.cpp
        maps/MapStore.cpp
        api/MapApi.cpp
        routing/Router.cpp
        missions/MissionStore.cpp
        missions/ExecutionRecovery.cpp
        missions/RecoveryAssessment.cpp
        missions/AssessRoute.cpp
        missions/RecoveryInventoryReader.cpp
        missions/CheckpointRecovery.cpp
        api/MissionApi.cpp
        assignment/MissionAssigner.cpp
        assignment/StartAdmission.cpp
        missions/AssignmentScene.cpp
        assignment/AssignmentChoice.cpp
        assignment/AssignmentRound.cpp
        assignment/CandidateEvaluation.cpp
        assignment/StartForecast.cpp
        missions/MissionRunner.cpp
        missions/TrafficNotification.cpp
        missions/TrafficRound.cpp
        missions/grants/ProposalReview.cpp
        missions/grants/JointExit.cpp
        missions/grants/RecheckApproach.cpp
        missions/GrantRequest.cpp
        missions/GrantRoute.cpp
        missions/FollowingDecision.cpp
        missions/QueueDecision.cpp
        missions/QueuePrediction.cpp
        missions/RouteApproach.cpp
        missions/GrantWindowCheck.cpp
        missions/GrantExit.cpp
        missions/GrantProposal.cpp
        missions/TrafficPreparation.cpp
        missions/PassageOrder.cpp
        missions/PassHistory.cpp
        missions/grants/ReservedExit.cpp
        missions/grants/JointStart.cpp
        missions/PassReservations.cpp
        missions/PassageCheck.cpp
        missions/TurnSearch.cpp
        missions/TurnPass.cpp
        missions/FirstGrant.cpp
        missions/Crossing.cpp
        missions/ExitReview.cpp
        missions/PassageRanking.cpp
        missions/PassageQueue.cpp
        missions/BaseAdmission.cpp
        missions/BaseDispatch.cpp
        missions/ParkingAdmission.cpp
        missions/BlockedPassages.cpp
        missions/YieldPlanner.cpp
        missions/YieldRequest.cpp
        missions/TransitAdmission.cpp
        missions/WorkPointAdmission.cpp
        missions/WorkPoint.cpp
        missions/IntersectionAdmission.cpp
        missions/DepartureReview.cpp
        api/RouteApi.cpp
        alarms/AlarmRules.cpp
        journal/RobotEvents.cpp
        journal/Journal.cpp
        alarms/AlarmEngine.cpp
        api/AlarmApi.cpp
        missions/RouteParts.cpp
        traffic/ResourceMap.cpp
        traffic/Reservations.cpp
        traffic/ReservationTable.cpp
        traffic/TrafficForecast.cpp
        traffic/SippPlanner.cpp
        traffic/TrafficCoordinator.cpp
        traffic/BaseGuard.cpp
        traffic/BasePlanner.cpp
        missions/ExtensionCommand.cpp
        missions/BaseGrant.cpp
        missions/BaseManager.cpp
        missions/PassTrace.cpp
        missions/TrafficChanges.cpp
        missions/BaseTracking.cpp
        missions/following/FollowingQueue.cpp
        missions/following/FollowingReview.cpp
        missions/QueueWait.cpp
        missions/QueueArrival.cpp
        missions/following/RouteRequest.cpp
        missions/following/FollowingOrder.cpp
        missions/following/FollowingRelease.cpp
        missions/MoveObservation.cpp
        traffic/FixedRouteGate.cpp
        traffic/TrafficSnapshot.cpp
        traffic/DepartureComparison.cpp
        traffic/QueueRecheck.cpp
        traffic/QueueRoute.cpp
        traffic/HorizonWait.cpp
        traffic/DepartureQueue.cpp
        traffic/GroupDetour.cpp
        traffic/RouteAlternatives.cpp
        traffic/RouteEvaluation.cpp
        traffic/RouteContinuation.cpp
        traffic/PassageChoice.cpp
        traffic/PassageReview.cpp
        traffic/RouteReview.cpp
        traffic/TrafficDecision.cpp
        traffic/BaseBoundary.cpp
        traffic/FirstPassage.cpp
        traffic/GrantQueue.cpp
        traffic/TurnRoutes.cpp
        traffic/PointPassage.cpp
        traffic/ParkingExit.cpp
        traffic/JointBase.cpp
        traffic/admission/ProposalCheck.cpp
        traffic/admission/ExitApproach.cpp
        traffic/admission/JointPassage.cpp
        traffic/LinkedPassages.cpp
        traffic/TransitYield.cpp
        traffic/ServiceParking.cpp
        traffic/Deadlock.cpp
        traffic/DeadlockPlanner.cpp
        traffic/GrantWindow.cpp
        missions/ControlCommandJournal.cpp
        missions/ControlCommandJournal.hpp
        traffic/AssignmentTraffic.cpp
)
target_include_directories(fleet_control PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(fleet_control PRIVATE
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
            unit_tests/test_planning_inputs.cpp
            unit_tests/test_planning_maps.cpp
            unit_tests/test_planning_fleet.cpp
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
            unit_tests/test_router.cpp
            unit_tests/test_mission.cpp
            unit_tests/test_mission_lifecycle.cpp
            unit_tests/test_mission_records.cpp
            unit_tests/test_dispatch_status.cpp
            unit_tests/test_mission_stops.cpp
            unit_tests/test_assignment_choice.cpp
            unit_tests/test_candidate_evaluation.cpp
            unit_tests/test_ready_mission_selection.cpp
            assignment/AssignmentChoice.cpp
            assignment/AssignmentRound.cpp
            assignment/CandidateEvaluation.cpp
            assignment/StartForecast.cpp
            unit_tests/test_alarm_rules.cpp
            unit_tests/test_robot_events.cpp
            unit_tests/test_route_parts.cpp
            unit_tests/test_traffic_resources.cpp
            unit_tests/test_reservation_table.cpp
            unit_tests/test_sipp.cpp
            unit_tests/test_traffic_forecast.cpp
            unit_tests/test_traffic_coordinator.cpp
            unit_tests/test_base_guard.cpp
            unit_tests/test_base_planner.cpp
            unit_tests/test_base_wait.cpp
            unit_tests/test_extension_command.cpp
            unit_tests/test_base_manager.cpp
            unit_tests/test_pass_trace.cpp
            unit_tests/test_departure_comparison.cpp
            unit_tests/test_queue_route.cpp
            unit_tests/test_queue_recheck.cpp
            unit_tests/test_queue_limit.cpp
            unit_tests/test_horizon_wait.cpp
            unit_tests/test_queue_wait.cpp
            unit_tests/test_pass_timing.cpp
            unit_tests/test_traffic_wakeup.cpp
            unit_tests/test_execution_recovery.cpp
            unit_tests/test_scoped_progress.cpp
            unit_tests/test_recovery_assessment.cpp
            unit_tests/test_recovery_inventory_cache.cpp
            missions/RecoveryAssessment.cpp
            missions/ExecutionRecovery.cpp
            unit_tests/test_fixed_route_gate.cpp
            unit_tests/test_traffic_snapshot.cpp
            unit_tests/test_traffic_preparation.cpp
            unit_tests/test_pass_reservations.cpp
            unit_tests/test_traffic_round.cpp
            unit_tests/test_passage_order.cpp
            unit_tests/test_saved_passage.cpp
            missions/TurnSearch.cpp
            missions/ExitReview.cpp
            missions/PassageOrder.cpp
            missions/PassHistory.cpp
            missions/grants/ReservedExit.cpp
            missions/grants/JointStart.cpp
            missions/PassReservations.cpp
            unit_tests/test_branch_choice.cpp
            unit_tests/test_point_passage.cpp
            unit_tests/test_decision_replay.cpp
            unit_tests/test_proposal_check.cpp
            unit_tests/test_exit_approach.cpp
            unit_tests/test_group_passage.cpp
            unit_tests/test_passage_groups.cpp
            unit_tests/test_passage_choice.cpp
            unit_tests/test_route_alternatives.cpp
            unit_tests/test_route_selection.cpp
            unit_tests/test_route_continuation.cpp
            unit_tests/test_traffic_decision.cpp
            unit_tests/test_base_boundary.cpp
            unit_tests/test_following_queue.cpp
            unit_tests/test_following_results.cpp
            unit_tests/test_following_boundary.cpp
            unit_tests/test_following_departure.cpp
            unit_tests/test_following_order.cpp
            unit_tests/test_route_request.cpp
            unit_tests/test_crossing_extension.cpp
            unit_tests/test_rolling_renewal.cpp
            unit_tests/test_move_observation.cpp
            unit_tests/test_deadlock.cpp
            unit_tests/test_wait_resolution.cpp
            unit_tests/test_parking_exit.cpp
            unit_tests/test_transit_yield.cpp
            unit_tests/test_work_point.cpp
            unit_tests/test_service_parking.cpp
            unit_tests/test_recovery_admission.cpp
            routing/Router.cpp
            maps/Graph.cpp
            missions/YieldPlanner.cpp
            missions/YieldRequest.cpp
            missions/WorkPoint.cpp
            alarms/AlarmRules.cpp
            journal/RobotEvents.cpp
            missions/RouteParts.cpp
            missions/RecoveryAssessment.cpp
            missions/RecoveryInventoryCache.hpp
            traffic/ResourceMap.cpp
            traffic/Reservations.cpp
            traffic/ReservationTable.cpp
            traffic/TrafficForecast.cpp
            traffic/SippPlanner.cpp
            traffic/TrafficCoordinator.cpp
            traffic/BaseGuard.cpp
            traffic/BasePlanner.cpp
            missions/ExtensionCommand.cpp
            missions/BaseGrant.cpp
            missions/BaseManager.cpp
            missions/PassTrace.cpp
            missions/TrafficChanges.cpp
            missions/BaseTracking.cpp
            missions/following/FollowingQueue.cpp
            missions/following/FollowingReview.cpp
            missions/QueueWait.cpp
            missions/QueueArrival.cpp
            missions/following/RouteRequest.cpp
            missions/following/FollowingOrder.cpp
            missions/following/FollowingRelease.cpp
            missions/MoveObservation.cpp
            traffic/FixedRouteGate.cpp
            traffic/TrafficSnapshot.cpp
            traffic/DepartureComparison.cpp
            traffic/QueueRecheck.cpp
            traffic/QueueRoute.cpp
            traffic/HorizonWait.cpp
            traffic/DepartureQueue.cpp
            traffic/GroupDetour.cpp
            traffic/RouteAlternatives.cpp
            traffic/RouteEvaluation.cpp
            traffic/RouteContinuation.cpp
            traffic/PassageChoice.cpp
            traffic/PassageReview.cpp
            traffic/RouteReview.cpp
            traffic/TrafficDecision.cpp
            traffic/BaseBoundary.cpp
            traffic/FirstPassage.cpp
            traffic/GrantQueue.cpp
            traffic/TurnRoutes.cpp
            traffic/PointPassage.cpp
            traffic/Deadlock.cpp
            traffic/DeadlockPlanner.cpp
            traffic/ParkingExit.cpp
            traffic/JointBase.cpp
            traffic/admission/ProposalCheck.cpp
            traffic/admission/ExitApproach.cpp
            traffic/admission/JointPassage.cpp
            traffic/LinkedPassages.cpp
            traffic/TransitYield.cpp
            traffic/ServiceParking.cpp
            traffic/GrantWindow.cpp
            traffic/AssignmentTraffic.cpp
    )
    target_include_directories(fleet_control_unit PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    target_link_libraries(fleet_control_unit PRIVATE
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

    # Бенчмарк: не тест, в ctest не регистрируется, свой main. Запускать в Release
    add_executable(fleet_control_bench
            unit_tests/bench_router.cpp
            unit_tests/warehouse.cpp
            routing/Router.cpp
            maps/Graph.cpp



    )
    target_include_directories(fleet_control_bench PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    target_link_libraries(fleet_control_bench PRIVATE
            Boost::headers
            nlohmann_json::nlohmann_json
    )
endif()
