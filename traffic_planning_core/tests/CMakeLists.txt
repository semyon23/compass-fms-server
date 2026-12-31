find_package(Catch2 3 CONFIG REQUIRED)
include(Catch)

add_library(traffic_planning_core_warehouse STATIC replay/Warehouse.cpp replay/WarehouseData.cpp)
target_link_libraries(traffic_planning_core_warehouse PUBLIC traffic_planning_core::traffic_planning_core)
set_target_properties(traffic_planning_core_warehouse PROPERTIES CXX_EXTENSIONS OFF)
add_executable(traffic_planning_core_replay replay/Inspect.cpp)
target_link_libraries(traffic_planning_core_replay PRIVATE traffic_planning_core_warehouse)
set_target_properties(traffic_planning_core_replay PROPERTIES CXX_EXTENSIONS OFF)

add_executable(traffic_planning_core_tests
    replay/test_warehouse.cpp
    unit/test_conflict_detector.cpp
    unit/test_wait_graph.cpp
    unit/test_geometry.cpp
    unit/test_node_rules.cpp
    unit/test_passage_order.cpp
    unit/test_reservation_table.cpp
    unit/test_safe_intervals.cpp
    unit/test_route_search.cpp
    integration/test_admission.cpp
    integration/test_command_feedback.cpp
    integration/test_decision_validation.cpp
    integration/test_cycle_recovery.cpp
    integration/test_reconnection.cpp
    scenarios/test_delivery.cpp
    scenarios/test_base_selection.cpp
    scenarios/test_base_horizon.cpp
    scenarios/test_base_extension.cpp
    scenarios/test_selective_review.cpp
    scenarios/test_horizon_manoeuvres.cpp
    scenarios/test_junctions.cpp
    scenarios/test_admission_groups.cpp
    integration/test_planning_contract.cpp
    integration/test_waiting.cpp
    integration/test_conflict_graph.cpp
    integration/test_group_search.cpp
    integration/test_passage_feedback.cpp
    integration/test_geometry_contract.cpp
    integration/test_motion_progress.cpp
    integration/test_motion_time.cpp
    integration/test_reservation_lifecycle.cpp
    integration/test_route_evaluation.cpp
    integration/test_route_batch.cpp
    integration/test_timed_evaluation.cpp
    integration/test_transport_network.cpp
    scenarios/test_network_maps.cpp
    scenarios/test_following.cpp
    scenarios/test_robot_gap.cpp
    scenarios/test_corridor_flow.cpp
    scenarios/test_corridor_entry.cpp
    scenarios/test_escape.cpp
    scenarios/test_dead_end.cpp
    scenarios/test_pbs_routes.cpp
    scenarios/test_turns.cpp
    scenarios/test_maneuvers.cpp
    scenarios/test_pbs_reference.cpp
    scenarios/test_priority_policy.cpp
    scenarios/test_clearance.cpp
    scenarios/test_conflict_components.cpp
    scenarios/test_conflict_groups.cpp
    scenarios/test_geometry_routes.cpp
    scenarios/test_motion_stops.cpp
    scenarios/test_stop_envelope.cpp
    scenarios/test_reserved_routes.cpp
    scenarios/test_sipp_routes.cpp
    scenarios/test_sipp_reference.cpp
    scenarios/test_static_routes.cpp
)
set_target_properties(traffic_planning_core_tests PROPERTIES CXX_EXTENSIONS OFF)
target_include_directories(traffic_planning_core_tests PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../src")
target_link_libraries(traffic_planning_core_tests PRIVATE
    traffic_planning_core_warehouse
    traffic_planning_core::traffic_planning_core
    Catch2::Catch2WithMain
)
catch_discover_tests(traffic_planning_core_tests)
