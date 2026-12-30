find_package(Catch2 3 CONFIG REQUIRED)
include(Catch)

add_executable(mission_planning_core_tests
    test_assignment.cpp
    test_fleet_scale.cpp
    test_dispatch_events.cpp
    test_assignment_reference.cpp
    test_candidates.cpp
    test_cargo.cpp
    test_mass.cpp
    test_planner_contract.cpp
    test_queue.cpp
    test_confirmed_skips.cpp
    test_estimation.cpp
    test_estimation_reference.cpp
    test_time_budget.cpp
    test_slots.cpp
    test_slots_reference.cpp
)
target_link_libraries(mission_planning_core_tests PRIVATE
    mission_planning_core::mission_planning_core
    Catch2::Catch2WithMain
)
set_target_properties(mission_planning_core_tests PROPERTIES CXX_EXTENSIONS OFF)
catch_discover_tests(mission_planning_core_tests)
