find_package(Catch2 3 CONFIG REQUIRED)
include(Catch)

add_executable(traffic_planning_core_tests
    unit/test_node_rules.cpp
    integration/test_planning_contract.cpp
    integration/test_transport_network.cpp
    scenarios/test_network_maps.cpp
)
set_target_properties(traffic_planning_core_tests PROPERTIES CXX_EXTENSIONS OFF)
target_link_libraries(traffic_planning_core_tests PRIVATE
    traffic_planning_core::traffic_planning_core
    Catch2::Catch2WithMain
)
catch_discover_tests(traffic_planning_core_tests)
