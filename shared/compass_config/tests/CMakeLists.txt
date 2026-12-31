find_package(Catch2 3 CONFIG REQUIRED)
find_package(Threads REQUIRED)
include(Catch)

set(simulator "${CMAKE_CURRENT_SOURCE_DIR}/../../../robot_simulation")
add_executable(compass_config_tests
    test_fms.cpp
    test_store.cpp
    test_simulator.cpp
    "${simulator}/src/app/config_loader.cpp"
)
target_compile_definitions(compass_config_tests PRIVATE
    FMS_EXAMPLE="${CMAKE_CURRENT_SOURCE_DIR}/../../../deploy/fms_config.example.yaml"
    SIMULATOR_EXAMPLE="${simulator}/config/robot_simulator.example.yaml"
    SIMULATOR_ORIGINAL="${simulator}/config/config.yaml"
)
target_include_directories(compass_config_tests PRIVATE "${simulator}")
target_link_libraries(compass_config_tests PRIVATE compass_config::yaml Catch2::Catch2WithMain Threads::Threads)
set_target_properties(compass_config_tests PROPERTIES CXX_EXTENSIONS OFF)
catch_discover_tests(compass_config_tests)
