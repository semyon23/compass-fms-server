cmake_minimum_required(VERSION 3.21)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    project(robot_simulation LANGUAGES CXX)
    set(CMAKE_CXX_STANDARD 23)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)
    option(FMS_BUILD_TESTS "Build simulator and configuration tests" OFF)
    if(FMS_BUILD_TESTS)
        enable_testing()
    endif()

    find_package(Boost CONFIG REQUIRED COMPONENTS headers)
    find_package(spdlog CONFIG REQUIRED)
    add_subdirectory(../vda5050 vda5050)
    add_subdirectory(../shared/compass_config compass_config)
    add_subdirectory(../shared/mqtt_client mqtt_client)
endif()

find_package(nlohmann_json CONFIG REQUIRED)
find_package(behaviortree_cpp REQUIRED)
if(NOT TARGET BT::behaviortree_cpp AND TARGET behaviortree_cpp::behaviortree_cpp)
    add_library(BT::behaviortree_cpp ALIAS behaviortree_cpp::behaviortree_cpp)
endif()

add_executable(robot_simulation
        src/rs_main.cpp
        src/app/SimulatorConfig.cpp
        src/motion/RobotDriveController.cpp
        src/app/RobotMessageRouter.cpp
        src/behavior/action_nodes.cpp
        src/robot/RoboticVehicleSimulator.cpp
        src/vda/OrderManager.cpp
        src/vda/StatePublisher.cpp
        src/vda/factsheet_builder.cpp
        src/vda/ActionManager.cpp
        src/actions/ActionExecutor.cpp
        src/actions/PickDropActions.cpp
        src/actions/SimulatedAction.cpp
        src/actions/ChargingActions.cpp
)

target_compile_definitions(robot_simulation PRIVATE
        ROBOT_TREE_XML="${CMAKE_CURRENT_SOURCE_DIR}/trees/robot_tree.xml"
        ROBOT_CONFIG_YAML="${CMAKE_CURRENT_SOURCE_DIR}/config/robot_simulator.yaml"
)
target_include_directories(robot_simulation PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})

target_link_libraries(robot_simulation
        PRIVATE
        mqtt_client
        vda5050
        compass_config::yaml
        BT::behaviortree_cpp
        nlohmann_json::nlohmann_json
        spdlog::spdlog
        Boost::headers
)

if(FMS_BUILD_TESTS)
    find_package(Catch2 3 CONFIG REQUIRED)
    include(Catch)

    add_executable(robot_simulation_unit
            unit_tests/test_robot_drive_arrival.cpp
            unit_tests/test_robot_drive_speed.cpp
            unit_tests/test_order_release.cpp
            src/motion/RobotDriveController.cpp
            src/vda/OrderManager.cpp
    )
    target_include_directories(robot_simulation_unit PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    target_link_libraries(robot_simulation_unit PRIVATE
            Catch2::Catch2WithMain
            vda5050
            nlohmann_json::nlohmann_json
            spdlog::spdlog
    )
    catch_discover_tests(robot_simulation_unit)
endif()
