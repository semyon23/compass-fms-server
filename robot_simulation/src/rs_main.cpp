#include <behaviortree_cpp/behavior_tree.h>
#include "behaviortree_cpp/bt_factory.h"
#include <boost/asio/signal_set.hpp>

#include "../include/app/RobotMessageRouter.hpp"
#include <string_view>
#include <unordered_set>

#include "include/behavior/action_nodes.hpp"
#include "../shared/include/logger.hpp"
#include "include/app/config_loader.hpp"

void validateAndFilterRobots(AppConfig& config) {
    std::unordered_set<std::string> seen_serials;

    for (auto it = config.robots.begin(); it != config.robots.end(); /* шаг пустой */) {

        it->identity.serial_number = it->identity.interface_name + it->identity.serial_number;
        if (seen_serials.count(it->identity.serial_number) > 0) {
            spdlog::warn("[System][config] Duplicate robot serial number detected: {}. Removing from config.",
                         it->identity.serial_number);
            it = config.robots.erase(it);
        } else {
            seen_serials.insert(it->identity.serial_number);

            spdlog::trace("[System][config] Robot name: {}, (initial pos x:{}, y:{}, t:{}) (battery voltage:{})",
                          it->identity.serial_number,
                          it->initial_state.x,
                          it->initial_state.y,
                          it->initial_state.theta,
                          it->battery.voltage);

            ++it;
        }
    }
}

int main(int argc, char** argv) {
    if (!Logger::init()) return 1;
    spdlog::info("[system] Robot simulation started");
    AppConfig app_config{};
    try{
        if (argc != 1 && (argc != 3 || std::string_view(argv[1]) != "--config")) {
            spdlog::error("Usage: robot_simulation [--config FILE]");
            return 1;
        }
        app_config = ConfigLoader::load(argc == 3 ? argv[2] : ROBOT_CONFIG_YAML);
        spdlog::trace("[System][config] MQTT broker {}:{}", app_config.mqtt.host, app_config.mqtt.port);
        spdlog::trace("[System][config] Total robots : {}", app_config.robots.size());
    } catch (const std::exception& e){
        spdlog::error("[System] Initialization failed: {}", e.what());
        return 1;
    }
    validateAndFilterRobots(app_config);
    spdlog::trace("[System][config] Total robots : {}", app_config.robots.size());

    asio::io_context io_ctx;
    auto& [host, port, id, user, pass] = app_config.mqtt;
    MqttClientConfig mqtt_config{host, port, id, user, pass};

    auto mqtt_client = std::make_shared<MqttClientHandler>(io_ctx, mqtt_config);
    mqtt_client->start();

    auto publisher_channel = std::make_shared<publishing_channel>(io_ctx, 100);

    RobotMessageRouter Robots_router(mqtt_client, publisher_channel);

    BT::BehaviorTreeFactory factory;
    register_action_nodes(factory);

    const size_t number_robots{app_config.robots.size()};
    std::vector<std::shared_ptr<RoboticVehicleSimulator>> robots;
    robots.reserve(number_robots);

    for (int i = 0; i < number_robots; ++i) {
        RobotConfig robot_config{app_config.robots[i]};
        auto robot = std::make_shared<RoboticVehicleSimulator>(io_ctx.get_executor(), robot_config, publisher_channel);
        robot->init_behavior_tree(factory);
        robot->on_link_up();
        robot->start();
        Robots_router.register_robot(robot->get_topic_routes());
        robots.push_back(robot);
    }

    Robots_router.start(io_ctx.get_executor());

    asio::signal_set signals(io_ctx, SIGINT, SIGTERM);
    signals.async_wait([&](const boost::system::error_code& error, int signal_number) {
        if (!error) {
            spdlog::info("[System] Shutdown signal ({}) received!", signal_number);
            for (auto robot : robots){
                robot->stop();
            }
            mqtt_client->stop();
            publisher_channel->cancel();
        }
    });

    io_ctx.run();
    return 0;
}

