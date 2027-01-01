#include "include/app/SimulatorConfig.hpp"
#include "compass_config/Startup.hpp"

#include "compass_config/ConfigError.hpp"
#include "compass_config/Yaml.hpp"

#include <charconv>
#include <system_error>
#include <cmath>
#include <utility>
#include <type_traits>

namespace {
using compass_config::ConfigError;
using compass_config::Error;

template<class T>
void optional(const YAML::Node& node, const char* key, T& value) {
    const auto item = node[key];
    if (!item) return;
    try {
        if constexpr (std::is_same_v<T, std::chrono::milliseconds>) {
            value = std::chrono::milliseconds(item.as<std::int64_t>());
        } else {
            value = item.as<T>();
            if constexpr (std::is_floating_point_v<T>) {
                if (!std::isfinite(value)) throw ConfigError(Error::Field, key, "expected a finite number");
            }
        }
    } catch (const YAML::Exception&) {
        throw ConfigError(Error::Field, key, "invalid simulator setting");
    }
}

void read(const YAML::Node& node, MqttConfig& out) {
    for (const auto& entry : node) {
        const auto key = entry.first.Scalar();
        if (key != "client_id" && key != "username")
            throw ConfigError(Error::Field, "mqtt", "robot profile accepts only client_id and username");
    }
    optional(node, "client_id", out.client_id);
    optional(node, "username", out.username);
}

void read(const YAML::Node& node, InitialStateConfig& out) {
    optional(node, "map_id", out.map_id);
    optional(node, "map_version", out.map_version);
    optional(node, "x", out.x);
    optional(node, "y", out.y);
    optional(node, "theta", out.theta);
    optional(node, "battery_soc", out.battery_soc);
}

void read(const YAML::Node& node, PublisherConfig& out) {
    optional(node, "min_state_interval_ms", out.min_state_interval);
    optional(node, "max_state_interval_ms", out.max_state_interval);
    optional(node, "visualization_interval_ms", out.visualization_interval);
}

void read(const YAML::Node& node, MotionConfig& out) {
    optional(node, "max_speed", out.max_speed);
    optional(node, "max_accel", out.max_accel);
    optional(node, "max_omega", out.max_omega);
    optional(node, "k_omega", out.k_omega);
    optional(node, "switch_radius", out.switch_radius);
    optional(node, "min_corner_speed", out.min_corner_speed);
    optional(node, "lin_tol", out.lin_tol);
    optional(node, "ang_tol", out.ang_tol);
}

void read(const YAML::Node& node, LoadHandlingConfig& out) {
    optional(node, "pick_time", out.pick_time);
    optional(node, "drop_time", out.drop_time);
    optional(node, "time_jitter", out.time_jitter);
    optional(node, "failure_probability", out.failure_probability);
    optional(node, "seed", out.seed);
    optional(node, "lhd", out.lhd);
    optional(node, "load_type", out.load_type);
    optional(node, "max_load_mass", out.max_load_mass);
}

void read(const YAML::Node& node, PhysicalConfig& out) {
    optional(node, "series_name", out.series_name);
    optional(node, "series_description", out.series_description);
    optional(node, "kinematics", out.kinematics);
    optional(node, "robot_class", out.robot_class);
    optional(node, "navigation_type", out.navigation_type);
    optional(node, "length", out.length);
    optional(node, "width", out.width);
    optional(node, "min_height", out.min_height);
    optional(node, "max_height", out.max_height);
    optional(node, "software_version", out.software_version);
}

void read(const YAML::Node& node, BehaviorTreeConfig& out) {
    optional(node, "xml_path", out.xml_path);
}

void read(const YAML::Node& node, SimulationConfig& out) {
    optional(node, "tick_period_ms", out.tick_period);
}

void read(const YAML::Node& node, BatteryConfig& out) {
    optional(node, "drain_per_meter", out.drain_per_meter);
    optional(node, "drain_idle_per_s", out.drain_idle_per_s);
    optional(node, "charge_per_s", out.charge_per_s);
    optional(node, "charging_start_time", out.charging_start_time);
    optional(node, "voltage", out.voltage);
    optional(node, "critical_low_level", out.critical_low_level);
    optional(node, "minimum_desired_level", out.minimum_desired_level);
    optional(node, "maximum_desired_level", out.maximum_desired_level);
    constexpr auto key = "minimum_charging_time_sec";
    if (const auto value = node[key]) {
        const auto text = value.Scalar();
        std::uint32_t seconds{};
        const auto parsed = std::from_chars(text.data(), text.data() + text.size(), seconds);
        if (!value.IsScalar() || parsed.ec != std::errc{} || parsed.ptr != text.data() + text.size())
            throw ConfigError(Error::Field, key, "expected whole seconds from zero");
        out.minimum_charging_time_sec = seconds;
    }
}

// A robot section replaces the entire common section in the original simulator format.
template<class T>
void section(const YAML::Node& root, const char* key, T& value) {
    const auto node = root[key];
    if (!node) return;
    if (!node.IsMap()) throw ConfigError(Error::Field, key, "expected a section");
    T replacement;
    read(node, replacement);
    value = std::move(replacement);
}

void robot_sections(const YAML::Node& root, RobotConfig& robot) {
    section(root, "initial_state", robot.initial_state);
    section(root, "publisher", robot.publisher);
    section(root, "motion", robot.motion);
    section(root, "load_handling", robot.load_handling);
    section(root, "physical", robot.physical);
    section(root, "behavior_tree", robot.behavior_tree);
    section(root, "simulation", robot.simulation);
    section(root, "battery_config", robot.battery);
}

RobotConfig robot_from(const YAML::Node& node, RobotConfig robot) {
    if (!node.IsMap()) throw ConfigError(Error::Field, "robots", "expected a robot mapping");
    optional(node, "serial_number", robot.identity.serial_number);
    if (robot.identity.serial_number.empty())
        throw ConfigError(Error::Field, "serial_number", "required for every robot");
    optional(node, "manufacturer", robot.identity.manufacturer);
    optional(node, "interface_name", robot.identity.interface_name);
    optional(node, "major_version", robot.identity.major_version);
    robot_sections(node, robot);
    const auto& publisher = robot.publisher;
    if (publisher.min_state_interval.count() < 0 || publisher.max_state_interval < publisher.min_state_interval ||
        publisher.max_state_interval.count() <= 0 || publisher.visualization_interval.count() <= 0)
        throw ConfigError(Error::Field, "publisher", "invalid publication intervals");
    if (robot.simulation.tick_period.count() <= 0)
        throw ConfigError(Error::Field, "simulation.tick_period_ms", "expected a positive interval");
    if (robot.initial_state.battery_soc < 0 || robot.initial_state.battery_soc > 100)
        throw ConfigError(Error::Field, "initial_state.battery_soc", "expected 0 to 100 percent");
    return robot;
}

} // namespace

AppConfig robot_simulation::load_simulator(const std::filesystem::path& profile,
                                           const std::filesystem::path& fms_config) {
    const auto root = compass_config::load_yaml(profile);
    AppConfig config;
    section(root, "mqtt", config.mqtt);
    if (config.mqtt.client_id.empty())
        throw ConfigError(Error::Field, "mqtt.client_id", "a simulator client ID is required");
    const auto server = compass_config::load_fms(fms_config);
    if (config.mqtt.client_id == server.dispatch.mqtt_client_id)
        throw ConfigError(Error::Field, "mqtt.client_id", "must differ from Dispatch");
    config.mqtt.host = server.mqtt.tcp.host;
    config.mqtt.port = server.mqtt.tcp.port;
    if (!config.mqtt.username.empty()) {
        config.mqtt.password = compass_config::password(fms_config, compass_config::Credential::Simulator);
    } else if (config.mqtt.host != "127.0.0.1") {
        throw ConfigError(Error::Field, "mqtt.username", "anonymous access requires a loopback test broker");
    }
    RobotConfig common;
    robot_sections(root, common);
    const auto robots = root["robots"];
    if (!robots || !robots.IsSequence() || !robots.size())
        throw ConfigError(Error::Field, "robots", "expected a list of robots");
    for (const auto& node : robots) config.robots.push_back(robot_from(node, common));
    return config;
}
