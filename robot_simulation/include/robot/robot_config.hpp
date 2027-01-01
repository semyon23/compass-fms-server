#ifndef ROBOT_CONFIG_HPP
#define ROBOT_CONFIG_HPP

#pragma once

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

struct MqttConfig {
    std::string host;
    std::uint32_t port{};
    std::string client_id{""};
    std::string username{""};
    std::string password{""};
};

struct IdentityConfig {
    std::string serial_number;
    std::string manufacturer = "ktc";
    std::string interface_name = "amr";
    std::string major_version = "v3";

    std::string topic_prefix() const {
        return interface_name + "/" + major_version + "/" + manufacturer + "/" + serial_number + "/";
    }
};

struct InitialStateConfig {
    std::string map_id = "map_1";
    std::string map_version = "1";
    double x = 0.0;                       // [m]
    double y = 0.0;                       // [m]
    double theta = 0.0;                   // [rad]
    double battery_soc = 80.0;           // [%]
};

struct PublisherConfig {
    std::chrono::milliseconds min_state_interval{100};
    std::chrono::milliseconds max_state_interval{30'000};
    std::chrono::milliseconds visualization_interval{200};
};

struct MotionConfig {
    double max_speed = 1.0;               // [m/s]
    double max_accel = 0.5;               // [m/s^2] разгон и торможение
    double max_omega = 1.0;               // [rad/s]
    double k_omega = 3.0;                 // коэффициент поворота на цель
    double switch_radius = 0.25;          // [m] радиус переключения на следующую вершину
    double min_corner_speed = 0.1;        // [m/s] скорость в самом крутом повороте
    double lin_tol = 0.02;                // [m] точность в вершине-остановке
    double ang_tol = 0.01;                // [rad] точность ориентации
};

// Обработчики pick/drop (PickDropActions).
struct LoadHandlingConfig {
    double pick_time = 5.0;               // [s], как loadSets.pickTime в factsheet
    double drop_time = 5.0;               // [s], как loadSets.dropTime
    double time_jitter = 0.2;             // ±20% случайного разброса длительности
    double failure_probability = 0.0;     // вероятность FAILED — проверять реакцию fms
    std::uint32_t seed = 42;
    std::string lhd = "LHD1";             // имя грузозахвата (loadPositions)
    std::string load_type = "EPAL";
    double max_load_mass = 500.0;         // [kg]
};

struct PhysicalConfig {
    std::string series_name = "MecanumBot";
    std::string series_description = "Simulated robot";
    std::string kinematics = "DIFFERENTIAL";         // DIFFERENTIAL | OMNIDIRECTIONAL | THREE_WHEEL
    std::string robot_class = "CARRIER";             // FORKLIFT | CONVEYOR | TUGGER | CARRIER
    std::string navigation_type = "VIRTUAL_LINE_GUIDED";
    double length = 0.8;                  // [m]
    double width = 0.6;                   // [m]
    double min_height = 0.25;             // [m]
    double max_height = 0.4;              // [m]
    std::string software_version = "0.1.0";
};

#ifndef ROBOT_TREE_XML
#define ROBOT_TREE_XML "default_tree.xml"
#endif

struct BehaviorTreeConfig {
    std::string xml_path{ROBOT_TREE_XML};
};


struct SimulationConfig {
    std::chrono::milliseconds tick_period{100};
};

struct BatteryConfig {
    double drain_per_meter = 0.01;     // [% / m] расход в движении
    double drain_idle_per_s = 0.001;   // [% / s] расход стоя
    double charge_per_s = 0.5;         // [% / s] 0 → 100 % примерно за 3 минуты, удобно для тестов
    double charging_start_time = 2.0;  // [s] startCharging в RUNNING ("стыковка")
    double voltage = 48.0;             // [V]
    // Уровни для factsheet (batteryCharging): по ним fms решает, когда заряжать.
    double critical_low_level = 10.0;     // [%]
    double minimum_desired_level = 30.0;  // [%]
    double maximum_desired_level = 90.0;  // [%]
    std::optional<std::uint32_t> minimum_charging_time_sec;
};

struct RobotConfig {
    IdentityConfig identity;
    BatteryConfig battery;
    InitialStateConfig initial_state;
    PublisherConfig publisher;
    MotionConfig motion;
    LoadHandlingConfig load_handling;
    PhysicalConfig physical;
    BehaviorTreeConfig behavior_tree;
    SimulationConfig simulation;

    const std::string& name() const { return identity.serial_number; }
};

// Глобальная конфигурация приложения
struct AppConfig {
    MqttConfig mqtt;
    std::vector<RobotConfig> robots;
};

#endif //ROBOT_CONFIG_HPP
