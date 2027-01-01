#pragma once

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>

namespace compass_config {

struct Endpoint {
    std::string host;
    std::uint16_t port{};
};

struct ServiceEndpoint {
    std::string listen;
    Endpoint client;
};

struct Broker {
    Endpoint tcp;
    Endpoint websocket;
};

struct Postgres {
    Endpoint server;
    std::string database;
    std::string username;
};

struct Database {
    ServiceEndpoint grpc;
    ServiceEndpoint http;
};

struct Dispatch {
    ServiceEndpoint grpc;
    std::string mqtt_client_id;
    std::string mqtt_username;
};

struct Traffic {
    double base_length_m{};
    double base_extension_threshold_m{};
    std::uint32_t pbs_max_branches{};
    std::chrono::milliseconds route_switch_margin{};
    double minimum_robot_gap_m{};
    std::uint32_t max_priority_passes{};
    std::chrono::milliseconds planning_review_interval{};
    std::optional<std::uint32_t> planning_threads; // nullopt means auto.
    double start_position_tolerance_m{0.30};
};

struct Missions {
    std::chrono::milliseconds assignment_time_limit{};
    std::uint32_t protection_after_skips{};
    std::chrono::seconds protection_after_wait{};
    std::chrono::seconds addressed_robot_warning{};
};

struct Automation {
    bool clear_path{};
    bool auto_parking{};
    std::chrono::seconds parking_idle_timeout{};
    bool auto_charging{};
    bool charging_interrupt_enabled{};
    double charging_interrupt_level{};
};

struct Monitoring {
    std::chrono::milliseconds state_timeout{};
    std::chrono::milliseconds order_ack_timeout{};
    std::chrono::milliseconds connection_timeout{};
};

// Temporary settings for the existing Control until the planner cutover.
struct LegacyControl {
    double low_battery_percent{15};
    double traffic_margin_m{0.05};
    double default_speed_mps{1};
};

struct Control {
    ServiceEndpoint http;
    Traffic traffic;
    Missions missions;
    Automation automation;
    std::optional<LegacyControl> legacy;
    Monitoring monitoring;
};

struct Gateway {
    std::string listen;
    std::uint16_t port{};
    std::string mqtt_path;
};

struct Logging {
    std::string log_level;
    bool planning_diagnostics{};
    std::uint32_t log_retention_days{};
};

struct FmsConfig {
    std::uint64_t revision{};
    Broker mqtt;
    Postgres postgresql;
    Database database;
    Dispatch dispatch;
    Control control;
    Gateway gateway;
    Logging logging;
};

// Startup views contain no passwords. Control also owns the full editable document.
struct DatabaseSettings {
    std::uint64_t revision{};
    Database service;
    Postgres postgresql;
    Logging logging;
};

struct DispatchSettings {
    std::uint64_t revision{};
    Dispatch service;
    Endpoint mqtt;
    Endpoint database;
    Monitoring monitoring;
    Logging logging;
};

struct ControlSettings {
    std::uint64_t revision{};
    Control service;
    Endpoint database;
    Endpoint dispatch;
    Gateway gateway;
    Logging logging;
};

[[nodiscard]] DatabaseSettings load_database(const std::filesystem::path& path);
[[nodiscard]] DispatchSettings load_dispatch(const std::filesystem::path& path);
[[nodiscard]] ControlSettings control_settings(const FmsConfig& config);
[[nodiscard]] ControlSettings load_control(const std::filesystem::path& path);

[[nodiscard]] FmsConfig parse_fms(std::string_view yaml);
[[nodiscard]] FmsConfig load_fms(const std::filesystem::path& path);
void validate(const FmsConfig& config);
[[nodiscard]] std::string serialize_fms(const FmsConfig& config);

// Control supplies the revision it read. Only a successful replacement advances it.
[[nodiscard]] std::uint64_t save_fms(const std::filesystem::path& path, const FmsConfig& config);

} // namespace compass_config
