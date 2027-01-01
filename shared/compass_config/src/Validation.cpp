#include "compass_config/FmsConfig.hpp"
#include "compass_config/ConfigError.hpp"

#include <arpa/inet.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <string_view>
#include <vector>

namespace compass_config {
namespace {
using namespace std::chrono_literals;
using namespace std::string_view_literals;

void require(bool valid, const std::string& field, const char* reason = "out of range") {
    if (!valid) throw ConfigError(Error::Field, field, reason);
}

bool alphanumeric(char ch) {
    return (ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') || (ch >= '0' && ch <= '9');
}

bool hostname(std::string_view host) {
    if (host.empty() || host.size() > 253 || host.back() == '.') return false;
    if (host.find_first_not_of("0123456789.") == host.npos) return false;
    while (!host.empty()) {
        const auto dot = host.find('.');
        const auto label = host.substr(0, dot);
        if (label.empty() || label.size() > 63 || label.front() == '-' || label.back() == '-') return false;
        if (!std::ranges::all_of(label, [](char c) { return alphanumeric(c) || c == '-'; })) return false;
        if (dot == host.npos) break;
        host.remove_prefix(dot + 1);
    }
    return true;
}

struct Ip {
    int family{};
    std::array<unsigned char, 16> bytes{};
    bool wildcard() const { return family && bytes == decltype(bytes){}; }
    bool operator==(const Ip&) const = default;
};

Ip address(const std::string& host) {
    Ip result;
    if (host.contains('\0')) return result;
    for (int family : {AF_INET, AF_INET6}) {
        if (inet_pton(family, host.c_str(), result.bytes.data()) == 1) {
            result.family = family;
            break;
        }
    }
    return result;
}

void check_endpoint(const Endpoint& endpoint, const std::string& path) {
    const auto ip = address(endpoint.host);
    require(ip.family ? !ip.wildcard() : hostname(endpoint.host), path + ".host", "expected a client address");
    require(endpoint.port > 0, path + ".port");
}

class Listeners {
public:
    void add(const std::string& path, const std::string& listen, std::uint16_t port) {
        const auto ip = address(listen);
        require(ip.family != 0, path + ".listen", "expected an IP address");
        require(port > 0, path + ".port");
        for (const auto& entry : entries_) {
            if (port == entry.port && (ip == entry.ip || ip.wildcard() || entry.ip.wildcard()))
                throw ConfigError(Error::Field, path + ".port", "listener conflicts with " + entry.path);
        }
        entries_.push_back({path, ip, port});
    }

    void service(const std::string& path, const ServiceEndpoint& endpoint) {
        check_endpoint(endpoint.client, path);
        add(path, endpoint.listen, endpoint.client.port);
    }

private:
    struct Entry { std::string path; Ip ip; std::uint16_t port; };
    std::vector<Entry> entries_;
};

void identifier(const std::string& value, const std::string& path) {
    require(!value.empty() && std::ranges::none_of(value, [](unsigned char ch) {
        return ch <= 32 || ch == 127;
    }), path, "expected a non-empty identifier");
}

bool valid_path(std::string_view path) {
    if (path.size() < 2 || path.front() != '/' || path.back() == '/' || path.contains("//")) return false;
    for (auto reserved : {"/api"sv, "/fleet-manager"sv})
        if (path == reserved || (path.starts_with(reserved) && path[reserved.size()] == '/')) return false;
    return std::ranges::all_of(path, [](char c) { return alphanumeric(c) || c == '/' || c == '-' || c == '_'; });
}

// Only locally hosted dependencies compete with the server for listening ports.
void local_dependency(Listeners& listeners, const std::string& path, const Endpoint& endpoint) {
    const auto ip = address(endpoint.host);
    if (endpoint.host == "localhost") listeners.add(path, "127.0.0.1", endpoint.port);
    else if ((ip.family == AF_INET && ip.bytes.front() == 127) || ip == address("::1"))
        listeners.add(path, endpoint.host, endpoint.port);
}

void network(const FmsConfig& c) {
    check_endpoint(c.mqtt.tcp, "mqtt.tcp");
    // Boost.MQTT5 parses ':' as the separator before a port.
    require(!c.mqtt.tcp.host.contains(':'), "mqtt.tcp.host", "use an IPv4 address or a DNS name");
    check_endpoint(c.mqtt.websocket, "mqtt.websocket");
    check_endpoint(c.postgresql.server, "postgresql");
    identifier(c.postgresql.username, "postgresql.username");
    identifier(c.postgresql.database, "postgresql.database");
    identifier(c.dispatch.mqtt_client_id, "fleet_dispatch.mqtt_client_id");
    if (!c.dispatch.mqtt_username.empty()) {
        identifier(c.dispatch.mqtt_username, "fleet_dispatch.mqtt_username");
    } else {
        require(c.mqtt.tcp.host == "127.0.0.1",
                "fleet_dispatch.mqtt_username", "anonymous access requires a loopback test broker");
    }
    Listeners listeners;
    local_dependency(listeners, "postgresql", c.postgresql.server);
    local_dependency(listeners, "mqtt.tcp", c.mqtt.tcp);
    local_dependency(listeners, "mqtt.websocket", c.mqtt.websocket);
    listeners.service("fleet_database.grpc", c.database.grpc);
    listeners.service("fleet_database.http", c.database.http);
    listeners.service("fleet_dispatch.grpc", c.dispatch.grpc);
    listeners.service("fleet_control.http", c.control.http);
    listeners.add("gateway", c.gateway.listen, c.gateway.port);
    require(valid_path(c.gateway.mqtt_path), "gateway.mqtt_path", "expected a dedicated WebSocket path");
}

void traffic(const Traffic& t) {
    require(std::isfinite(t.base_length_m) && t.base_length_m > 0, "fleet_control.traffic.base_length_m");
    require(t.base_extension_threshold_m >= 0 && t.base_extension_threshold_m <= t.base_length_m,
            "fleet_control.traffic.base_extension_threshold_m", "expected a value from zero to base_length_m");
    require(t.pbs_max_branches > 0, "fleet_control.traffic.pbs_max_branches");
    require(t.route_switch_margin >= 0ms, "fleet_control.traffic.route_switch_margin_ms");
    require(std::isfinite(t.minimum_robot_gap_m) && t.minimum_robot_gap_m >= 0, "fleet_control.traffic.minimum_robot_gap_m");
    require(std::isfinite(t.start_position_tolerance_m) && t.start_position_tolerance_m >= 0,
            "fleet_control.traffic.start_position_tolerance_m");
    require(t.max_priority_passes > 0, "fleet_control.traffic.max_priority_passes");
    require(t.planning_review_interval > 0ms, "fleet_control.traffic.planning_review_interval_ms");
    require(t.planning_threads != 0, "fleet_control.traffic.planning_threads");
}

void operations(const Control& c) {
    if (c.legacy) {
        const auto& old = *c.legacy;
        require(old.low_battery_percent >= 0 && old.low_battery_percent <= 100, "fleet_control.legacy.low_battery_percent");
        require(std::isfinite(old.traffic_margin_m) && old.traffic_margin_m >= 0, "fleet_control.legacy.traffic_margin_m");
        require(std::isfinite(old.default_speed_mps) && old.default_speed_mps > 0, "fleet_control.legacy.default_speed_mps");
    }
    require(c.missions.assignment_time_limit > 0ms, "fleet_control.missions.assignment_time_limit_ms");
    require(c.missions.protection_after_wait >= 0s, "fleet_control.missions.protection_after_wait_sec");
    require(c.missions.addressed_robot_warning > 0s, "fleet_control.missions.addressed_robot_warning_sec");
    require(c.automation.parking_idle_timeout >= 0s, "fleet_control.automation.parking_idle_timeout_sec");
    const double level = c.automation.charging_interrupt_level;
    require(level >= 0 && level <= 100, "fleet_control.automation.charging_interrupt_level");
    // The session adds these durations to steady_clock timestamps.
    constexpr auto max_timeout = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::duration::max() / 2);
    require(c.monitoring.state_timeout > 0ms, "fleet_control.monitoring.state_timeout_ms");
    require(c.monitoring.order_ack_timeout <= max_timeout, "fleet_control.monitoring.order_ack_timeout_ms");
    require(c.monitoring.connection_timeout <= max_timeout, "fleet_control.monitoring.connection_timeout_ms");
    require(c.monitoring.order_ack_timeout > 0ms, "fleet_control.monitoring.order_ack_timeout_ms");
    require(c.monitoring.connection_timeout >= c.monitoring.state_timeout,
            "fleet_control.monitoring.connection_timeout_ms", "must be at least state_timeout_ms");
}

} // namespace

void validate(const FmsConfig& config) {
    require(config.revision > 0, "revision");
    network(config);
    traffic(config.control.traffic);
    operations(config.control);
    constexpr std::array levels{"TRACE"sv, "DEBUG"sv, "INFO"sv, "WARN"sv, "ERROR"sv, "CRITICAL"sv};
    require(std::ranges::find(levels, config.logging.log_level) != levels.end(), "logging.log_level", "unknown log level");
    require(config.logging.log_retention_days > 0, "logging.log_retention_days");
}

} // namespace compass_config
