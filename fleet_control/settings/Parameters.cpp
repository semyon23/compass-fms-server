#include "settings/Parameters.hpp"
#include "compass_config/ConfigError.hpp"

#include <algorithm>
#include <thread>
#include <cmath>
#include <limits>
#include <type_traits>
#include <utility>

namespace fleet_control::settings {
namespace {
using namespace compass_config;
using Services = std::vector<std::string>;
using enum Mode;
const Services control{"control"};
const Services all{"control", "dispatch", "database"};

[[noreturn]] void invalid(const std::string& path) {
    throw ConfigError(Error::Field, path, "invalid setting");
}

template<class T>
Value read(const T& item) {
    if constexpr (std::is_same_v<T, std::optional<std::uint32_t>>)
        return item ? Value{std::uint64_t{*item}} : Value{std::string{"auto"}};
    else if constexpr (requires { item.count(); }) return static_cast<std::uint64_t>(item.count());
    else if constexpr (std::is_unsigned_v<T> && !std::is_same_v<T, bool>) return std::uint64_t{item};
    else return item;
}

template<class T>
void assign(T& item, const Value& value, const std::string& path) {
    if constexpr (std::is_same_v<T, std::string> || std::is_same_v<T, bool>) {
        const auto* exact = std::get_if<T>(&value);
        if (!exact) invalid(path);
        item = *exact;
    } else if constexpr (std::is_same_v<T, double>) {
        if (const auto* integer = std::get_if<std::uint64_t>(&value)) item = static_cast<double>(*integer);
        else if (const auto* number = std::get_if<double>(&value)) item = *number;
        else invalid(path);
        if (!std::isfinite(item)) invalid(path);
    } else {
        const auto* integer = std::get_if<std::uint64_t>(&value);
        if constexpr (std::is_same_v<T, std::optional<std::uint32_t>>) {
            if (value == Value{std::string{"auto"}}) return item.reset();
            if (!integer || !std::in_range<std::uint32_t>(*integer)) invalid(path);
            item = static_cast<std::uint32_t>(*integer);
        } else if constexpr (requires { item.count(); }) {
            if (!integer || !std::in_range<typename T::rep>(*integer)) invalid(path);
            item = T{static_cast<typename T::rep>(*integer)};
        } else {
            if (!integer || !std::in_range<T>(*integer)) invalid(path);
            item = static_cast<T>(*integer);
        }
    }
}

// Explicit allowlist. Adding credentials or legacy fields to the YAML model cannot expose them here.
class Catalog {
public:
    explicit Catalog(const Changes& changes) : changes_(changes) {}

    Schema visit(FmsConfig& config) {
        network(config);
        traffic(config.control.traffic);
        operations(config.control);
        field("logging.log_level", config.logging.log_level, Immediate, all);
        field("logging.planning_diagnostics", config.logging.planning_diagnostics, Immediate);
        field("logging.log_retention_days", config.logging.log_retention_days, Cleanup, all, "days", 1, uint_max);
        for (const auto& [key, value] : changes_) if (!schema_.contains(key)) invalid("changes");
        return std::move(schema_);
    }

private:
    const Changes& changes_;
    Schema schema_;
    static constexpr double uint_max = std::numeric_limits<std::uint32_t>::max();

    void field(const std::string& path, auto& item, Mode mode, const Services& services = control,
               std::string unit = {}, std::optional<double> minimum = {}, std::optional<double> maximum = {}) {
        if (auto patch = changes_.find(path); patch != changes_.end()) {
            assign(item, patch->second, path);
            if (const auto* number = std::get_if<std::uint64_t>(&patch->second);
                number && maximum && *number > *maximum) invalid(path);
        }
        schema_.emplace(path, Field{read(item), mode, services, std::move(unit), minimum, maximum});
    }

    void endpoint(const std::string& path, Endpoint& value, const Services& services, Mode mode = Restart) {
        field(path + ".host", value.host, mode, services);
        field(path + ".port", value.port, mode, services, "port", 1, 65535);
    }

    void service(const std::string& path, ServiceEndpoint& value, const Services& services) {
        field(path + ".listen", value.listen, Restart, services);
        endpoint(path, value.client, services);
    }

    void network(FmsConfig& c) {
        endpoint("mqtt.tcp", c.mqtt.tcp, {"dispatch"});
        endpoint("mqtt.websocket", c.mqtt.websocket, {"nginx"}, ReloadGateway);
        endpoint("postgresql", c.postgresql.server, {"database"});
        field("postgresql.database", c.postgresql.database, Restart, {"database"});
        service("fleet_database.grpc", c.database.grpc, all);
        service("fleet_database.http", c.database.http, {"database", "nginx"});
        service("fleet_dispatch.grpc", c.dispatch.grpc, {"dispatch", "control"});
        field("fleet_dispatch.mqtt_client_id", c.dispatch.mqtt_client_id, Restart, {"dispatch"});
        service("fleet_control.http", c.control.http, {"control", "nginx"});
        field("gateway.listen", c.gateway.listen, ReloadGateway, {"nginx"});
        field("gateway.port", c.gateway.port, ReloadGateway, {"nginx"}, "port", 1, 65535);
        field("gateway.mqtt_path", c.gateway.mqtt_path, ReloadGateway, {"nginx"});
    }

    void traffic(Traffic& t) {
        field("base_length_m", t.base_length_m, NextPlan, control, "m", 0);
        field("base_extension_threshold_m", t.base_extension_threshold_m, NextPlan, control, "m", 0, t.base_length_m);
        field("pbs_max_branches", t.pbs_max_branches, NextPlan, control, "branches", 1, uint_max);
        field("route_switch_margin_ms", t.route_switch_margin, NextPlan, control, "ms", 0, uint_max);
        field("minimum_robot_gap_m", t.minimum_robot_gap_m, Maintenance, control, "m", 0);
        field("start_position_tolerance_m", t.start_position_tolerance_m, Maintenance, control, "m", 0);
        field("max_priority_passes", t.max_priority_passes, NextPlan, control, "passes", 1, uint_max);
        field("planning_review_interval_ms", t.planning_review_interval, NextCycle, control, "ms", 1, uint_max);
        field("planning_threads", t.planning_threads, Restart, control, "threads", 1, std::max(1u, std::thread::hardware_concurrency()));
    }

    void operations(Control& c) {
        auto& m = c.missions;
        field("assignment_time_limit_ms", m.assignment_time_limit, NextCycle, control, "ms", 1, uint_max);
        field("protection_after_skips", m.protection_after_skips, NextCycle, control, "missions", 0, uint_max);
        field("protection_after_wait_sec", m.protection_after_wait, NextCycle, control, "s", 0, uint_max);
        field("addressed_robot_warning_sec", m.addressed_robot_warning, Unsupported, control, "s", 1);
        auto& a = c.automation;
        field("clear_path", a.clear_path, NextPlan);
        field("auto_parking", a.auto_parking, NextCycle);
        field("parking_idle_timeout_sec", a.parking_idle_timeout, NextCycle, control, "s", 0, uint_max);
        field("auto_charging", a.auto_charging, NextCycle);
        field("charging_interrupt_enabled", a.charging_interrupt_enabled, Unsupported);
        field("charging_interrupt_level", a.charging_interrupt_level, Unsupported, control, "%", 0, 100);
        auto& limits = c.monitoring;
        const Services peers{"control", "dispatch"};
        field("state_timeout_ms", limits.state_timeout, Maintenance, peers, "ms", 1, uint_max);
        field("order_ack_timeout_ms", limits.order_ack_timeout, Maintenance, {"dispatch"}, "ms", 1, uint_max);
        field("connection_timeout_ms", limits.connection_timeout, Maintenance, {"dispatch"}, "ms", 1, uint_max);
    }
};

} // namespace

Schema parameters(compass_config::FmsConfig config) { return Catalog{Changes{}}.visit(config); }

bool live(Mode mode) { return mode == NextPlan || mode == NextCycle || mode == Immediate; }

Revision propose(const FmsConfig& saved, const FmsConfig& active, const Changes& changes) {
    if (changes.empty()) invalid("changes");
    Revision result{saved, active, {}, {}};
    const auto previous = parameters(saved);
    const auto candidate = Catalog{changes}.visit(result.saved);
    validate(result.saved);
    Changes immediate;
    for (const auto& [key, value] : changes) {
        const auto& field = candidate.at(key);
        if (field.value == previous.at(key).value) continue;
        if (field.mode == Unsupported) invalid(key);
        if (field.mode == Maintenance) throw ConfigError(Error::Conflict, key, "maintenance required");
        result.previous.emplace(key, previous.at(key).value);
        result.changes.emplace(key, field.value);
        if (live(field.mode)) immediate.emplace(key, field.value);
    }
    Catalog{immediate}.visit(result.active);
    validate(result.active);
    return result;
}

} // namespace fleet_control::settings
