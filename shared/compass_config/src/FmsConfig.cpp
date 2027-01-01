#include "compass_config/FmsConfig.hpp"
#include "compass_config/ConfigError.hpp"
#include "compass_config/Yaml.hpp"

#include <charconv>
#include <initializer_list>
#include <set>
#include <type_traits>
#include <utility>

namespace compass_config {
namespace {

bool looks_like_number(std::string_view text) {
    double value{};
    const auto* end = text.data() + text.size();
    const auto parsed = std::from_chars(text.data(), end, value);
    return parsed.ec == std::errc{} && parsed.ptr == end;
}

template<class T>
T number(const YAML::Node& node, const std::string& path) {
    const auto& text = node.Scalar();
    T value{};
    const auto end = text.data() + text.size();
    const auto parsed = std::from_chars(text.data(), end, value);
    if (node.Tag() != "?" || parsed.ec != std::errc{} || parsed.ptr != end)
        throw ConfigError(Error::Field, path, "expected a number in range");
    return value;
}

template<class T>
void decode(const YAML::Node& node, const std::string& path, T& out) {
    if constexpr (std::is_same_v<T, std::string>) {
        const auto& text = node.Scalar();
        if (node.Tag() == "?" && (text == "true" || text == "false" || looks_like_number(text)))
            throw ConfigError(Error::Field, path, "quote text that resembles a boolean or number");
        out = text;
    } else if constexpr (std::is_same_v<T, bool>) {
        const auto& text = node.Scalar();
        if (node.Tag() != "?" || (text != "true" && text != "false"))
            throw ConfigError(Error::Field, path, "expected true or false");
        out = text == "true";
    } else if constexpr (std::is_same_v<T, std::optional<std::uint32_t>>) {
        if (node.Scalar() == "auto") out.reset();
        else out = number<std::uint32_t>(node, path);
    } else if constexpr (std::is_arithmetic_v<T>) {
        out = number<T>(node, path);
    } else {
        out = T{number<typename T::rep>(node, path)};
    }
}

class Reader {
public:
    explicit Reader(YAML::Node node, std::string path = {}) : node_(std::move(node)), path_(std::move(path)) {}

    template<class T>
    void field(const char* key, T& value) {
        const auto node = take(key);
        if (!node.IsScalar()) throw ConfigError(Error::Field, path_ + key, "expected a scalar");
        decode(node, path_ + key, value);
    }

    template<class T>
    void optional_field(const char* key, T& value) {
        if (node_[key]) field(key, value);
    }

    void flag(const char* key, bool& value) {
        if (node_[key]) field(key, value);
        else value = false;
    }

    template<class Fn>
    void section(const char* key, Fn bind) {
        const auto node = take(key);
        if (!node.IsMap()) throw ConfigError(Error::Field, path_ + key, "expected a section");
        Reader child(node, path_ + key + ".");
        bind(child);
        child.finish();
    }

    template<class T, class Fn>
    void optional_section(const char* key, std::optional<T>& target, Fn bind) {
        if (node_[key]) section(key, [&](Reader& child) { bind(child, target.emplace()); });
    }

    void finish() const {
        for (const auto& entry : node_) {
            const auto key = entry.first.Scalar();
            if (!used_.contains(key)) throw ConfigError(Error::Field, path_ + key, "unknown field");
        }
    }

private:
    YAML::Node take(const char* key) {
        used_.insert(key);
        const auto node = node_[key];
        if (!node) throw ConfigError(Error::Field, path_ + key, "required field missing");
        return node;
    }

    const YAML::Node node_;
    std::string path_;
    std::set<std::string> used_;
};

class Writer {
public:
    explicit Writer(YAML::Emitter& out) : out_(out) {}

    template<class T, class Fn>
    void optional_section(const char* key, const std::optional<T>& target, Fn bind) {
        if (target) section(key, [&](Writer& child) { bind(child, *target); });
    }

    template<class T>
    void field(const char* key, const T& value) {
        out_ << YAML::Key << key << YAML::Value;
        if constexpr (std::is_same_v<T, std::string>) out_ << YAML::DoubleQuoted << value;
        else if constexpr (std::is_same_v<T, std::optional<std::uint32_t>>) {
            if (value) out_ << *value;
            else out_ << "auto";
        } else if constexpr (std::is_arithmetic_v<T>) out_ << value;
        else out_ << value.count();
    }

    template<class T>
    void optional_field(const char* key, const T& value) { field(key, value); }

    void flag(const char* key, bool value) { field(key, value); }

    template<class Fn>
    void section(const char* key, Fn bind) {
        out_ << YAML::Key << key << YAML::Value << YAML::BeginMap;
        bind(*this);
        out_ << YAML::EndMap;
    }

private:
    YAML::Emitter& out_;
};

// A single field list keeps reading and writing the same schema.
void endpoint(auto& fields, auto& address) {
    fields.field("host", address.host);
    fields.field("port", address.port);
}

void service(auto& fields, auto& address) {
    fields.field("listen", address.listen);
    endpoint(fields, address.client);
}

void control(auto& fields, auto& config) {
    fields.section("http", [&](auto& http) { service(http, config.http); });
    fields.optional_section("legacy", config.legacy, [](auto& legacy, auto& values) {
        legacy.field("low_battery_percent", values.low_battery_percent);
        legacy.field("traffic_margin_m", values.traffic_margin_m);
        legacy.field("default_speed_mps", values.default_speed_mps);
    });
    fields.section("traffic", [&](auto& traffic) {
        auto& t = config.traffic;
        traffic.field("base_length_m", t.base_length_m);
        traffic.field("base_extension_threshold_m", t.base_extension_threshold_m);
        traffic.field("pbs_max_branches", t.pbs_max_branches);
        traffic.field("route_switch_margin_ms", t.route_switch_margin);
        traffic.field("minimum_robot_gap_m", t.minimum_robot_gap_m);
        traffic.optional_field("start_position_tolerance_m", t.start_position_tolerance_m);
        traffic.field("max_priority_passes", t.max_priority_passes);
        traffic.field("planning_review_interval_ms", t.planning_review_interval);
        traffic.field("planning_threads", t.planning_threads);
    });
    fields.section("missions", [&](auto& missions) {
        auto& m = config.missions;
        missions.field("assignment_time_limit_ms", m.assignment_time_limit);
        missions.field("protection_after_skips", m.protection_after_skips);
        missions.field("protection_after_wait_sec", m.protection_after_wait);
        missions.field("addressed_robot_warning_sec", m.addressed_robot_warning);
    });
    fields.section("automation", [&](auto& automation) {
        auto& a = config.automation;
        automation.flag("clear_path", a.clear_path);
        automation.flag("auto_parking", a.auto_parking);
        automation.field("parking_idle_timeout_sec", a.parking_idle_timeout);
        automation.flag("auto_charging", a.auto_charging);
        automation.field("charging_interrupt_enabled", a.charging_interrupt_enabled);
        automation.field("charging_interrupt_level", a.charging_interrupt_level);
    });
    fields.section("monitoring", [&](auto& monitoring) {
        auto& m = config.monitoring;
        monitoring.field("state_timeout_ms", m.state_timeout);
        monitoring.field("order_ack_timeout_ms", m.order_ack_timeout);
        monitoring.field("connection_timeout_ms", m.connection_timeout);
    });
}

void settings(auto& fields, auto& config) {
    fields.field("revision", config.revision);
    fields.section("mqtt", [&](auto& mqtt) {
        mqtt.section("tcp", [&](auto& tcp) { endpoint(tcp, config.mqtt.tcp); });
        mqtt.section("websocket", [&](auto& ws) { endpoint(ws, config.mqtt.websocket); });
    });
    fields.section("postgresql", [&](auto& pg) {
        endpoint(pg, config.postgresql.server);
        pg.field("database", config.postgresql.database);
        pg.field("username", config.postgresql.username);
    });
    fields.section("fleet_database", [&](auto& database) {
        database.section("grpc", [&](auto& grpc) { service(grpc, config.database.grpc); });
        database.section("http", [&](auto& http) { service(http, config.database.http); });
    });
    fields.section("fleet_dispatch", [&](auto& dispatch) {
        dispatch.section("grpc", [&](auto& grpc) { service(grpc, config.dispatch.grpc); });
        dispatch.field("mqtt_client_id", config.dispatch.mqtt_client_id);
        dispatch.field("mqtt_username", config.dispatch.mqtt_username);
    });
    fields.section("fleet_control", [&](auto& section) { control(section, config.control); });
    fields.section("gateway", [&](auto& gateway) {
        gateway.field("listen", config.gateway.listen);
        gateway.field("port", config.gateway.port);
        gateway.field("mqtt_path", config.gateway.mqtt_path);
    });
    fields.section("logging", [&](auto& logging) {
        logging.field("log_level", config.logging.log_level);
        logging.field("planning_diagnostics", config.logging.planning_diagnostics);
        logging.field("log_retention_days", config.logging.log_retention_days);
    });
}

constexpr std::uint32_t schema_version = 2;

// The 15.4.1 draft used upper-case names only for these fields.
// Resolve the draft in memory. Loading a file must never write it back.
void migrate_section(YAML::Node section, const std::string& path, std::initializer_list<const char*> names) {
    if (!section || !section.IsMap()) throw ConfigError(Error::Field, path, "expected a section");
    for (const auto* key : names) {
        const std::string current(key);
        std::string old = current;
        for (auto& ch : old) if (ch >= 'a' && ch <= 'z') ch -= 'a' - 'A';
        if (section[current].IsDefined())
            throw ConfigError(Error::Field, path + "." + current, "unexpected spelling for schema 1");
        if (const auto value = section[old]) {
            section[current] = value;
            section.remove(old);
        }
    }
}

void migrate_draft(const YAML::Node& document) {
    const auto control = document["fleet_control"];
    if (!control || !control.IsMap()) throw ConfigError(Error::Field, "fleet_control", "expected a section");
    migrate_section(control["missions"], "fleet_control.missions", {"assignment_time_limit_ms"});
    migrate_section(control["automation"], "fleet_control.automation",
                    {"clear_path", "auto_parking", "parking_idle_timeout_sec", "auto_charging",
                     "charging_interrupt_enabled", "charging_interrupt_level"});
}

FmsConfig read_settings(const YAML::Node& document) {
    Reader reader(document);
    std::uint32_t version{};
    reader.field("schema_version", version);
    if (version == 1) migrate_draft(document);
    else if (version != schema_version)
        throw ConfigError(Error::Schema, "schema_version", "unsupported configuration version");
    FmsConfig config;
    settings(reader, config);
    reader.finish();
    validate(config);
    return config;
}

} // namespace

FmsConfig parse_fms(std::string_view yaml) { return read_settings(parse_yaml(yaml)); }
FmsConfig load_fms(const std::filesystem::path& path) { return read_settings(load_yaml(path)); }

DatabaseSettings load_database(const std::filesystem::path& path) {
    const auto config = load_fms(path);
    return {config.revision, config.database, config.postgresql, config.logging};
}

DispatchSettings load_dispatch(const std::filesystem::path& path) {
    const auto config = load_fms(path);
    return {config.revision, config.dispatch, config.mqtt.tcp, config.database.grpc.client,
            config.control.monitoring, config.logging};
}

ControlSettings load_control(const std::filesystem::path& path) {
    return control_settings(load_fms(path));
}

ControlSettings control_settings(const FmsConfig& config) {
    return {config.revision, config.control, config.database.grpc.client, config.dispatch.grpc.client,
            config.gateway, config.logging};
}

std::string serialize_fms(const FmsConfig& config) {
    validate(config);
    YAML::Emitter out;
    out << YAML::BeginMap;
    Writer writer(out);
    writer.field("schema_version", schema_version);
    settings(writer, config);
    out << YAML::EndMap;
    if (!out.good()) throw ConfigError(Error::Write, "yaml", "serialization failed");
    return std::string(out.c_str()) + "\n";
}

} // namespace compass_config
