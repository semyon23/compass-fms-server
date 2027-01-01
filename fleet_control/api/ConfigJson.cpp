#include "api/ConfigJson.hpp"

#include <algorithm>
#include <chrono>
#include <format>
#include <set>

namespace fleet_control::settings {
namespace {
using nlohmann::json;

std::optional<Value> scalar(const json& item) {
    if (item.is_boolean()) return Value{item.get<bool>()};
    if (item.is_number_unsigned()) return Value{item.get<std::uint64_t>()};
    if (item.is_number_float()) return Value{item.get<double>()};
    if (item.is_string()) return Value{item.get<std::string>()};
    return std::nullopt;
}

json encode(const Value& value) {
    return std::visit([](const auto& item) -> json { return item; }, value);
}

json values(const Changes& changes) {
    auto output = json::object();
    for (const auto& [key, value] : changes) output[key] = encode(value);
    return output;
}

const char* application(Mode mode) {
    switch (mode) {
    case Mode::NextPlan: return "NEXT_PLAN";
    case Mode::NextCycle: return "NEXT_CYCLE";
    case Mode::Immediate: return "IMMEDIATE";
    case Mode::Maintenance: return "MAINTENANCE";
    case Mode::Restart: return "RESTART";
    case Mode::ReloadGateway: return "RELOAD_GATEWAY";
    case Mode::Cleanup: return "NEXT_CLEANUP";
    case Mode::Unsupported: return "UNSUPPORTED";
    }
    return "UNSUPPORTED";
}

const char* action_name(Action action) {
    switch (action) {
    case Action::Change: return "CHANGE";
    case Action::Rollback: return "ROLLBACK";
    case Action::Reset: return "RESET";
    }
    return "UNKNOWN";
}

bool verified(const Field& field) {
    return field.mode != Mode::Unsupported && field.mode != Mode::Cleanup &&
           std::ranges::find(field.services, "control") != field.services.end();
}

std::string utc(std::int64_t millis) {
    using namespace std::chrono;
    return std::format("{:%FT%TZ}", sys_time<milliseconds>{milliseconds{millis}});
}

json describe(const std::string& key, const Field& field, const Field& current,
              const Publication& publication, bool writable) {
    const bool known = verified(field);
    const bool changed = field.value != current.value;
    const auto updated = publication.updated_ms.find(key);
    const auto at = updated == publication.updated_ms.end() ? publication.started_ms : updated->second;
    const auto mode = field.mode;
    const auto status = mode == Mode::Unsupported ? "UNSUPPORTED" : changed ? "PENDING" :
                        known ? "ACTIVE" : "UNVERIFIED";
    const auto saved = encode(field.value);
    const auto type = key == "planning_threads" ? "integer_or_auto" :
                      saved.is_number_unsigned() ? "integer" : saved.type_name();
    json result{{"key", key}, {"type", type}, {"unit", field.unit}, {"services", field.services},
                {"applyMode", application(mode)}, {"saved", saved}, {"status", status},
                {"active", known ? encode(current.value) : json(nullptr)},
                {"appliedAt", known ? json(utc(at)) : json(nullptr)},
                {"editable", writable && mode != Mode::Maintenance && mode != Mode::Unsupported},
                {"restartRequired", changed && mode == Mode::Restart},
                {"gatewayReloadRequired", changed && std::ranges::find(field.services, "nginx") != field.services.end()}};
    if (field.minimum) result["min"] = *field.minimum;
    if (field.maximum) result["max"] = *field.maximum;
    if (key == "base_length_m") result["exclusiveMin"] = true;
    if (key == "logging.log_level") result["allowed"] = {"TRACE", "DEBUG", "INFO", "WARN", "ERROR", "CRITICAL"};
    if (key == "logging.log_level") result["restartServices"] = {"dispatch", "database"};
    if (mode == Mode::Maintenance) result["reasonCode"] = "MAINTENANCE_REQUIRED";
    if (changed && live(mode)) result["reasonCode"] = "RELOAD_REQUIRED";
    return result;
}

} // namespace

std::optional<Edit> parse_edit(std::string_view body) {
    if (body.size() > 65536) return {};
    std::set<std::string> keys;
    bool valid = true;
    auto input = json::parse(body, [&](int depth, json::parse_event_t event, json& item) {
        if (depth > 2 || event == json::parse_event_t::array_start ||
            (event == json::parse_event_t::key && !keys.insert(item.get<std::string>()).second))
            valid = false;
        return valid;
    }, false);
    if (!valid || !input.is_object() || !input.contains("expectedVersion") ||
        !input.at("expectedVersion").is_number_unsigned()) return {};
    Edit result;
    result.expected = input.at("expectedVersion").get<std::uint64_t>();
    if (!result.expected) return {};
    if (input.size() == 2 && input.contains("changes")) {
        const auto& changes = input.at("changes");
        if (!changes.is_object() || changes.empty()) return {};
        for (const auto& [key, item] : changes.items()) {
            const auto value = scalar(item);
            if (!value) return {};
            result.changes.emplace(key, *value);
        }
    } else if (input.size() == 3 && input.contains("confirm") && input.at("confirm") == true) {
        if (input.contains("reset") && input.at("reset") == true) result.action = Action::Reset;
        else if (input.contains("rollbackVersion") && input.at("rollbackVersion").is_number_unsigned()) {
            result.action = Action::Rollback;
            result.target = input.at("rollbackVersion").get<std::uint64_t>();
            if (!result.target || result.target >= result.expected) return {};
        } else return {};
    } else return {};
    return result;
}

json config_json(const Report& report, const Publication& publication) {
    auto fields = json::array();
    const auto active = parameters(report.active);
    bool synchronized = true;
    for (const auto& [key, field] : parameters(report.saved)) {
        const auto& current = active.at(key);
        if (field.value != current.value) synchronized = false;
        fields.push_back(describe(key, field, current, publication, report.writable && report.audit_complete));
    }
    json result{{"schemaVersion", 2}, {"savedVersion", report.saved.revision},
                {"activeVersion", synchronized ? json(report.saved.revision) : json(nullptr)},
                {"controlRevision", report.active.revision}, {"changed", report.changed},
                {"canWrite", report.writable && report.audit_complete},
                {"canReset", report.writable && report.audit_complete && report.defaults_available},
                {"maintenance", {{"ready", false}, {"reasonCode", "STOP_NOT_VERIFIED"}}},
                {"components", {{"control", "RUNNING"}, {"dispatch", "UNVERIFIED"},
                                {"database", "UNVERIFIED"}, {"nginx", "UNVERIFIED"}}},
                {"parameters", std::move(fields)}};
    if (report.writable) {
        result["historyComplete"] = report.audit_complete;
        auto& history = result["history"] = json::array();
        for (const auto& entry : report.history)
            history.push_back({{"version", entry.version}, {"at", utc(entry.at_ms)}, {"actor", "CONFIG_WRITER"},
                               {"action", action_name(entry.action)}, {"result", "SAVED"},
                               {"previous", values(entry.previous)}, {"changes", values(entry.changes)}});
    }
    return result;
}

} // namespace fleet_control::settings
