
#include "../include/api_json.hpp"
#include <cmath>
#include <chrono>
#include <format>
#include <map>
#include <google/protobuf/util/time_util.h>

using google::protobuf::util::TimeUtil;
using nlohmann::json;
namespace dbv1 = fms::database::v1;

namespace {

// "CONNECTION_STATE_ONLINE" → "ONLINE"
std::string enum_name(const std::string& name, std::string_view prefix) {
    return name.starts_with(prefix) ? name.substr(prefix.size()) : name;
}

// 2026-10-14T10:15:00.123Z
std::string iso_time(const google::protobuf::Timestamp& time) {
    std::chrono::sys_time<std::chrono::milliseconds> point{std::chrono::milliseconds{TimeUtil::TimestampToMilliseconds(time)}};
    return std::format("{:%FT%T}Z", point);
}

json time_or_null(bool present, const google::protobuf::Timestamp& time) {
    return present ? json(iso_time(time)) : json(nullptr);
}

// map из proto → объект JSON; пустой — {}, а не null
json string_map(const google::protobuf::Map<std::string, std::string>& map) {
    return json(std::map<std::string, std::string>(map.begin(), map.end()));
}

json status_json(const fms::v1::RobotStatus& status) {
    json errors = json::array();
    for (const auto& error : status.errors()) {
        errors.push_back({
            {"errorType", error.error_type()},
            {"level", enum_name(fms::v1::ErrorLevel_Name(error.level()), "ERROR_LEVEL_")},
            {"description", error.description()},
            {"hint", error.hint()},
            {"references", string_map(error.references())},
        });
    }

    const auto& pose = status.pose();
    const auto& power = status.power();
    json result{
        {"connection", enum_name(fms::v1::ConnectionState_Name(status.connection()), "CONNECTION_STATE_")},
        {"operatingMode", enum_name(fms::v1::OperatingMode_Name(status.operating_mode()), "OPERATING_MODE_")},
        {"pose", status.has_pose()
                     ? json{{"x", pose.x()}, {"y", pose.y()}, {"theta", pose.theta()}, {"mapId", pose.map_id()}}
                     : json(nullptr)},
        {"localized", status.localized()},
        {"lastNodeId", status.last_node_id()},
        {"driving", status.driving()},
        {"paused", status.paused()},
        {"power", {
            {"stateOfCharge", power.state_of_charge()},
            {"charging", power.charging()},
            {"voltage", power.has_voltage() ? json(power.voltage()) : json(nullptr)},
            {"range", power.has_range() ? json(power.range()) : json(nullptr)},
        }},
        {"safety", {
            {"emergencyStop", enum_name(fms::v1::EmergencyStop_Name(status.safety().emergency_stop()), "EMERGENCY_STOP_")},
            {"fieldViolation", status.safety().field_violation()},
        }},
        {"errors", errors},
        {"missionId", status.mission_id().empty() ? json(nullptr) : json(status.mission_id())},
        {"registrationId", status.registration_id()},
        {"factsheetRevision", status.factsheet_revision() ? json(std::to_string(status.factsheet_revision())) : json(nullptr)},
        {"factsheetAttemptAt", time_or_null(status.has_factsheet_attempt_at(), status.factsheet_attempt_at())},
        {"factsheetError", status.factsheet_error().empty() ? json(nullptr) : json(status.factsheet_error())},
        {"factsheetErrorField", status.factsheet_error_field().empty() ? json(nullptr) : json(status.factsheet_error_field())},
        {"factsheetReceivedAt", time_or_null(status.has_factsheet_received_at(), status.factsheet_received_at())},
        {"lastStateAt", time_or_null(status.has_last_state_at(), status.last_state_at())},
    };
    result.update(inventory_json(status));
    return result;
}

json availability_json(const dbv1::RobotAvailability& availability){
    json reasons = json::array();
    for (const auto& reason : availability.reasons())
    {
        reasons.push_back({{"code", reason.code()}, {"message", reason.message()}});
    }
    return {
        {"state", enum_name(dbv1::AvailabilityState_Name(availability.state()), "AVAILABILITY_STATE_")},
        {"reasons", reasons},
    };
}


}  // namespace

json inventory_json(const fms::v1::RobotStatus& status) {
    json loads = json::array();
    for (const auto& load : status.loads()) {
        json item{{"loadId", load.load_id()}, {"loadType", load.load_type()}};
        if (load.has_weight_kg() && std::isfinite(load.weight_kg()) && load.weight_kg() >= 0)
            item["massKg"] = load.weight_kg();
        if (load.has_position() && !load.position().empty()) item["loadPosition"] = load.position();
        loads.push_back(std::move(item));
    }
    json result{{"loads", std::move(loads)}};
    if (status.loads_observed() || status.loads().empty()) result["loadsObserved"] = status.loads_observed();
    return result;
}

json robot_json(const dbv1::RobotRecord& record) {
    const auto& spec = record.spec();
    return {
        {"id", spec.robot_id()},
        {"registrationId", spec.registration_id()},
        {"configRevision", spec.config_revision()},
        {"assignedMapId", spec.has_assigned_map_id() ? json(spec.assigned_map_id()) : json(nullptr)},
        {"name", spec.name().empty() ? spec.robot_id() : spec.name()},   // по контракту: по умолчанию = id
        {"manufacturer", spec.manufacturer()},
        {"serialNumber", spec.serial_number()},
        {"labels", string_map(spec.labels())},
        {"lifecycle", enum_name(dbv1::RobotLifecycle_Name(spec.lifecycle()), "ROBOT_LIFECYCLE_")},
        {"createdAt", iso_time(spec.created_at())},
        {"updatedAt", iso_time(spec.updated_at())},
        {"status", record.has_status() && record.status().registration_id() == spec.registration_id()
                       ? status_json(record.status()) : json(nullptr)},
        {"availability", record.has_availability() ? availability_json(record.availability()) : json(nullptr)},
        {"graphPosition", nullptr},   // тоже control
        {"info", nullptr},            // выжимка из factsheet — когда понадобится карточке робота
    };
}

json map_json(const dbv1::MapRecord& map, bool full) {
    json result = json::parse(map.body_json());   // документ редактора как есть; база хранит его как JSONB
    if (!result.is_object()) {
        result = json::object();
    }
    result["id"] = map.map_id();
    result["mapInstanceId"] = map.map_instance_id();
    result["name"] = map.name();
    result["version"] = map.version();
    result["createdAt"] = iso_time(map.created_at());
    result["updatedAt"] = iso_time(map.updated_at());
    if (full) {
        result["pgmDataUrl"] = map.image().empty() ? json(nullptr) : json(map.image());
    } else {
        result.erase("waypoints");
        result.erase("edges");
        result.erase("zones");
    }
    return result;
}
