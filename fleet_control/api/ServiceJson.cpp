#include "api/ServiceJson.hpp"
#include "api/TrafficResources.hpp"

#include <google/protobuf/util/time_util.h>
#include <string_view>

namespace fleet_control::planning::api {
namespace {
using nlohmann::json;
using google::protobuf::util::TimeUtil;
using Type = mission_planning_core::MissionType;

const char* reason_code(service::Reason reason) {
    using enum service::Reason;
    switch (reason) {
    case Work: return "WORK";
    case AlreadyParked: return "ALREADY_PARKED";
    case MissingPower: return "MISSING_POWER";
    case MissingLimits: return "MISSING_CHARGING_LIMITS";
    case Critical: return "CRITICAL_BATTERY";
    case NoChargingAction: return "CHARGING_ACTION_UNSUPPORTED";
    case WaitingForSpace: return "WAITING_FOR_SPACE";
    case IdleTimer: return "PARKING_IDLE_TIMER";
    case Reserved: return "RESERVED";
    case NoExit: return "NO_EXIT";
    }
    return "UNKNOWN";
}

json service_type(const std::optional<Type>& type) {
    if (type == Type::Charging) return "CHARGING";
    if (type == Type::Parking) return "PARKING";
    if (type == Type::ClearPath) return "CLEAR_PATH";
    return nullptr;
}

const char* delivery(service::StopOutcome outcome) {
    using enum service::StopOutcome;
    switch (outcome) {
    case NotRequested: return "NOT_REQUESTED";
    case Requested: return "REQUESTED";
    case Sent: return "SENT";
    case Rejected: return "REJECTED";
    case Unknown: return "UNKNOWN";
    }
    return "UNKNOWN";
}

json start_action(const Mission& job) {
    const auto& actions = job.steps.front().actions;
    for (const auto& action : actions) {
        if (action.value("actionType", "") != "startCharging") continue;
        const auto id = action.value("actionId", "");
        json result{{"actionId", id.empty() ? json(nullptr) : json(id)}, {"result", nullptr}};
        if (job.step_states.empty() || id.empty()) return result;
        for (const auto& item : job.step_states.front().actions) {
            if (item.value("actionId", "") == id && item.value("actionType", "") == "startCharging")
                result["result"] = item;
        }
        return result;
    }
    return nullptr;
}

json stop_action(const service::ClaimStatus& claim, const fms::v1::RobotStatus* live) {
    json result{{"delivery", delivery(claim.stop)}, {"actionId", nullptr}, {"result", nullptr}};
    if (!live || !live->has_charging_stop()) return result;
    const auto& stop = live->charging_stop();
    if (stop.mission_id() != claim.job.id || stop.action_id().empty()) return result;
    result["actionId"] = stop.action_id();
    result["delivery"] = "SENT";
    if (stop.has_sent_at()) result["sentAt"] = TimeUtil::ToString(stop.sent_at());
    if (stop.has_observed_at()) {
        result["observedAt"] = TimeUtil::ToString(stop.observed_at());
        constexpr std::string_view prefix = "ACTION_STATUS_";
        const auto& status = fms::v1::ActionStatus_Name(stop.result());
        if (status.starts_with(prefix) && stop.result() != fms::v1::ACTION_STATUS_UNSPECIFIED)
            result["result"] = status.substr(prefix.size());
    }
    if (!stop.error().empty()) result["error"] = stop.error();
    return result;
}

const char* phase(const service::ClaimStatus& claim, const fms::v1::RobotStatus* live) {
    if (!live || claim.state == service::PlaceState::Unknown) return "UNKNOWN";
    if (claim.leaving) return "DEPARTING";
    const auto& job = claim.job;
    if (job.state == "FAILED" || job.state == "CANCELED" || job.state == "CANCELING") return "STOPPED";
    if (claim.state == service::PlaceState::Reserved)
        return job.state == "QUEUED" || job.state == "ASSIGNED" ? "RESERVED" : "TRAVELLING";
    if (job.service->kind != ServiceKind::Charging) return "AT_PLACE";
    if (!live->has_power()) return "UNKNOWN";
    if (live->power().charging()) return "CHARGING";
    return claim.charging_observed ? "CHARGING_ENDED" : "DOCKING";
}

json owner(const service::ClaimStatus& claim, const TrafficMember& member, bool current) {
    const auto& job = claim.job;
    const auto* live = member.status ? &*member.status : nullptr;
    json result{{"robotId", job.requested_robot_id}, {"registrationId", member.registration},
                {"missionId", job.id}, {"serviceType", service_name(job.service->kind)},
                {"missionState", job.state}, {"arrivalNodeId", job.service->approach},
                {"phase", phase(claim, current ? live : nullptr)}, {"lastStateAt", nullptr},
                {"chargingNow", nullptr}, {"stateOfCharge", nullptr}, {"lastCommand", job.trace.command}};
    if (live && live->has_last_state_at()) result["lastStateAt"] = TimeUtil::ToString(live->last_state_at());
    if (live && live->has_power()) {
        result["stateOfCharge"] = live->power().state_of_charge();
        if (current) result["chargingNow"] = live->power().charging();
    }
    if (job.error) result["error"] = {{"code", job.error->code}, {"message", job.error->message}};
    if (job.trace.wait) result["waitReason"] = job.trace.wait->reason;
    if (job.service->kind == ServiceKind::Charging) {
        result["startCharging"] = start_action(job);
        result["stopCharging"] = stop_action(claim, live);
    }
    return result;
}

} // namespace

json automation_json(const TrafficSnapshot& snapshot, bool complete) {
    const auto& board = snapshot.services;
    const auto& settings = board.policy;
    const bool current = complete && board.reconciled && board.waiting_current;
    json result{{"reconciled", complete && board.reconciled}, {"settings", nullptr},
                {"queueState", "UNKNOWN"}, {"waiting", json::array()}, {"evaluatedAt", nullptr}};
    if (settings.revision) {
        result["settings"] = {{"revision", settings.revision}, {"auto_parking", settings.auto_parking},
                              {"parking_idle_timeout_sec", settings.idle_timeout.count()},
                              {"auto_charging", settings.auto_charging}, {"clear_path", settings.clear_path}};
    }
    if (!current) return result;
    if (board.evaluated_at) result["evaluatedAt"] = utc(*board.evaluated_at);
    bool partial = board.partial;
    for (const auto& [id, row] : board.waiting) {
        const auto* member = linked(snapshot, id);
        const auto stamp = snapshot.frame.samples.find(id);
        if (!member || stamp == snapshot.frame.samples.end() || row.session != stamp->second.session) {
            partial = true;
            continue;
        }
        result["waiting"].push_back({{"robotId", id}, {"registrationId", member->registration},
            {"serviceType", service_type(row.type)}, {"reasonCode", reason_code(row.reason)},
            {"lastStateAt", utc(stamp->second.received_at)}});
    }
    result["queueState"] = partial ? "PARTIAL" : board.waiting.empty() ? "EMPTY" : "UNORDERED";
    return result;
}

json place_json(const TrafficSnapshot& snapshot, const std::string& station, bool complete) {
    const auto& board = snapshot.services;
    const bool current = complete && board.reconciled;
    json result{{"state", "UNKNOWN"}, {"owner", nullptr}, {"protected", nullptr}, {"approaches", json::array()}};
    bool blocked = board.protected_stations.contains(station);
    const auto rules = snapshot.station_rules.find(station);
    const bool invalid = rules != snapshot.station_rules.end() && !rules->second.error.empty();
    for (const auto& node : snapshot.frame.environment->network().destinations(station)) {
        const bool held = board.protected_nodes.contains(node);
        blocked |= held;
        json approach{{"nodeId", node}, {"trafficProtected", current ? json(held) : json(nullptr)},
                      {"allowedRobotIds", nullptr}, {"evaluatedRobotIds", json::array()}};
        if (rules != snapshot.station_rules.end() && !invalid) {
            const auto& limits = rules->second;
            const auto it = limits.approaches.find(node);
            const auto& access = it == limits.approaches.end() ? limits.station : it->second;
            if (access.allowed_robot_ids) approach["allowedRobotIds"] = *access.allowed_robot_ids;
            approach["requiredEquipment"] = access.required_equipment;
            approach["allowedRobotClasses"] = access.allowed_robot_classes;
        }
        if (current && board.waiting_current) {
            if (const auto it = board.evaluated.find({station, node}); it != board.evaluated.end()) {
                for (const auto& robot : it->second)
                    if (linked(snapshot, robot)) approach["evaluatedRobotIds"].push_back(robot);
            }
        }
        result["approaches"].push_back(std::move(approach));
    }
    if (invalid) result["reasonCode"] = "INVALID_STATION_REQUIREMENTS";
    const auto found = board.places.find(station);
    if (found == board.places.end()) {
        if (current) result["protected"] = blocked;
        if (current && !blocked && !invalid) result["state"] = "FREE";
        return result;
    }
    result["protected"] = true;
    const auto& claim = found->second;
    const auto& job = claim.job;
    const auto* member = linked(snapshot, job.requested_robot_id);
    if (!member || job.trace.registration != member->registration ||
        (!job.trace.map_instance.empty() && job.trace.map_instance != snapshot.map_instance) ||
        job.service->map_version != snapshot.frame.environment->id.map_version) return result;
    if (current && claim.state != service::PlaceState::Unknown)
        result["state"] = claim.state == service::PlaceState::Occupied ? "OCCUPIED" : "RESERVED";
    result["owner"] = owner(claim, *member, current);
    return result;
}

} // namespace fleet_control::planning::api
