#include "assignment/AssignmentReports.hpp"
#include "missions/MissionTrace.hpp"

#include <chrono>
#include <format>
#include <utility>

namespace fleet_control::planning::assignment {
namespace {

namespace core = mission_planning_core;
using nlohmann::json;

const char* classification(core::ExclusionReason reason) {
    using enum core::ExclusionReason;
    switch (reason) {
    case Busy: case Charging: case Unavailable: case UnknownAvailability: case MissingStart:
    case NoFreePosition: case PositionUnavailable: case MissingLoad: case DuplicateLoad:
        return "TEMPORARY";
    case MissingEquipment: case UnsupportedAction: case StationAccess: case StationAction:
    case TransferInterfaceMismatch: case NoLoadDevice: case UnsupportedLoadType:
    case LoadDimensions: case HandlingRange: case ProfileMassLimit: case StationMassLimit:
        return "INCOMPATIBLE";
    default:
        return nullptr;
    }
}

const char* code(core::ExclusionReason value) {
    using enum core::ExclusionReason;
    switch (value) {
    case RequestedRobotMissing: return "REQUESTED_ROBOT_MISSING";
    case Busy: return "BUSY";
    case Charging: return "CHARGING";
    case Unavailable: return "UNAVAILABLE";
    case UnknownAvailability: return "UNKNOWN_AVAILABILITY";
    case MissingStart: return "MISSING_START";
    case MissionTypeNotAllowed: return "MISSION_TYPE_NOT_ALLOWED";
    case PairRestricted: return "PAIR_RESTRICTED";
    case MissingEquipment: return "MISSING_EQUIPMENT";
    case UnsupportedAction: return "UNSUPPORTED_ACTION";
    case StationAccess: return "STATION_ACCESS";
    case StationAction: return "STATION_ACTION";
    case TransferInterfaceMismatch: return "TRANSFER_INTERFACE_MISMATCH";
    case NoLoadDevice: return "NO_LOAD_DEVICE";
    case NoFreePosition: return "NO_FREE_POSITION";
    case PositionUnavailable: return "POSITION_UNAVAILABLE";
    case MissingLoad: return "MISSING_LOAD";
    case DuplicateLoad: return "DUPLICATE_LOAD";
    case LoadMismatch: return "LOAD_MISMATCH";
    case UnsupportedLoadType: return "UNSUPPORTED_LOAD_TYPE";
    case LoadDimensions: return "LOAD_DIMENSIONS";
    case HandlingRange: return "HANDLING_RANGE";
    case RobotMassLimit: return "ROBOT_MASS_LIMIT";
    case ProfileMassLimit: return "PROFILE_MASS_LIMIT";
    case StationMassLimit: return "STATION_MASS_LIMIT";
    case InvalidLoadData: return "INVALID_LOAD_DATA";
    }
    return "UNKNOWN";
}

const char* code(core::WaitReason value) {
    using enum core::WaitReason;
    switch (value) {
    case NoAvailableRobot: return "NO_AVAILABLE_ROBOT";
    case RequestedRobotUnavailable: return "REQUESTED_ROBOT_UNAVAILABLE";
    case MissingEstimate: return "MISSING_ESTIMATE";
    case TemporarilyBlocked: return "TEMPORARILY_BLOCKED";
    case NoPathInWindow: return "NO_PATH_IN_WINDOW";
    case HigherPriority: return "HIGHER_PRIORITY";
    case TimeLimit: return "TIME_LIMIT";
    case RobotAssignedElsewhere: return "ROBOT_ASSIGNED_ELSEWHERE";
    case NoCompatibleSlot: return "NO_COMPATIBLE_SLOT";
    case NoFreeSlot: return "NO_FREE_SLOT";
    case SlotAssignedElsewhere: return "SLOT_ASSIGNED_ELSEWHERE";
    }
    return "UNKNOWN";
}

const char* code(core::QueueTier value) {
    using enum core::QueueTier;
    switch (value) {
    case Critical: return "CRITICAL";
    case Protected: return "PROTECTED";
    case High: return "HIGH";
    case Normal: return "NORMAL";
    case Low: return "LOW";
    case Charging: return "CHARGING";
    case Parking: return "PARKING";
    }
    return "UNKNOWN";
}

json identity(const std::string& robot, const Registration& registration) {
    const auto id = registration(robot);
    return {{"robotId", robot}, {"registrationId", id.empty() ? json(nullptr) : json(id)}};
}

const char* issue_code(core::EstimateIssue issue) {
    using enum core::EstimateIssue;
    switch (issue) {
    case Unknown: return "UNKNOWN";
    case TemporarilyBlocked: return "TEMPORARILY_BLOCKED";
    case NoPathInWindow: return "NO_PATH_IN_WINDOW";
    case SearchLimit: return "SEARCH_LIMIT";
    }
    return "UNKNOWN";
}

json estimate(const core::PairEstimate& item, const Registration& registration) {
    const auto& pair = item.candidate;
    auto row = identity(pair.robot_id, registration);
    row["targetId"] = pair.target_id;
    row["arrivalNodeId"] = pair.arrival_node_id;
    if (const auto* cost = std::get_if<core::ApproachCost>(&item.value)) {
        row["status"] = "WITH_TRAFFIC";
        row["arrivalMs"] = cost->time.count();
        row["emptyDistanceM"] = cost->empty_distance_m;
    } else if (const auto* bound = std::get_if<core::ApproachLowerBound>(&item.value)) {
        row["status"] = "LOWER_BOUND";
        row["lowerBoundMs"] = bound->time.count();
    } else {
        row["status"] = "UNAVAILABLE";
        row["reasonCode"] = issue_code(std::get<core::EstimateIssue>(item.value));
    }
    return row;
}

} // namespace

Reports reports(const Applied& group, const Registration& registration) {
    Reports result;
    for (const auto& waiting : group.waiting)
        result[waiting.mission_id].reason = code(waiting.reason);
    for (const auto& binding : group.bindings) {
        const auto& chosen = binding.assignment;
        auto& report = result[chosen.candidate.mission_id];
        report.robot = chosen.candidate.robot_id;
        report.summary = identity(report.robot, registration);
        report.summary["targetId"] = chosen.candidate.target_id;
        report.summary["arrivalNodeId"] = chosen.candidate.arrival_node_id;
        report.summary["arrivalMs"] = chosen.approach.time.count();
        report.summary["emptyDistanceM"] = chosen.approach.empty_distance_m;
        report.reason =
            binding.mission.requested_robot_id ? "REQUESTED_ROBOT_SELECTED" : "GROUP_ASSIGNMENT";
    }
    for (const auto& entry : group.ranking) {
        if (auto it = result.find(entry.mission_id); it != result.end())
            it->second.summary["queueTier"] = code(entry.rank.tier);
    }
    for (const auto& item : group.exclusions) {
        auto it = result.find(item.mission_id);
        if (it == result.end()) continue;
        auto& report = it->second;
        if (item.reason == core::ExclusionReason::Busy && report.reason == "REQUESTED_ROBOT_UNAVAILABLE")
            report.reason = "REQUESTED_ROBOT_BUSY";
        auto row = identity(item.robot_id, registration);
        row["status"] = "EXCLUDED";
        if (const auto* kind = classification(item.reason)) row["classification"] = kind;
        row["reasonCode"] = code(item.reason);
        if (!item.detail.empty()) row["detail"] = item.detail;
        if (item.step_index) row["stepIndex"] = *item.step_index;
        if (item.operation_index) row["operationIndex"] = *item.operation_index;
        if (item.position) row["position"] = *item.position;
        report.candidates.push_back(std::move(row));
    }
    for (const auto& item : group.missing_masses) {
        if (auto it = result.find(item.mission_id); it != result.end())
            it->second.summary["missingMasses"].push_back({{"stepIndex", item.step_index},
                                                          {"operationIndex", item.operation_index}});
    }
    for (const auto& item : group.estimates) {
        if (auto it = result.find(item.candidate.mission_id); it != result.end())
            it->second.candidates.push_back(estimate(item, registration));
    }
    for (auto& [id, report] : result) {
        report.summary["decision"] = report.robot.empty() ? "WAITING" : "ASSIGNED";
        report.summary["partial"] = group.partial;
        report.summary["mapVersion"] = group.source.environment.map_version;
        report.summary["environmentRevision"] = group.source.environment.revision;
        report.summary["candidateRows"] = report.candidates.size();
    }
    return result;
}

bool apply_report(Mission& job, Report report, std::int64_t evaluated, std::int64_t now) {
    if (job.robot_id != report.robot || job.queued_at() > evaluated ||
        job.state != (report.robot.empty() ? "QUEUED" : "ASSIGNED")) return false;
    report.summary["reasonCode"] = report.reason;
    auto& trace = job.trace;
    auto previous = trace.assignment;
    if (previous.is_object()) previous.erase("evaluatedAt");
    if (previous == report.summary && trace.candidates && *trace.candidates == report.candidates) return false;
    report.summary["evaluatedAt"] = std::format("{:%FT%T}Z",
        std::chrono::sys_time<std::chrono::milliseconds>{std::chrono::milliseconds{evaluated}});
    trace.assignment = std::move(report.summary);
    trace.candidates = std::make_shared<const json>(std::move(report.candidates));
    if (report.robot.empty()) mission_trace::wait(job, report.reason, now);
    return true;
}

} // namespace fleet_control::planning::assignment
