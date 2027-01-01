#include "missions/MissionLifecycle.hpp"

#include <algorithm>
#include <utility>

namespace mission_lifecycle {

bool queue_before(const Mission& left, const Mission& right) {
    if (left.priority != right.priority) return left.priority > right.priority;
    if (left.queued_at() != right.queued_at()) return left.queued_at() < right.queued_at();
    return left.id < right.id;
}

bool assign(Mission& mission, const std::string& robot, std::int64_t now) {
    if (mission.state != "QUEUED" || !mission.robot_id.empty() || robot.empty()) return false;
    if (!mission.requested_robot_id.empty() && mission.requested_robot_id != robot) return false;
    mission.state = "ASSIGNED";
    mission.robot_id = robot;
    mission.assigned_at_ms = now;
    mission.trace.attempt_id = mission.id + "/" + std::to_string(++mission.trace.attempts);
    return true;
}

bool return_unstarted(Mission& mission) {
    if (mission.state != "ASSIGNED" || mission.started_at_ms || mission.current_step) return false;
    mission.state = "QUEUED";
    mission.robot_id.clear();
    mission.assigned_at_ms.reset();
    return true;
}

void finish_unstarted(Mission& mission, std::optional<MissionError> error, std::int64_t now) {
    mission.state = error ? "FAILED" : "CANCELED";
    mission.error = std::move(error);
    mission.finished_at_ms = now;
    for (auto& step : mission.step_states) {
        if (step.state == "PENDING" || step.state == "RUNNING") {
            step.state = "CANCELED";
            step.waiting_for_traffic = false;
        }
    }
}

Cancel request_cancel(Mission& mission, std::int64_t now) {
    if (mission.finished()) return Cancel::Finished;
    if (mission.state == "CANCELING") return Cancel::AlreadyRequested;
    if (mission.state == "QUEUED" && mission.robot_id.empty()) {
        finish_unstarted(mission, std::nullopt, now);
        return Cancel::ClosedInQueue;
    }
    mission.state = "CANCELING";
    return Cancel::NotifyDispatch;
}

namespace {

bool nonempty(const nlohmann::json& object, const char* key) {
    auto field = object.find(key);
    return field != object.end() && field->is_string() && !field->get_ref<const std::string&>().empty();
}

bool valid_step(const MissionStep& step, const StepState& progress) {
    if (step.node_id.empty() || !step.actions.is_array() || !progress.actions.is_array()) return false;
    if (!step.after_drop_mission_id.empty() && !step.inferred_drop_mission_id.empty()) return false;
    const auto& state = progress.state;
    if (state != "PENDING" && state != "RUNNING" && state != "COMPLETED" &&
        state != "FAILED" && state != "SKIPPED" && state != "CANCELED") return false;
    for (const auto& action : step.actions)
        if (!check_action(action).valid()) return false;
    for (const auto& action : progress.actions)
        if (!nonempty(action, "actionId") || !nonempty(action, "actionType") || !nonempty(action, "status"))
            return false;
    return true;
}

} // namespace

ActionCheck check_action(const nlohmann::json& action) {
    const auto blocking = action.find("blockingType");
    const auto params = action.find("actionParameters");
    const bool valid_blocking = blocking == action.end() || blocking->is_null() ||
        *blocking == "NONE" || *blocking == "SOFT" || *blocking == "SINGLE" || *blocking == "HARD";
    const bool valid_params = params == action.end() || params->is_null() ||
        (params->is_array() && std::ranges::all_of(*params, [](const auto& item) {
            return item.contains("key") && item.at("key").is_string() && item.contains("value");
        }));
    return {nonempty(action, "actionType"), valid_blocking, valid_params};
}

bool valid_active(const Mission& mission) {
    if (mission.id.empty() || mission.map_id.empty() || mission.name.empty() || mission.priority > 3 ||
        !valid_equipment(mission.required_equipment) ||
        mission.finished_at_ms || mission.steps.empty() || mission.step_states.size() != mission.steps.size())
        return false;
    if (const auto& trip = mission.service) {
        if (mission.requested_robot_id.empty() || !mission.yield_from.empty() || mission.transit_yield ||
            trip->approach.empty() || !trip->map_version || mission.steps.size() != 1 ||
            (trip->kind == ServiceKind::ClearPath) != !trip->waiting_for.empty()) return false;
        const auto& actions = mission.steps.front().actions;
        if (trip->kind == ServiceKind::Charging) {
            if (!actions.is_array() || actions.size() != 1 || !actions.front().contains("actionType") ||
                actions.front().at("actionType") != "startCharging") return false;
        } else if (!actions.empty()) return false;
    }
    if (mission.current_step && (*mission.current_step < 0 ||
        static_cast<std::size_t>(*mission.current_step) >= mission.steps.size())) return false;
    const auto& state = mission.state;
    if (state == "QUEUED") {
        if (!mission.robot_id.empty() || mission.assigned_at_ms || mission.started_at_ms || mission.current_step)
            return false;
    } else {
        if (state != "ASSIGNED" && state != "RUNNING" && state != "PAUSED" && state != "CANCELING") return false;
        if (mission.robot_id.empty() ||
            (!mission.requested_robot_id.empty() && mission.requested_robot_id != mission.robot_id)) return false;
    }
    for (std::size_t i = 0; i < mission.steps.size(); ++i) {
        const auto& step = mission.steps[i];
        const auto& progress = mission.step_states[i];
        if (!valid_step(step, progress) || step.after_drop_mission_id == mission.id ||
            step.inferred_drop_mission_id == mission.id) return false;
        if ((state == "QUEUED" || state == "ASSIGNED") && progress.state != "PENDING") return false;
    }
    return true;
}

} // namespace mission_lifecycle
