#include "missions/DispatchStatus.hpp"

#include "fms_types.pb.h"
#include <google/protobuf/util/time_util.h>
#include <string_view>

namespace dispatch_status {
namespace {
namespace types = fms::v1;

std::optional<std::int64_t> millis(const google::protobuf::Timestamp& time) {
    if (!time.seconds() && !time.nanos()) return {};
    return google::protobuf::util::TimeUtil::TimestampToMilliseconds(time);
}

std::string suffix(const std::string& name, std::string_view prefix) {
    return name.starts_with(prefix) ? name.substr(prefix.size()) : std::string{};
}

bool read_step(StepState& target, const types::StepStatus& step) {
    if (!types::StepState_IsValid(step.state()) || step.state() == types::STEP_STATE_UNSPECIFIED ||
        step.attempts() < target.attempts) return false;
    const auto state = suffix(types::StepState_Name(step.state()), "STEP_STATE_");
    if (!step.attempts() && state != "PENDING" && state != "CANCELED") return false;
    if (step.attempts() && state == "PENDING") return false;
    if (target.state != "PENDING" && target.state != "RUNNING" && target.state != state) return false;
    if (target.state == "RUNNING" && state == "PENDING") return false;
    target.state = state;
    target.attempts = step.attempts();
    target.started_at_ms = millis(step.started_at());
    target.finished_at_ms = millis(step.finished_at());
    target.waiting_for_traffic = state == "RUNNING" && step.has_move() && step.move().waiting_for_release();
    target.actions = nlohmann::json::array();
    for (const auto& action : step.actions()) {
        if (action.action_id().empty() || action.action_type().empty() ||
            !types::ActionStatus_IsValid(action.status()) || action.status() == types::ACTION_STATUS_UNSPECIFIED)
            return false;
        target.actions.push_back({{"actionId", action.action_id()}, {"actionType", action.action_type()},
            {"status", suffix(types::ActionStatus_Name(action.status()), "ACTION_STATUS_")}});
    }
    return true;
}

} // namespace

std::optional<Mission> project(const Mission& current, const types::MissionStatus& status,
                               std::string_view verified_command) {
    if (current.id != status.mission_id() || current.robot_id.empty() || current.robot_id != status.robot_id() ||
        current.steps.empty() || current.steps.size() != current.step_states.size() ||
        current.steps.size() != static_cast<std::size_t>(status.steps_size()) ||
        !types::MissionState_IsValid(status.state()) || status.state() == types::MISSION_STATE_UNSPECIFIED)
        return {};

    Mission next = current;
    next.state = suffix(types::MissionState_Name(status.state()), "MISSION_STATE_");
    if (current.finished() && current.state != next.state) return {};
    if (current.state == "CANCELING" && !next.finished()) next.state = "CANCELING";
    if (!next.started_at_ms) next.started_at_ms = millis(status.started_at());
    next.finished_at_ms = millis(status.finished_at());
    next.current_step.reset();
    for (int i = 0; i < status.steps_size(); ++i) {
        const auto& step = status.steps(i);
        if (step.node_id() != "s" + std::to_string(i) || !read_step(next.step_states[i], step)) return {};
        if (next.state == "COMPLETED" && step.state() != types::STEP_STATE_COMPLETED &&
            step.state() != types::STEP_STATE_SKIPPED) return {};
        if (status.current_node_id() == step.node_id()) next.current_step = i;
    }
    if (next.finished()) {
        if (!status.current_node_id().empty() || !next.finished_at_ms) return {};
    } else {
        if (!next.current_step || next.finished_at_ms || next.step_states[*next.current_step].state != "RUNNING" ||
            (current.current_step && *next.current_step < *current.current_step)) return {};
    }
    if (status.has_error()) {
        next.error = MissionError{suffix(types::MissionErrorCode_Name(status.error().code()), "MISSION_ERROR_CODE_"),
                                  status.error().message()};
    }
    auto& command = next.trace.command;
    if (!verified_command.empty() && command.is_object() && command.value("commandId", "") == verified_command &&
        (command.value("outcome", "") == "ORDER_UNKNOWN" || command.value("outcome", "") == "ORDER_SENT"))
        command["outcome"] = "ORDER_ACCEPTED";
    return next;
}

bool matches_final(const Mission& document, const types::MissionStatus& status) {
    if (!document.finished()) return false;
    auto verified = project(document, status);
    if (!verified) return false;
    // Документы до 15.6.3 не содержат счётчика. Известную попытку сверяем строго.
    for (std::size_t i = 0; i < document.step_states.size(); ++i)
        if (!document.step_states[i].attempts) verified->step_states[i].attempts = 0;
    return mission_json(*verified) == mission_json(document);
}

} // namespace dispatch_status
