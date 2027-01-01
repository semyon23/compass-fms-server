#pragma once

#include <string>

namespace fleet_control::planning {

enum class OperatorAction { Pause, Resume, Position };

struct OperatorFacts {
    bool online{};
    bool fresh{};
    bool working_map{};
    bool mismatch{};
    bool recovering{};
    bool synchronized{};
    bool localized{};
    bool paused{};
    bool busy{};
    bool safe_to_resume{};
    bool initial_position{};
};

struct OperatorDecision {
    std::string stage;
    std::string pause;
    std::string resume;
    std::string position;

    const std::string& denial(OperatorAction action) const {
        if (action == OperatorAction::Pause) return pause;
        return action == OperatorAction::Resume ? resume : position;
    }
};

// An empty denial code grants the action. Position can restore missing localization.
inline OperatorDecision decide_operator_actions(const OperatorFacts& facts) {
    if (!facts.online) return {"OFFLINE", "INVALID_STATE", "INVALID_STATE", "INVALID_STATE"};
    if (!facts.fresh) return {"AWAITING_STATE", "STATE_REQUIRED", "STATE_REQUIRED", "STATE_REQUIRED"};
    OperatorDecision decision;
    if (facts.paused) decision.pause = "ALREADY_PAUSED";
    if (!facts.working_map) {
        decision.stage = "AWAITING_MAP";
        decision.resume = decision.position = "MAP_NOT_ACTIVE";
    } else if (facts.mismatch) {
        decision.stage = "MISMATCH";
        decision.resume = decision.position = "RECOVERY_MISMATCH";
    } else if (facts.recovering || !facts.synchronized) {
        decision.stage = facts.initial_position ? "POSITION_REQUIRED" : "RECONCILING";
        decision.resume = facts.initial_position ? "POSITION_REQUIRED" : "RECOVERY_PENDING";
        if (!facts.initial_position) decision.position = "RECOVERY_PENDING";
    } else {
        decision.stage = facts.localized ? "READY" : "POSITION_REQUIRED";
        if (!facts.localized) decision.resume = "POSITION_REQUIRED";
        else if (!facts.paused) decision.resume = "NOT_PAUSED";
        else if (!facts.safe_to_resume) decision.resume = "RESUME_BLOCKED";
    }
    if (facts.busy) decision.position = "ROBOT_BUSY";
    return decision;
}

} // namespace fleet_control::planning
