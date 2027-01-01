#include "missions/Visits.hpp"
#include "missions/MissionLoads.hpp"

#include <algorithm>
#include <format>
#include <utility>

namespace visits {
namespace {

bool contains(const MissionStep& step, std::string_view type) {
    return std::ranges::any_of(step.actions, [&](const auto& action) {
        return action.is_object() && action.value("actionType", "") == type;
    });
}

void merge(StepState& drop, const StepState& pick) {
    for (const auto& action : pick.actions) drop.actions.push_back(action);
    if (drop.state != "COMPLETED") return;
    drop.state = pick.state == "PENDING" ? "RUNNING" : pick.state;
    drop.finished_at_ms = pick.finished_at_ms;
    drop.waiting_for_traffic = pick.waiting_for_traffic;
    drop.attempts = std::max(drop.attempts, pick.attempts);
}

} // namespace

std::string exchange_error(const MissionStep& step) {
    if (!contains(step, "pick") || !contains(step, "drop")) return {};
    if (step.actions.size() != 2 || step.actions.front().at("actionType") != "drop")
        return "exchange requires exactly drop followed by pick";
    if (!step.after_drop_mission_id.empty()) return "exchange cannot reference another drop mission";
    for (const auto& action : step.actions)
        if (action.contains("blockingType") && action.at("blockingType") != "HARD") return "exchange requires HARD actions";
    const auto drop = mission_loads::load_id(step.actions.front());
    const auto pick = mission_loads::load_id(step.actions.back());
    if (drop.empty() || pick.empty() || drop == pick) return "exchange requires distinct load IDs";
    return {};
}

void prepare(Mission& mission) {
    std::vector<MissionStep> result;
    for (std::size_t i = 0; i < mission.steps.size(); ++i) {
        auto& step = mission.steps[i];
        for (std::size_t j = 0; j < step.actions.size(); ++j)
            step.actions[j]["actionId"] = std::format("{}-visit{}-op{}", mission.id, i, j);
        if (contains(step, "drop") && contains(step, "pick")) {
            MissionStep pick;
            pick.node_id = step.node_id;
            pick.exchange_pick = true;
            pick.actions.push_back(std::move(step.actions.back()));
            step.actions.erase(1);
            result.push_back(std::move(step));
            result.push_back(std::move(pick));
        } else {
            result.push_back(std::move(step));
        }
    }
    mission.steps = std::move(result);
}

bool has_exchange(const Mission& mission) {
    return std::ranges::any_of(mission.steps, &MissionStep::exchange_pick);
}

std::size_t index(const Mission& mission, std::size_t step) {
    const auto limit = std::min(step + 1, mission.steps.size());
    return step - std::count_if(mission.steps.begin(), mission.steps.begin() + limit,
                                [](const auto& part) { return part.exchange_pick; });
}

Mission display(const Mission& mission) {
    Mission view = mission;
    view.steps.clear();
    view.step_states.clear();
    for (std::size_t i = 0; i < mission.steps.size(); ++i) {
        const auto& part = mission.steps[i];
        if (!part.exchange_pick) {
            view.steps.push_back(part);
            if (i < mission.step_states.size()) view.step_states.push_back(mission.step_states[i]);
            continue;
        }
        view.steps.back().actions.push_back(part.actions.at(0));
        if (i < mission.step_states.size()) merge(view.step_states.back(), mission.step_states[i]);
    }
    if (mission.current_step) view.current_step = static_cast<int>(index(mission, *mission.current_step));
    return view;
}

} // namespace visits
