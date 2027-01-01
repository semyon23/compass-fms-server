#include "missions/MissionLoads.hpp"

#include <algorithm>

namespace mission_loads {

static std::string_view field(const nlohmann::json& object, std::string_view key) {
    const auto value = object.find(key);
    return value != object.end() && value->is_string() ? value->get_ref<const std::string&>() : std::string_view{};
}

std::string_view load_id(const nlohmann::json& action) {
    const auto params = action.find("actionParameters");
    if (params == action.end() || !params->is_array()) return {};
    for (const auto& param : *params)
        if (field(param, "key") == "loadId") return field(param, "value");
    return {};
}

std::string_view pickup_load(const MissionStep& step) {
    std::string_view load;
    for (const auto& action : step.actions) {
        if (field(action, "actionType") != "pick") continue;
        if (!load.empty() || load_id(action).empty()) return {};
        load = load_id(action);
    }
    return load;
}

const std::string& drop_source(const MissionStep& step) {
    return step.after_drop_mission_id.empty() ? step.inferred_drop_mission_id : step.after_drop_mission_id;
}

bool supplies(const Mission& source, const Mission& pickup, std::size_t step, bool completed) {
    const auto& target = pickup.steps.at(step);
    const auto load = pickup_load(target);
    if (load.empty() || source.id == pickup.id || source.map_id != pickup.map_id) return false;
    for (std::size_t i = 0; i < source.steps.size(); ++i) {
        const auto& candidate = source.steps[i];
        if (candidate.node_id != target.node_id) continue;
        const auto drop = std::ranges::find_if(candidate.actions, [&](const auto& action) {
            return field(action, "actionType") == "drop" && load_id(action) == load;
        });
        if (drop == candidate.actions.end()) continue;
        if (!completed) return true;
        const auto id = field(*drop, "actionId");
        if (id.empty() && std::ranges::count_if(candidate.actions, [](const auto& action) {
                return field(action, "actionType") == "drop";
            }) != 1) continue;
        // COMPLETED относится к шагу конкретной миссии. Проверяем также
        // успешный drop из принятого dispatch состояния этой попытки.
        if (i < source.step_states.size() && source.step_states[i].state == "COMPLETED" &&
            std::ranges::any_of(source.step_states[i].actions, [&](const auto& action) {
                return (id.empty() || id == field(action, "actionId")) &&
                       field(action, "actionType") == "drop" && field(action, "status") == "FINISHED";
            })) return true;
    }
    return false;
}

std::optional<std::size_t> link_sources(Mission& mission, std::span<Mission* const> accepted) {
    for (std::size_t i = 0; i < mission.steps.size(); ++i) {
        auto& step = mission.steps[i];
        if (step.exchange_pick || !drop_source(step).empty() || pickup_load(step).empty()) continue;
        const Mission* match = nullptr;
        for (const auto* source : accepted) {
            if (!supplies(*source, mission, i, false)) continue;
            if (match) return i;
            match = source;
        }
        if (match) step.inferred_drop_mission_id = match->id;
    }
    return {};
}

} // namespace mission_loads
