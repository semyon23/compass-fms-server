#include "planning/assignment/Assignment.hpp"

#include <algorithm>
#include <vector>

namespace fleet_control::planning::assignment {
namespace {

using mission_planning_core::Load;
using mission_planning_core::LoadAction;
using mission_planning_core::LoadOperation;

bool identifies(const Load& expected, const Load& actual) {
    if (!expected.load_id.empty()) return expected.load_id == actual.load_id;
    if (expected.position) return expected.position == actual.position;
    return expected.load_type.empty() || expected.load_type == actual.load_type;
}

bool confirmed(const LoadOperation& operation, const std::vector<Load>& loads) {
    const auto& expected = operation.load;
    const auto matches = [&](const Load& cargo) { return identifies(expected, cargo); };
    if (operation.action == LoadAction::Drop) return std::ranges::none_of(loads, matches);
    if (std::ranges::count_if(loads, matches) != 1) return false;
    const auto& actual = *std::ranges::find_if(loads, matches);
    return (expected.load_type.empty() || expected.load_type == actual.load_type) &&
           (!expected.position || expected.position == actual.position);
}

} // namespace

std::size_t Binding::visit_index() const {
    const auto& steps = mission.requirements.steps;
    if (step.index >= steps.size()) return step.index;
    return step.index - std::count_if(steps.begin(), steps.begin() + step.index + 1,
                                      [](const auto& part) { return part.continues_visit; });
}

bool Binding::expects_pick() const {
    const auto& steps = mission.requirements.steps;
    if (step.index + 1 < steps.size() && steps[step.index + 1].continues_visit) return true;
    return step.index < steps.size() &&
           std::ranges::contains(steps[step.index].load_operations, LoadAction::Pick, &LoadOperation::action);
}

bool Binding::cargo_confirmed(const snapshots::LiveState& state, bool completed) const {
    const auto& steps = mission.requirements.steps;
    if (step.index >= steps.size()) return false;
    std::vector<const LoadOperation*> effects;
    // Последняя операция определяет ожидаемое состояние груза, включая обмен на одной станции.
    for (std::size_t i = 0; i < step.index + completed; ++i) {
        for (const auto& operation : steps[i].load_operations) {
            std::erase_if(effects, [&](const auto* earlier) { return identifies(operation.load, earlier->load); });
            effects.push_back(&operation);
        }
    }
    if (effects.empty()) return true;
    const auto& inputs = state.robot;
    const auto& geometry = inputs.motion.geometry;
    if (!inputs.assignment || !geometry || !geometry->loads) return false;
    const auto& loads = inputs.assignment->current_loads;
    if (loads.empty() != geometry->loads->empty()) return false;
    return std::ranges::all_of(effects, [&](const auto* operation) { return confirmed(*operation, loads); });
}

} // namespace fleet_control::planning::assignment
