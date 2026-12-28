#include "coordination/Clearance.hpp"

#include <algorithm>
#include <set>

namespace traffic_planning_core::coordination {
namespace {

const ClearPath* last_dependency(const ClearPath& request, const Starts& starts) {
    std::set<std::string> seen;
    const auto* step = &request;
    while (seen.insert(step->blocker).second) {
        const auto it = starts.find(step->blocker);
        if (it == starts.end()) return nullptr;
        if (it->second.initial) return step;
        if (!it->second.clearance) return nullptr;
        step = &*it->second.clearance;
    }
    return nullptr;
}

std::optional<Passage> exit_from(const std::string& id, const RouteEstimate& route,
                                 const ReservationSpace& required) {
    const auto& schedule = *route.schedule;
    // Учитываем повторный заезд и удержание цели. Выдача требует отдельной проверки факта выхода.
    if (reservations::intersects(required, schedule.reservations.back().space)) return {};
    for (std::size_t i = 1; i < route.nodes.size(); ++i) {
        if (!reservations::intersects(required, schedule.reservations[2 * i].space)) {
            return Passage{id, schedule.start_visit + i, false, route.nodes[i]};
        }
    }
    return {};
}

} // namespace

Clearance::Clearance(const Starts& starts, const Members& members) {
    for (const auto& id : members) {
        const auto it = starts.find(id);
        if (it == starts.end() || !it->second.clearance) continue;
        auto& request = requests_.emplace_back(*it->second.clearance);
        const auto* end = last_dependency(request, starts);
        if (!end) {
            if (starts.contains(request.blocker)) request.status = ClearanceStatus::NoExit;
            continue;
        }
        request.status = ClearanceStatus::AwaitingExit;
        const auto own = starts.at(end->blocker).job.movement.priority;
        chains_.push_back({request.waiting, end->blocker, end->required, it->second.job.movement.priority, own});
    }
}

bool Clearance::deferred(const std::string& robot) const {
    return std::ranges::any_of(chains_, [&](const auto& chain) { return chain.source.passage.robot_id == robot; });
}

std::optional<Transfers> Clearance::evaluate(const Paths& paths) const {
    Transfers result;
    for (const auto& chain : chains_) {
        const auto exit = exit_from(chain.executor, *paths.at(chain.executor), chain.required);
        if (!exit) return {};
        if (chain.priority > chain.own) result.push_back({chain.source, *exit, chain.priority});
    }
    return result;
}

} // namespace traffic_planning_core::coordination
