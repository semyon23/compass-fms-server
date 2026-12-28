#include "coordination/Passages.hpp"
#include "conflicts/ConflictDetector.hpp"

#include <algorithm>
#include <set>

namespace traffic_planning_core::coordination {
namespace {

Passage identify(const Paths& paths, const std::string& id, const ConflictVisit& point) {
    const auto& route = *paths.at(id);
    const auto index = point.visit - route.schedule->start_visit;
    return {id, point.visit, point.on_lane, point.on_lane ? route.edges.at(index - 1) : route.nodes.at(index)};
}

} // namespace

// Одинаковый номер посещения после объезда может указывать на другое ребро.
const PlannedReservation* reservation_at(const Paths& paths, const Passage& point) {
    const auto& route = *paths.at(point.robot_id);
    const auto& schedule = *route.schedule;
    if (point.visit < schedule.start_visit) return nullptr;
    const auto i = point.visit - schedule.start_visit;
    if (i >= route.nodes.size() || (point.on_lane && i == 0)) return nullptr;
    if ((point.on_lane ? route.edges[i - 1] : route.nodes[i]) != point.element_id) return nullptr;
    return &schedule.reservations.at(i * 2 - (point.on_lane ? 1 : 0));
}

namespace {

bool reaches_on_path(const Passage& from, const Passage& to) {
    if (from.robot_id != to.robot_id) return false;
    if (from.visit != to.visit) return from.visit < to.visit;
    return from.on_lane || !to.on_lane;
}

void visit_conflicts(const Paths& paths, const auto& visit) {
    ReservationTable participants;
    std::vector<conflicts::Alternative> trials;
    for (const auto& [id, route] : paths) {
        participants.robots[id].unbounded = false;
        trials.push_back({id, route->schedule->reservations});
    }
    const auto graph = conflicts::detect(participants, {}, {}, trials);
    for (const auto& link : graph.links) {
        for (const auto& event : link.events) {
            if (!event.overlap || event.kind == ConflictKind::Following) continue;
            visit(event.overlap->begin, PassageOrder{identify(paths, link.first, *event.first),
                                                     identify(paths, link.second, *event.second)});
        }
    }
}

} // namespace

Orders conflicts_on_paths(const Paths& paths) {
    Orders result;
    visit_conflicts(paths, [&](Milliseconds, PassageOrder pair) { result.push_back(std::move(pair)); });
    return result;
}

std::optional<PassageOrder> first_conflict(const Paths& paths) {
    std::optional<PassageOrder> result;
    auto earliest = Milliseconds::max();
    visit_conflicts(paths, [&](Milliseconds start, PassageOrder pair) {
        if (start >= earliest) return;
        earliest = start;
        result = std::move(pair);
    });
    return result;
}

bool active(const Paths& paths, const PassageOrder& order) {
    const auto* first = reservation_at(paths, order.before);
    const auto* second = reservation_at(paths, order.after);
    return first && second && reservations::intersects(first->space, second->space);
}

bool satisfied(const Paths& paths, const PassageOrder& order) {
    if (!active(paths, order)) return true;
    const auto& first = reservation_at(paths, order.before)->interval;
    const auto& second = reservation_at(paths, order.after)->interval;
    return first && second && first->end && *first->end <= second->begin;
}

bool cyclic(const Branch& branch) {
    // Вдоль пути время идёт от ребра к его конечному узлу, затем к следующему ребру.
    // Цикл проверяется на событиях, иначе два разных перекрёстка дадут ложный запрет.
    for (const auto& start : branch.orders) {
        if (!active(branch.paths, start)) continue;
        std::vector<Passage> pending{start.after};
        std::set<Passage> seen;
        while (!pending.empty()) {
            const auto current = std::move(pending.back());
            pending.pop_back();
            if (!seen.insert(current).second) continue;
            if (reaches_on_path(current, start.before)) return true;
            for (const auto& next : branch.orders) {
                if (reaches_on_path(current, next.before) && active(branch.paths, next)) {
                    pending.push_back(next.after);
                }
            }
        }
    }
    return false;
}

std::vector<reservations::PassageLimit> limits_for(const TransportNetwork& graph,
                                                   const Branch& branch, const std::string& robot) {
    std::vector<reservations::PassageLimit> limits;
    for (const auto& order : branch.orders) {
        const auto& point = order.after;
        if (point.robot_id != robot) continue;
        const auto* leader = reservation_at(branch.paths, order.before);
        if (!leader) continue;
        const ResourceUse target = point.on_lane ? ResourceUse{LaneUse{graph.edges.at(point.element_id).lane}}
                                                 : ResourceUse{NodeUse{point.element_id}};
        limits.push_back({point.visit, target, *leader});
    }
    return limits;
}

} // namespace traffic_planning_core::coordination
