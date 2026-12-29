#include "coordination/Passages.hpp"
#include "conflicts/ConflictDetector.hpp"

#include <algorithm>
#include <set>
#include <tuple>

namespace traffic_planning_core::coordination {
namespace {

Passage identify(const Paths& paths, const std::string& id, const ConflictVisit& point) {
    const auto& route = *paths.at(id);
    const auto index = point.visit - route.schedule->start_visit;
    return {id, point.visit, point.on_lane, point.on_lane ? route.edges.at(index - 1) : route.nodes.at(index)};
}

bool reaches_on_path(const Passage& from, const Passage& to) {
    if (from.robot_id != to.robot_id) return false;
    if (from.visit != to.visit) return from.visit < to.visit;
    return from.on_lane || !to.on_lane;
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

Orders conflicts_on_paths(const Paths& paths) {
    Orders result;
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
            result.push_back({identify(paths, link.first, *event.first), identify(paths, link.second, *event.second)});
        }
    }
    return result;
}

// Ветви делят неизменяемый результат родителя. Новое расписание даже на тех же
// рёбрах получает другой Route. До проверки могут смениться сразу несколько путей.
class BranchConflicts {
    struct Conflict {
        Milliseconds begin;
        PassageOrder order;

        auto key() const { return std::tie(begin, order.before.robot_id, order.after.robot_id); }
    };

public:
    BranchConflicts(const Paths& paths, const BranchConflicts* parent) : paths_(paths) {
        std::set<std::string_view> unchanged;
        std::vector<Paths::const_iterator> changed;
        for (auto it = paths_.begin(); it != paths_.end(); ++it) {
            if (parent && parent->contains(*it)) unchanged.insert(it->first);
            else changed.push_back(it);
        }
        if (parent) inherit(*parent, unchanged);
        for (auto a : changed) {
            for (const auto& b : paths_) {
                if (a->first < b.first) compare(*a, b);
                else if (unchanged.contains(b.first)) compare(b, *a);
            }
        }
    }

    std::optional<PassageOrder> first() const {
        if (conflicts_.empty()) return {};
        // При равном времени сохраняем порядок пар полного графа независимо от порядка пересчёта.
        return std::ranges::min_element(conflicts_, {}, &Conflict::key)->order;
    }

private:
    void inherit(const BranchConflicts& parent, const std::set<std::string_view>& unchanged) {
        for (const auto& conflict : parent.conflicts_) {
            const auto& order = conflict.order;
            if (unchanged.contains(order.before.robot_id) && unchanged.contains(order.after.robot_id)) {
                conflicts_.push_back(conflict);
            }
        }
    }

    bool contains(const Paths::value_type& path) const {
        const auto it = paths_.find(path.first);
        return it != paths_.end() && it->second == path.second;
    }

    void compare(const Paths::value_type& a, const Paths::value_type& b) {
        const auto overlap = conflicts::first_blocking_overlap(a.second->schedule->reservations,
                                                               b.second->schedule->reservations);
        if (!overlap) return;
        conflicts_.push_back({overlap->begin, {identify(paths_, a.first, overlap->first),
                                               identify(paths_, b.first, overlap->second)}});
    }

    Paths paths_;
    std::vector<Conflict> conflicts_;
};

std::optional<PassageOrder> first_conflict(Branch& branch) {
    branch.conflicts = std::make_shared<BranchConflicts>(branch.paths, branch.conflicts.get());
    return branch.conflicts->first();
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

bool cyclic(const Paths& paths, const Orders& orders) {
    // Вдоль пути время идёт от ребра к его конечному узлу, затем к следующему ребру.
    // Цикл проверяется на событиях, иначе два разных перекрёстка дадут ложный запрет.
    for (const auto& start : orders) {
        if (!active(paths, start)) continue;
        std::vector<Passage> pending{start.after};
        std::set<Passage> seen;
        while (!pending.empty()) {
            const auto current = std::move(pending.back());
            pending.pop_back();
            if (!seen.insert(current).second) continue;
            if (reaches_on_path(current, start.before)) return true;
            for (const auto& next : orders) {
                if (reaches_on_path(current, next.before) && active(paths, next)) {
                    pending.push_back(next.after);
                }
            }
        }
    }
    return false;
}

} // namespace traffic_planning_core::coordination
