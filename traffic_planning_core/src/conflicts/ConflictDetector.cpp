#include "conflicts/ConflictDetector.hpp"
#include "reservations/Resources.hpp"

#include <algorithm>
#include <iterator>

namespace traffic_planning_core::conflicts {
namespace {

struct Use {
    ConflictVisit point;
    const OccupiedArea& area;
    std::span<const ResourceUse> resources;
    std::optional<TimeWindow> interval;
    bool delayed{};
    double minimum_gap_m{};
};

ConflictVisit visit(const ReservationSpace& space, Protection protection) {
    const bool lane = std::ranges::any_of(space.resources, [](const auto& resource) {
        return std::holds_alternative<LaneUse>(resource);
    });
    return {protection, space.visit, lane};
}

Use use(const ReservationSpace& space, Protection protection, std::optional<TimeWindow> interval,
        bool delayed = false) {
    return {visit(space, protection), space.area, space.resources, interval, delayed, space.minimum_gap_m};
}

std::vector<Use> uses(const std::string& id, const RobotReservations& robot, Milliseconds now,
                      std::span<const RequiredExit> exits, std::span<const Alternative> alternatives) {
    std::vector<Use> result;
    const TimeWindow protected_until_release{now};
    if (robot.occupancy) {
        result.push_back(use(robot.occupancy->space, Protection::Occupied, protected_until_release));
    }
    for (const auto& claim : robot.committed) {
        const auto kind = claim.pending_command ? Protection::Pending : Protection::Committed;
        result.push_back(use(claim.space, kind, protected_until_release));
    }
    for (const auto& plan : robot.planned) {
        // Прогноз выданной части дублирует уже защищённые посещения.
        if (robot.route && plan.space.visit <= robot.route->edges.size()) continue;
        result.push_back(use(plan.space, Protection::Forecast, plan.interval));
    }
    for (const auto& trial : alternatives) {
        if (trial.robot_id != id) continue;
        for (const auto& plan : trial.path) {
            result.push_back(use(plan.space, Protection::Requested, plan.interval, plan.delayed_entry));
        }
    }
    std::vector<const RequiredExit*> owned;
    for (const auto& exit : exits) {
        if (exit.robot_id == id) owned.push_back(&exit);
    }
    std::ranges::sort(owned, {}, &RequiredExit::visit);
    for (const auto* exit : owned) {
        result.push_back({{Protection::RequiredExit, exit->visit}, exit->area, {}, protected_until_release,
                          false, exit->minimum_gap_m});
    }
    return result;
}

bool delayed_by(const Use& entering, const Use& leaving) {
    return entering.delayed && leaving.interval->end == entering.interval->begin;
}

std::optional<ConflictEvent> coincidence(const Use& a, const Use& b) {
    ConflictEvent event{ConflictKind::Geometry, a.point, b.point};
    if (!a.interval || !b.interval) return event;
    const auto& x = *a.interval;
    const auto& y = *b.interval;
    if (x.overlaps(y)) {
        auto end = x.end ? x.end : y.end;
        if (x.end && y.end) end = std::min(*x.end, *y.end);
        event.overlap = TimeWindow{std::max(x.begin, y.begin), end};
    } else if (delayed_by(a, b)) {
        event.delayed_until = x.begin;
    } else if (delayed_by(b, a)) {
        event.delayed_until = y.begin;
    } else {
        return {};
    }
    return event;
}

std::optional<ConflictKind> resource_conflict(const ResourceUse& a, const ResourceUse& b) {
    using reservations::Relation;
    switch (reservations::relation(a, b)) {
    case Relation::Separate: return {};
    case Relation::Following: return ConflictKind::Following;
    case Relation::Shared: return ConflictKind::SharedResource;
    case Relation::Exclusive: return ConflictKind::Exclusive;
    case Relation::Opposing: return ConflictKind::Opposing;
    }
    return {};
}

void find_events(const Use& a, const Use& b, ConflictLink& link) {
    auto event = coincidence(a, b);
    if (!event) return;
    const auto offset = link.events.size();
    bool shared = false;
    for (const auto& first : a.resources) {
        for (const auto& second : b.resources) {
            const auto kind = resource_conflict(first, second);
            if (!kind || (*kind == ConflictKind::Following && event->delayed_until)) continue;
            if (*kind != ConflictKind::Following) shared = true;
            event->kind = *kind;
            event->resource = first;
            // Под габаритом бывает несколько звеньев одного участка. Не склеиваем разные посещения.
            if (std::find(link.events.begin() + offset, link.events.end(), *event) == link.events.end()) {
                link.events.push_back(*event);
            }
        }
    }
    if (shared || !a.area.overlaps(b.area, std::max(a.minimum_gap_m, b.minimum_gap_m))) return;
    const bool exit = a.point.protection == Protection::RequiredExit || b.point.protection == Protection::RequiredExit;
    event->kind = exit ? ConflictKind::RequiredExit : ConflictKind::Geometry;
    event->resource.reset();
    link.events.push_back(*event);
}

struct PathView {
    const std::string& id;
    std::span<const Use> visits;
};

ConflictLink compare(const ReservationTable& table, PathView a, PathView b) {
    ConflictLink link{a.id, b.id};
    const bool unknown_a = table.robots.at(a.id).unbounded;
    const bool unknown_b = table.robots.at(b.id).unbounded;
    if (unknown_a || unknown_b) {
        ConflictEvent unknown{ConflictKind::UnknownPosition};
        if (unknown_a) unknown.first = ConflictVisit{Protection::Unknown};
        if (unknown_b) unknown.second = ConflictVisit{Protection::Unknown};
        link.events.push_back(unknown);
    }
    for (const auto& first : a.visits) {
        for (const auto& second : b.visits) find_events(first, second, link);
    }
    return link;
}

using Neighbours = std::map<std::string, std::vector<std::string>, std::less<>>;

std::vector<std::vector<std::string>> components(Neighbours neighbours) {
    std::vector<std::vector<std::string>> groups;
    while (!neighbours.empty()) {
        auto& group = groups.emplace_back();
        std::vector<std::string> pending{neighbours.begin()->first};
        while (!pending.empty()) {
            auto current = neighbours.extract(pending.back());
            pending.pop_back();
            if (current.empty()) continue;
            group.push_back(std::move(current.key()));
            pending.insert(pending.end(), current.mapped().begin(), current.mapped().end());
        }
        std::ranges::sort(group);
    }
    return groups;
}

} // namespace

std::optional<BlockingOverlap> first_blocking_overlap(std::span<const PlannedReservation> first,
                                                      std::span<const PlannedReservation> second) {
    std::optional<BlockingOverlap> result;
    auto earliest = Milliseconds::max();
    for (const auto& a : first) {
        if (!a.interval || a.interval->begin >= earliest) continue;
        for (const auto& b : second) {
            if (!b.interval || !a.interval->overlaps(*b.interval)) continue;
            const auto begin = std::max(a.interval->begin, b.interval->begin);
            if (begin >= earliest || !reservations::intersects(a.space, b.space)) continue;
            earliest = begin;
            result = BlockingOverlap{begin, visit(a.space, Protection::Requested),
                                     visit(b.space, Protection::Requested)};
        }
    }
    return result;
}

ConflictGraph detect(const ReservationTable& table, Milliseconds now, std::span<const RequiredExit> exits,
                     std::span<const Alternative> alternatives) {
    std::map<std::string, std::vector<Use>, std::less<>> paths;
    Neighbours neighbours;
    for (const auto& [id, records] : table.robots) {
        paths.emplace(id, uses(id, records, now, exits, alternatives));
        neighbours.try_emplace(id);
    }
    ConflictGraph graph;
    for (auto a = paths.begin(); a != paths.end(); ++a) {
        for (auto b = std::next(a); b != paths.end(); ++b) {
            auto link = compare(table, {a->first, a->second}, {b->first, b->second});
            if (link.events.empty()) continue;
            neighbours.at(link.first).push_back(link.second);
            neighbours.at(link.second).push_back(link.first);
            graph.links.push_back(std::move(link));
        }
    }
    graph.groups = components(std::move(neighbours));
    return graph;
}

std::optional<std::string> first_external_dependency(
    const ReservationTable& table, Milliseconds now, std::span<const RequiredExit> exits,
    std::span<const Alternative> alternatives, const std::string& robot_id, std::span<const std::string> sorted_members) {
    const auto path = uses(robot_id, table.robots.at(robot_id), now, exits, alternatives);
    const PathView candidate{robot_id, path};
    // У фиксированного участника соседи в полном графе идут по возрастанию ID.
    for (const auto& [id, records] : table.robots) {
        if (id == robot_id || std::ranges::binary_search(sorted_members, id)) continue;
        const auto other = uses(id, records, now, exits, alternatives);
        const PathView neighbour{id, other};
        const auto link = id < robot_id ? compare(table, neighbour, candidate) : compare(table, candidate, neighbour);
        if (!link.events.empty()) return id;
    }
    return {};
}

} // namespace traffic_planning_core::conflicts
