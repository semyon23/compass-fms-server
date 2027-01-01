#include "routing/Sipp.hpp"
#include "motion/Continuation.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <queue>
#include <tuple>

namespace traffic_planning_core::routing {
namespace {

constexpr Milliseconds tick{1};

struct Position {
    std::string node;
    Pose pose;
    std::optional<std::string> incoming;
    ReservationSpace space;
    bool can_wait;
};

struct Label {
    Position position;
    Milliseconds arrival;
    Milliseconds last_departure; // Последний допустимый момент, включительно.
    long double driving_seconds{};
    long double penalty{};
    double distance{};
    Milliseconds waiting{};
    const Label* parent{};
    Milliseconds departure{}; // Выезд из предыдущего узла.
    ReservationSpace lane{};
    bool dominated{};

    long double cost() const {
        return driving_seconds + penalty + static_cast<long double>(waiting.count()) / 1000;
    }
};

struct Candidate {
    long double priority;
    long double penalty;
    double distance;
    std::size_t sequence;
    const Label* label;
    bool operator>(const Candidate& other) const {
        return std::tie(priority, penalty, distance, sequence) >
               std::tie(other.priority, other.penalty, other.distance, other.sequence);
    }
};

// arrival уже содержит время движения с учётом скоростей рёбер, зон и груза.
// При переходе на следующее ребро запас ожидания не возобновляется.
Milliseconds wait_until(const TimedSearch& search, const Label& step) {
    if (!search.waiting_allowance) return search.deadline;
    const auto remaining = *search.waiting_allowance - step.waiting;
    return step.arrival + std::min(remaining, search.deadline - step.arrival);
}

class Frontier {
public:
    explicit Frontier(const TimedSearch& search)
        : search_(search), last_change_(search.waiting_allowance ? search.calendar.last_change() : Milliseconds{}) {
        const auto& options = search.options;
        // После последнего ограничения вновь можно объединять одинаковые подходы к узлу.
        for (const auto& limit : options.limits) {
            // Позднее посещение не снимает ограничение манёвра. Достаточно сравнить окна выезда.
            const auto common = limit.subsequent_visits ? limit.visit : limit.visit + 1;
            last_distinct_ = std::max(last_distinct_, common);
        }
        if (options.fixed_path) last_distinct_ = std::numeric_limits<std::size_t>::max();
    }

    void offer(Label next, long double bound) {
        auto& alternatives = best_[{next.position.node, next.parent ? next.position.incoming : std::nullopt,
                                    std::min(last_distinct_, next.position.space.visit)}];
        for (const auto* old : alternatives) {
            if (dominates(*old, next)) return;
        }
        std::erase_if(alternatives, [&](Label* old) {
            if (!dominates(next, *old)) return false;
            old->dominated = true;
            return true;
        });
        auto& saved = labels_.emplace_back(std::move(next));
        alternatives.push_back(&saved);
        // PBS сравнивает время в миллисекундах. При равном прибытии петля до открытия
        // проезда не должна выигрывать у ожидания из-за доли миллисекунды.
        if (search_.options.objective == Objective::EarliestArrival) {
            const auto drive = motion::travel_duration(saved.driving_seconds + bound);
            const auto eta = static_cast<long double>(drive.value_or(Milliseconds::max()).count()) + saved.waiting.count();
            queue_.push({eta, saved.penalty, saved.distance, labels_.size(), &saved});
        } else {
            queue_.push({saved.cost() + bound, 0, 0, labels_.size(), &saved});
        }
    }

    const Label* next() {
        while (!queue_.empty()) {
            const auto* label = queue_.top().label;
            queue_.pop();
            if (!label->dominated) return label;
        }
        return nullptr;
    }

private:
    bool dominates(const Label& a, const Label& b) const {
        if (a.arrival > b.arrival || a.last_departure < b.last_departure || a.penalty > b.penalty) return false;
        if (search_.options.objective == Objective::EarliestArrival &&
            a.penalty == b.penalty && a.distance > b.distance) return false;
        // Более ранний путь может исчерпать запас до открытия проезда. После последнего
        // изменения занятости более поздний объезд уже не даёт такого преимущества.
        return wait_until(search_, a) >= std::min(last_change_, wait_until(search_, b));
    }

    const TimedSearch& search_;
    Milliseconds last_change_;
    std::size_t last_distinct_{};
    using Key = std::tuple<std::string, std::optional<std::string>, std::size_t>;
    std::map<Key, std::vector<Label*>> best_;
    std::deque<Label> labels_;
    std::priority_queue<Candidate, std::vector<Candidate>, std::greater<>> queue_;
};

bool conflicts_with(const OccupiedArea& area, const std::vector<OccupiedArea>& occupied) {
    return std::ranges::any_of(occupied, [&](const auto& other) { return area.overlaps(other); });
}

Position position(const TimedSearch& search, const std::string& id, Pose pose,
                  std::optional<std::string> incoming, std::size_t visit, const OccupiedArea& area) {
    auto space = search.resources.node(id, visit, area);
    if (search.space.goals.contains(id) && search.space.graph.stations.contains(search.goal)) {
        space.resources.emplace_back(StationUse{search.goal});
    }
    const auto reason = motion::holding_position(search.space.graph, id, area, search.start.context, search.exits);
    const bool crossing = std::ranges::any_of(space.resources, [](const auto& resource) {
        return std::holds_alternative<ConflictZoneUse>(resource);
    });
    return {id, pose, std::move(incoming), std::move(space), reason == StopReason::Candidate && !crossing};
}

Milliseconds last_in(const TimeWindow& window, Milliseconds deadline) {
    return window.end ? std::min(deadline, *window.end - tick) : deadline;
}

std::expected<Label, PlanningError> initial(const TimedSearch& search) {
    const auto& start = search.start;
    if (conflicts_with(start.area, start.context.occupied)) return std::unexpected(PlanningError::StartBlocked);
    auto origin = position(search, start.node, start.pose, start.incoming, start.visit, start.area);
    for (const auto& window : search.calendar.availability(origin.space).free) {
        if (window.begin > start.time || (window.end && start.time >= *window.end)) continue;
        const auto last = origin.can_wait ? last_in(window, search.deadline) : start.time;
        return Label{std::move(origin), start.time, last};
    }
    return std::unexpected(PlanningError::StartBlocked);
}

bool can_finish(const TimedSearch& search, const Label& current) {
    if (search.options.fixed_path &&
        current.position.space.visit - search.start.visit != search.options.fixed_path->size()) return false;
    if (!current.position.can_wait || !search.space.goals.contains(current.position.node)) return false;
    // Без известного следующего выезда цель должна допускать удержание после горизонта.
    const auto windows = search.calendar.availability(current.position.space).free;
    return !windows.empty() && !windows.back().end && windows.back().begin <= current.arrival;
}

void add_reservation(RouteSchedule& schedule, const reservations::Calendar& calendar,
                     const ReservationSpace& space, TimeWindow interval, bool delayed_entry) {
    if (interval.end && *interval.end == interval.begin) interval.end = interval.begin + tick;
    schedule.reservations.push_back({space, interval, delayed_entry});
    for (const auto& dependency : calendar.availability(space).dependencies) {
        if (std::ranges::find(schedule.dependencies, dependency) == schedule.dependencies.end()) {
            schedule.dependencies.push_back(dependency);
        }
    }
}

RouteEstimate reconstruct(const TimedSearch& search, const Label& goal) {
    RouteEstimate route;
    auto& schedule = route.schedule.emplace();
    auto& geometry = route.geometry.emplace();
    schedule.start_visit = search.start.visit;
    schedule.waiting = goal.waiting;
    route.travel_time = motion::travel_duration(goal.driving_seconds);
    route.cost_seconds = static_cast<double>(goal.cost());
    route.penalty_seconds = static_cast<double>(goal.penalty);
    route.length_m = goal.distance;
    geometry.at_goal = goal.position.space.area;

    std::vector<const Label*> path;
    for (auto* step = &goal; step; step = step->parent) path.push_back(step);
    std::ranges::reverse(path);
    schedule.visits.resize(path.size());
    // На цепочке без остановок сдвигаем весь проход до последнего места ожидания.
    Milliseconds shift{};
    for (std::size_t i = path.size(); i-- > 0;) {
        const auto& step = *path[i];
        if (step.position.can_wait) shift = Milliseconds{};
        schedule.visits[i].arrival = step.arrival + shift;
        if (i == 0) break;
        schedule.visits[i - 1].departure = step.departure + shift;
        shift += step.departure - step.parent->arrival;
    }
    for (std::size_t i = 0; i < path.size(); ++i) {
        const auto& step = *path[i];
        const auto& visit = schedule.visits[i];
        // Если выезд сдвинут ещё дальше из-за следующего окна, исходное окно уже не ограничивает его.
        const bool delayed = step.parent && step.departure > step.parent->arrival &&
                             schedule.visits[i - 1].departure == step.departure;
        if (i != 0) {
            route.edges.push_back(*step.position.incoming);
            geometry.edges.push_back(step.lane.area);
            add_reservation(schedule, search.calendar, step.lane,
                            {*schedule.visits[i - 1].departure, visit.arrival}, delayed);
        }
        route.nodes.push_back(step.position.node);
        add_reservation(schedule, search.calendar, step.position.space, {visit.arrival, visit.departure}, delayed);
    }
    return route;
}

struct DepartureRange {
    Milliseconds first;
    Milliseconds last;
};

std::optional<DepartureRange> departures(const Label& from, const TimeWindow& lane,
    const TimeWindow& destination, Milliseconds travel, Milliseconds deadline) {
    const auto first = std::max({from.arrival, lane.begin, destination.begin - travel});
    auto last = std::min(from.last_departure, last_in(destination, deadline) - travel);
    // В конце полуоткрытого интервала проезд уже можно освободить, узел занимать нельзя.
    if (lane.end) last = std::min(last, *lane.end - std::max(travel, tick));
    if (first > last) return {};
    return DepartureRange{first, last};
}

bool repeats_without_stop(const Label& from, const std::string& edge) {
    for (auto* step = &from; step && !step->position.can_wait; step = step->parent) {
        if (step->position.incoming == edge) return true;
    }
    return false;
}

class Search {
public:
    Search(const TimedSearch& search, const Distances& bounds)
        : search_(search), bounds_(bounds), frontier_(search) {}

    std::expected<RouteEstimate, PlanningError> run(Label start, SearchBudget& budget) {
        frontier_.offer(std::move(start), 0);
        const auto& graph = search_.space.graph;
        while (const auto* current = frontier_.next()) {
            if (can_finish(search_, *current)) return reconstruct(search_, *current);
            if (search_.space.goals.contains(current->position.node)) blocked_ = true;
            if (!budget.consume()) return std::unexpected(PlanningError::SearchLimitReached);
            const auto& node = graph.nodes.at(current->position.node);
            if (current->parent && !node.point.rules.through) continue;
            if (node.point.rules.usage == NodeUsage::Transit) {
                if (!current->position.incoming) return std::unexpected(PlanningError::InvalidArrival);
                const auto& entry = graph.edges.at(*current->position.incoming);
                if (!entry.next_in_transit) return std::unexpected(PlanningError::InvalidArrival);
                expand(*current, graph.edges.at(*entry.next_in_transit));
            } else {
                for (const auto& id : node.outgoing) {
                    if (budget.expired()) return std::unexpected(PlanningError::SearchLimitReached);
                    expand(*current, graph.edges.at(id));
                }
            }
        }
        if (failure_) return std::unexpected(*failure_);
        if (limited_) return std::unexpected(PlanningError::NoRouteWithinWindow);
        return std::unexpected(blocked_ ? PlanningError::RouteBlocked : PlanningError::NoRoute);
    }

private:
    void expand(const Label& from, const NetworkEdge& edge) {
        if (const auto path = search_.options.fixed_path) {
            const auto i = from.position.space.visit - search_.start.visit;
            if (i >= path->size() || (*path)[i] != edge.edge.id) return;
        }
        const auto& incoming = from.position.incoming;
        const auto turn = motion::turn(search_.space.graph, incoming ? &*incoming : nullptr, edge);
        if (turn == motion::Turn::Forbidden) return;
        const auto rejected = search_.options.rejected_exit;
        if (!from.parent && !rejected.empty() && (edge.edge.id == rejected || turn != motion::Turn::Through)) return;
        // До смены направления нужна граница, на которой можно дождаться подтверждения.
        if (turn == motion::Turn::Return && from.parent && !from.position.can_wait) return;
        const auto& target = search_.space.graph.nodes.at(edge.edge.to).point;
        const auto lower = bounds_.find(edge.edge.to);
        if (lower == bounds_.end() && target.rules.usage != NodeUsage::Transit) return;
        if (repeats_without_stop(from, edge.edge.id)) return;
        if (search_.start.closed_edge == edge.edge.id) {
            blocked_ = true;
            return;
        }
        const auto leg = search_.space.leg(edge, from.position.pose);
        if (!leg) {
            if (leg.error() != PlanningError::NoRoute) failure_ = leg.error();
            return;
        }
        if (conflicts_with(*leg->swept, search_.start.context.occupied)) {
            blocked_ = true;
            return;
        }
        const auto driving = from.driving_seconds + static_cast<long double>(leg->length_m) / leg->speed_mps;
        const auto total = motion::travel_duration(driving);
        const auto penalty = from.penalty + edge.edge.cost;
        if (!total || !std::isfinite(from.distance + leg->length_m) ||
            driving + penalty > std::numeric_limits<double>::max()) {
            failure_ = PlanningError::RouteOutOfRange;
            return;
        }
        const auto travel = *total - *motion::travel_duration(from.driving_seconds);
        if (travel > search_.deadline - from.arrival) {
            limited_ = true;
            return;
        }
        const auto visit = from.position.space.visit + 1;
        const auto lane = search_.resources.lane(edge, visit, *leg->swept);
        const auto next = position(search_, edge.edge.to, {target.position, leg->heading_rad},
                                   edge.edge.id, visit, *leg->at_end);
        const auto bound = lower == bounds_.end() ? 0 : lower->second;
        schedule(from, {next, {}, {}, driving, penalty, from.distance + leg->length_m,
                        {}, &from, {}, lane}, travel, bound);
    }

    void schedule(const Label& from, Label next, Milliseconds travel, long double bound) {
        const auto lanes = search_.calendar.availability(next.lane).free;
        const auto nodes = search_.calendar.availability(next.position.space).free;
        if (lanes.empty() || nodes.empty()) {
            blocked_ = true;
            return;
        }
        bool reached = false;
        const auto latest_start = wait_until(search_, from);
        // Оба ряда окон упорядочены. Сравниваем их в шкале выезда из исходного узла.
        auto lane = lanes.begin();
        auto node = nodes.begin();
        while (lane != lanes.end() && node != nodes.end()) {
            if (const auto range = departures(from, *lane, *node, travel, search_.deadline)) {
                if (range->first > latest_start) break;
                reached = true;
                next.arrival = range->first + travel;
                next.departure = range->first;
                next.last_departure = next.position.can_wait ? last_in(*node, search_.deadline) : range->last + travel;
                next.waiting = from.waiting + (range->first - from.arrival);
                frontier_.offer(next, bound);
            }
            const auto lane_last = lane->end ? *lane->end - std::max(travel, tick) : search_.deadline;
            const auto node_last = last_in(*node, search_.deadline) - travel;
            if (lane_last <= node_last) ++lane;
            if (node_last <= lane_last) ++node;
        }
        if (!reached) limited_ = true;
    }

    const TimedSearch& search_;
    const Distances& bounds_;
    Frontier frontier_;
    std::optional<PlanningError> failure_;
    bool limited_{};
    bool blocked_{};
};

} // namespace

std::expected<RouteEstimate, PlanningError> sipp(const TimedSearch& search, SearchBudget& budget) {
    auto start = initial(search);
    if (!start) return std::unexpected(start.error());
    if (can_finish(search, *start)) return reconstruct(search, *start);
    std::optional<Distances> local;
    const auto* bounds = search.options.bounds;
    if (!bounds) {
        auto result = reverse_dijkstra(search.space, budget);
        if (!result) return std::unexpected(result.error());
        bounds = &local.emplace(std::move(*result));
    }
    const auto& node = search.space.graph.nodes.at(search.start.node);
    if (node.point.rules.usage != NodeUsage::Transit && !bounds->contains(search.start.node)) {
        return std::unexpected(PlanningError::NoRoute);
    }
    return Search(search, *bounds).run(std::move(*start), budget);
}

} // namespace traffic_planning_core::routing
