#include "coordination/flow/Review.hpp"
#include "coordination/flow/BaseChecks.hpp"

#include <algorithm>
#include <limits>
#include <tuple>

namespace traffic_planning_core::flow {
namespace {

struct Entry {
    bool forward;
    std::size_t visit;
};

using Entries = std::map<std::size_t, Entry>;

std::optional<Obstacle> gate(const Traffic& traffic, Entries& path, const std::string& id,
                             std::size_t index, Entry entry) {
    const auto access = access_to(traffic, id, index);
    if (access.phase == FlowPhase::Blocked) return Obstacle{FlowReason::InconsistentFlow};
    if (access.forward && entry.forward != access.forward) return Obstacle{FlowReason::Opposing};
    const auto [it, first] = path.emplace(index, entry);
    if (!first && it->second.forward != entry.forward) return Obstacle{FlowReason::Opposing};
    if (access.holds || access.lateral) return {};
    if (access.phase == FlowPhase::Draining || access.merging) return Obstacle{FlowReason::Draining};
    if (access.full) return Obstacle{FlowReason::Capacity};
    return {};
}

std::optional<Obstacle> check_edge(const Traffic& traffic, const Participant& robot, std::size_t edge,
                                   Entries& path) {
    if (!robot.follows_route(edge)) return Obstacle{FlowReason::PlanChanged};
    const auto& execution = robot.execution;
    if (robot.scheduled_wait(edge)) return Obstacle{FlowReason::ScheduledWait};
    const auto& id = execution.id.robot_id;
    if (!robot.can_take(traffic.request.environment.network(), edge)) return Obstacle{FlowReason::Opposing};
    const auto& name = execution.edges[edge];
    const auto use = traffic.use(name);
    if (auto stop = gate(traffic, path, id, use.index, {use.forward, edge + 1})) return stop;

    // Боковой въезд занимает точку слияния до начала первого продольного ребра.
    const auto& node = traffic.request.environment.network().edges.at(name).edge.to;
    const auto junction = traffic.junctions.find(node);
    if (junction == traffic.junctions.end()) return {};
    for (const auto index : junction->second) {
        if (index == use.index || traffic.sections[index].rights.contains(id)) continue;
        if (edge + 1 == execution.edges.size() || !robot.follows_route(edge + 1)) return Obstacle{FlowReason::NoStop};
        const auto next = traffic.use(execution.edges[edge + 1]);
        if (next.index != index) return Obstacle{FlowReason::NoStop};
        if (auto stop = gate(traffic, path, id, index, {next.forward, edge + 1})) return stop;
    }
    return {};
}

bool approaches_crossing(const TransportNetwork& graph, const ExecutionState& path,
                         const ReservationSpace& lane) {
    if (conflict_zone(lane)) return true;
    const auto& edge = graph.edges.at(path.edges.at(lane.visit - 1)).edge;
    if (graph.nodes.at(edge.to).junction) return true;
    // У пересекающихся траекторий может не быть общей вершины. Проверяем весь
    // переход до въезда, в том числе если внутри несколько точек Transit.
    if (graph.crossing_paths.empty()) return false;
    for (const auto index : graph.nodes.at(edge.from).outgoing_transitions) {
        if (graph.transitions[index].edges.front() == edge.id) {
            return !graph.crossing_paths[index].conflicts.empty();
        }
    }
    return false;
}

std::optional<Obstacle> check_current(const Traffic& traffic, const Trial& trial, const Participant& robot) {
    const auto& id = robot.execution.id.robot_id;
    if (!robot.report.accepted || robot.records.unbounded ||
        !robot.records.occupancy || !robot.execution.surroundings) return Obstacle{FlowReason::InsufficientData};
    for (const auto& report : traffic.review.sections) {
        if (report.phase == FlowPhase::Blocked &&
            std::ranges::find(report.holders, id) != report.holders.end()) return Obstacle{FlowReason::InconsistentFlow};
        for (const auto& gap : report.gaps) {
            if (gap.follower != id) continue;
            if (!gap.required_m) return Obstacle{FlowReason::InsufficientData, gap.leader};
            if (gap.available_m < *gap.required_m) return Obstacle{FlowReason::Spacing, gap.leader};
        }
    }
    if (robot.report.base_needs_review) return Obstacle{FlowReason::UnsafeBase};
    if (auto stop = trial.check(id, robot.records.occupancy->space)) return stop;
    for (const auto& claim : robot.records.committed) {
        if (claim.space.visit == robot.execution.base_end && conflict_zone(claim.space) &&
            std::ranges::any_of(claim.space.resources, [](const auto& r) { return std::holds_alternative<NodeUse>(r); })) {
            return Obstacle{FlowReason::UnsafeBase};
        }
        if (auto stop = trial.check(id, claim.space)) return stop;
    }
    return {};
}

void register_entries(Traffic& traffic, const Entries& path, const std::string& id, std::size_t through) {
    for (const auto& [index, entry] : path) {
        if (entry.visit > through) continue;
        auto& report = traffic.review.sections[index];
        report.forward = entry.forward;
        if (std::ranges::find(report.holders, id) == report.holders.end()) report.entries.push_back(id);
    }
}

FlowLimit examine(Traffic& traffic, Trial& trial, const Participant& robot, const FlowLimits& ceilings,
                  const Manoeuvres& manoeuvres) {
    const auto& execution = robot.execution;
    const auto& id = execution.id.robot_id;
    const auto base = execution.base_end;
    if (robot.pending()) return {base, base, FlowReason::PendingCommand};
    const auto ceiling = ceilings.find(id);
    if (ceiling != ceilings.end() && ceiling->second.through == base) return ceiling->second;
    if (base == execution.edges.size()) return {base, base};
    if (!robot.ready()) return {base, base, FlowReason::NoStop};
    const auto& policy = traffic.request.admission;
    const auto manoeuvre = manoeuvres.find(id);
    const auto horizon = policy && manoeuvre == manoeuvres.end() ? policy->horizon : std::nullopt;
    const auto& review = robot.report.base_review;
    if (horizon && !review) return {base, {}, FlowReason::InsufficientData};
    if (horizon && !robot.must_clear_junction()) {
        const bool covered = review->remaining_m >= horizon->base_length_m && !review->last_chance();
        if (covered || !review->due()) return {base, base, FlowReason::BaseSufficient};
    }

    Entries path;
    FlowLimit limit{base, base, FlowReason::NoStop};
    const auto& visits = robot.report.visits;
    bool can_renew_before_stop = false;
    const auto& graph = traffic.request.environment.network();
    for (const auto& plan : robot.records.planned) {
        const auto& space = plan.space;
        if (space.visit <= base) continue;
        if (ceiling != ceilings.end() && space.visit > *ceiling->second.through) {
            limit.reason = ceiling->second.reason;
            limit.blocker = ceiling->second.blocker;
            break;
        }
        const auto& visit = visits.at(space.visit - visits.front().visit);
        const bool lane = std::ranges::any_of(space.resources, [](const auto& r) {
            return std::holds_alternative<LaneUse>(r);
        });
        if (lane && can_renew_before_stop && approaches_crossing(graph, execution, space)) {
            limit.reason = FlowReason::BeforeCrossing;
            break;
        }
        auto stop = lane ? check_edge(traffic, robot, space.visit - 1, path) : std::optional<Obstacle>{};
        if (!stop) stop = trial.check(id, space);
        if (stop) {
            limit.reason = stop->reason;
            limit.blocker = stop->owner;
            break;
        }
        if (robot.approach_end && space.visit > *robot.approach_end) {
            limit.reason = FlowReason::Opposing;
            break;
        }
        if (lane) continue;
        if (!robot.can_hold(space)) {
            limit.reason = visit.stop == StopReason::RequiredExit ? FlowReason::RequiredExit : FlowReason::NoStop;
            continue;
        }
        limit.through = space.visit;
        limit.reason = FlowReason::EndOfRoute;
        if (space.visit == execution.edges.size()) break;
        if (manoeuvre != manoeuvres.end() && space.visit >= manoeuvre->second) {
            limit.reason = FlowReason::WaitCycle;
            break;
        }
        if (!horizon) continue;
        // Порог запускает проверку. Возможность получить State до перекрёстка оцениваем отдельно.
        can_renew_before_stop = visit.distance_m > review->next_state_distance_m;
        if (can_renew_before_stop && visit.distance_m >= horizon->base_length_m) {
            limit.reason = FlowReason::TargetDistance;
            break;
        }
    }
    // Пробный пакет только добавляет защиту. Ни один участник не освобождает путь по прогнозу.
    register_entries(traffic, path, id, *limit.through);
    trial.include(robot, *limit.through);
    return limit;
}

using Order = std::tuple<bool, std::size_t, double, Milliseconds, int, std::string>;

Order order(const Traffic& traffic, const Participant& robot) {
    const auto& execution = robot.execution;
    const auto& id = execution.id.robot_id;
    const auto edge = execution.base_end ? execution.base_end - 1 : 0;
    const auto index = execution.edges.empty() ? traffic.sections.size() : traffic.use(execution.edges[edge]).index;
    double front = -std::numeric_limits<double>::infinity();
    bool entering = true;
    auto since = traffic.request.snapshot.now;
    if (index < traffic.sections.size()) {
        const auto& section = traffic.sections[index];
        entering = !section.rights.contains(id);
        const auto it = section.positions.find(id);
        if (it != section.positions.end()) front = it->second.maximum;
        for (const auto& demand : section.demands) {
            if (demand.entry.robot_id == id) since = demand.since;
        }
    }
    return {entering, index, -front, since, -static_cast<int>(robot.priority()), id};
}

} // namespace

FlowReview review(const PlanningRequest& request, const PlanningResult& result, const FlowLimits& ceilings,
                  const Manoeuvres& manoeuvres, BaseChecks* checks) {
    Traffic traffic(request, result);
    Trial trial(traffic);
    std::vector<std::pair<Order, const Participant*>> chain;
    for (const auto& [id, robot] : traffic.robots) chain.emplace_back(order(traffic, robot), &robot);
    std::ranges::sort(chain, {}, [](const auto& item) -> const auto& { return item.first; });
    for (const auto& [key, robot] : chain) {
        const auto& id = robot->execution.id.robot_id;
        auto& limit = traffic.review.limits[id];
        // Существующие права и взаимное положение проверяем даже при неизменной заявке.
        if (const auto stop = check_current(traffic, trial, *robot)) {
            limit = {robot->execution.base_end, {}, stop->reason, stop->owner};
            if (checks) checks->checked(id);
            continue;
        }
        const bool eligible = checks && !manoeuvres.contains(id);
        BaseCheck check{traffic, *robot, result, trial, {}};
        if (const auto ceiling = ceilings.find(id); ceiling != ceilings.end()) check.ceiling = ceiling->second;
        const auto* previous = eligible ? checks->previous(check) : nullptr;
        if (previous) {
            limit = previous->limit;
        } else {
            if (checks) checks->checked(id);
            limit = examine(traffic, trial, *robot, ceilings, manoeuvres);
        }
        if (eligible) checks->remember(check, limit);
    }
    return std::move(traffic.review);
}

} // namespace traffic_planning_core::flow
