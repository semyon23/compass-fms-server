#include "planning/DecisionValidation.hpp"

#include "traffic_planning_core/TrafficPlanner.hpp"
#include "reservations/Resources.hpp"

#include <algorithm>
#include <map>
#include <set>
#include <utility>
#include <variant>
#include <vector>

namespace traffic_planning_core {
namespace {

using Ids = std::set<std::string>;

struct Participant {
    const RobotState* robot{};
    const ExecutionState* execution{};
    const MovementRequest* movement{};
};

using Participants = std::map<std::string, Participant, std::less<>>;

std::expected<Participants, PlanningError> participants(const PlanningSnapshot& snapshot) {
    Participants ids;
    for (const auto& robot : snapshot.robots) ids[robot.robot_id].robot = &robot;
    for (const auto& path : snapshot.executions) {
        auto& item = ids[path.id.robot_id];
        if (!item.robot || item.execution) return std::unexpected(PlanningError::InvalidExecution);
        item.execution = &path;
    }
    for (const auto& job : snapshot.movements) {
        auto& item = ids[job.robot_id];
        if (!item.robot || item.movement || !job.timing) return std::unexpected(PlanningError::InvalidGroupRequest);
        item.movement = &job;
    }
    return ids;
}

// Новое сообщение с теми же фактами может подтвердить свежесть, но не задним числом.
template<class Observation>
bool same_reading(std::optional<Observation>& before, const std::optional<Observation>& after) {
    if (!before || !after) return !before && !after;
    if (after->observed_at < before->observed_at || after->sequence < before->sequence) return false;
    if (after->sequence == before->sequence) return *before == *after;
    before->observed_at = after->observed_at;
    before->sequence = after->sequence;
    return *before == *after;
}

bool same_goal(const MovementRequest* before, const MovementRequest* after) {
    if (!before || !after) return before == after;
    auto job = *before;
    if (after->timing->latest_arrival < job.timing->latest_arrival) return false;
    job.timing->latest_arrival = after->timing->latest_arrival;
    return job == *after;
}

bool same_facts(const Participant& before, const Participant& after) {
    auto robot = *before.robot;
    if (!same_reading(robot.stationary, after.robot->stationary) || robot != *after.robot ||
        !same_goal(before.movement, after.movement)) return false;
    if (!before.execution || !after.execution) return before.execution == after.execution;
    auto path = *before.execution;
    const auto& latest = after.execution->observation;
    if (path.observation && latest && latest->extension_requested && latest->sequence != path.observation->sequence)
        return false;
    return same_reading(path.observation, latest) && path == *after.execution;
}

bool expired(const Participant& actor, Milliseconds now) {
    const auto& parked = actor.robot->stationary;
    if (parked) return now - parked->observed_at > parked->max_age;
    const auto* path = actor.execution;
    return !path || !path->observation || now - path->observation->observed_at > path->max_observation_age;
}

bool shares_space(const ReservationSpace& a, const ReservationSpace& b) {
    if (reservations::intersects(a, b)) return true;
    // Попутные участники могут занимать разные места, но влиять на вместимость и направление.
    for (const auto& x : a.resources) {
        if (!std::holds_alternative<SectionUse>(x)) continue;
        for (const auto& y : b.resources) {
            if (reservations::relation(x, y) == reservations::Relation::Following) return true;
        }
    }
    return false;
}

bool touches(const ReservationSpace& area, const RobotReservations& robot) {
    if (robot.occupancy && shares_space(area, robot.occupancy->space)) return true;
    const auto overlap = [&](const auto& claim) { return shares_space(area, claim.space); };
    return std::ranges::any_of(robot.committed, overlap) || std::ranges::any_of(robot.planned, overlap);
}

bool blocks(const ReservationSpace& area, const RequiredExit& exit) {
    return area.area.overlaps(exit.area, std::max(area.minimum_gap_m, exit.minimum_gap_m));
}

struct Changes {
    Ids changed;
    Ids expired;
    bool incomplete{};
};

bool same_protection(const RobotReservations& prior, const RobotReservations& current) {
    return prior.occupancy && current.occupancy && prior.occupancy->space == current.occupancy->space &&
           prior.occupancy->confirmed == current.occupancy->confirmed && prior.unbounded == current.unbounded &&
           prior.route == current.route && prior.committed == current.committed &&
           std::ranges::equal(prior.planned, current.planned, {}, &PlannedReservation::space,
                              &PlannedReservation::space);
}

// Во время восстановления Control исключает робота из входных данных. Его прежний
// резерв остаётся препятствием, пока мы проверяем независимые команды.
bool protected_outage(const std::string& id, const PlanningResult& previous, const PlanningResult& live) {
    const auto loss = previous.connection_losses.find(id);
    const auto current = live.connection_losses.find(id);
    if (loss == previous.connection_losses.end() || current == live.connection_losses.end() ||
        loss->second != current->second || previous.unreconciled.contains(id) || live.unreconciled.contains(id))
        return false;

    const auto prior = previous.reservations.robots.find(id);
    const auto& held = live.reservations.robots.at(id);
    return prior != previous.reservations.robots.end() && held.occupancy && !held.occupancy->confirmed &&
           (!held.route || !held.committed.empty()) && prior->second == held;
}

Changes changes_since(const Participants& original, const Participants& current,
                      const PlanningResult& previous, const PlanningResult& live) {
    Changes changes;
    for (const auto& [id, prior] : original) {
        if (!current.contains(id)) changes.incomplete = true;
        if (expired(prior, live.now)) changes.expired.insert(id);
    }
    for (const auto& [id, record] : live.reservations.robots) {
        if (record.unbounded || (!current.contains(id) && !protected_outage(id, previous, live)))
            changes.incomplete = true;
        const auto old = previous.reservations.robots.find(id);
        if (!record.occupancy || !record.occupancy->confirmed || old == previous.reservations.robots.end() ||
            !same_protection(old->second, record)) changes.changed.insert(id);
    }
    for (const auto& [id, record] : previous.reservations.robots) {
        if (record.unbounded || !live.reservations.robots.contains(id)) changes.incomplete = true;
    }
    for (const auto& exit : live.waiting.returns) {
        if (std::ranges::find(previous.waiting.returns, exit) == previous.waiting.returns.end())
            changes.changed.insert(exit.robot_id);
    }
    for (const auto& [id, actor] : current) {
        if (!live.reservations.robots.contains(id)) changes.incomplete = true;
        const auto old = original.find(id);
        if (old == original.end() || !same_facts(old->second, actor)) changes.changed.insert(id);
    }
    return changes;
}

bool newly_affected(const std::string& id, const ReservationSpace& area, const Changes& changes,
                    const PlanningResult& live) {
    for (const auto& other : changes.changed) {
        if (other == id) continue;
        const auto record = live.reservations.robots.find(other);
        if (record == live.reservations.robots.end() || touches(area, record->second)) return true;
    }
    return std::ranges::any_of(live.waiting.returns, [&](const auto& exit) {
        return exit.robot_id != id && changes.changed.contains(exit.robot_id) && blocks(area, exit);
    });
}

bool fits_window(const CoordinatedRoute& route, const Participant& actor, Milliseconds then, Milliseconds now) {
    if (!actor.movement || !route.route.schedule || route.route.schedule->visits.empty()) return false;
    const auto& timing = *actor.movement->timing;
    if (timing.waiting_allowance && route.route.schedule->waiting > *timing.waiting_allowance) return false;
    const auto deadline = timing.latest_arrival;
    const auto arrival = route.route.schedule->visits.back().arrival;
    return deadline >= now && arrival >= then && arrival - then <= deadline - now;
}

std::optional<DecisionIssue> participant_issue(const std::string& id, const Ids& required,
                                               const Changes& changes, const PlanningResult& live) {
    if (changes.incomplete) return DecisionIssue::Incomplete;
    if (changes.changed.contains(id)) return DecisionIssue::ChangedParticipant;
    for (const auto& actor : required) {
        if (!live.reservations.robots.contains(actor)) return DecisionIssue::Incomplete;
        if (changes.expired.contains(actor)) return DecisionIssue::Expired;
        if (changes.changed.contains(actor)) return DecisionIssue::ChangedDependency;
    }
    const auto& own = live.reservations.robots.at(id);
    const auto affected = [&](const auto& claim) { return newly_affected(id, claim.space, changes, live); };
    if ((own.occupancy && affected(*own.occupancy)) || std::ranges::any_of(own.committed, affected))
        return DecisionIssue::NewConflict;
    return {};
}

void check_dependencies(const DecisionBatch& batch, const Participants& current, const Changes& changes,
                        const PlanningResult& live, DecisionValidation& review) {
    auto& deferred = review.deferred;
    for (const auto& [id, required] : batch.dependencies()) {
        if (auto issue = participant_issue(id, required, changes, live)) deferred.emplace(id, *issue);
    }
    if (changes.incomplete) return;
    for (const auto& group : batch.result().proposals) {
        for (const auto& [id, route] : group.routes) {
            const auto affected = [&](const auto& entry) { return newly_affected(id, entry.space, changes, live); };
            const bool expired = !fits_window(route, current.at(id), batch.result().now, live.now);
            if (!expired && !std::ranges::any_of(route.route.schedule->reservations, affected)) continue;
            for (const auto& member : group.members) {
                if (batch.dependencies().contains(member))
                    deferred.emplace(member, expired ? DecisionIssue::Expired : DecisionIssue::NewConflict);
            }
        }
    }
    for (const auto& plan : batch.result().plans) {
        if (plan.required.empty() || deferred.contains(plan.robot_id)) continue;
        if (plan.review_at && *plan.review_at > batch.result().now && live.now >= *plan.review_at)
            deferred.emplace(plan.robot_id, DecisionIssue::Expired);
        for (const auto& space : plan.required) {
            if (newly_affected(plan.robot_id, space, changes, live))
                deferred.emplace(plan.robot_id, DecisionIssue::NewConflict);
        }
    }
    // Один отклонённый манёвр может быть условием проезда остальных участников связанной группы.
    for (const auto& [id, required] : batch.dependencies()) {
        if (std::ranges::any_of(required, [&](const auto& actor) { return deferred.contains(actor); }))
            deferred.emplace(id, DecisionIssue::ChangedDependency);
    }
}

} // namespace

DecisionBatch::DecisionBatch(const PlanningRequest& request, PlanningResult result)
    : original_(request.snapshot), result_(std::move(result)),
      dependencies_(validation::dependencies_for(result_, request.admission.has_value())),
      search_(request.group_search), admission_(request.admission), queue_(request.state.queue),
      flow_(request.state.flow), returns_(request.state.returns) {}

std::expected<std::shared_ptr<const DecisionBatch>, PlanningError>
TrafficPlanner::plan_decisions(const PlanningRequest& request) const {
    auto result = plan(request);
    if (!result) return std::unexpected(result.error());
    return std::shared_ptr<const DecisionBatch>{new DecisionBatch(request, std::move(*result))};
}

namespace {

bool usable_group(const GroupProposal& group, const DecisionValidation& review) {
    return std::ranges::none_of(group.members, [&](const auto& id) { return review.deferred.contains(id); });
}

bool same_grant(const RobotPlan& original, const RobotPlan& fresh) {
    // Расчёт времени приёма следующего State может измениться. Состав команды менять нельзя.
    return fresh.robot_id == original.robot_id && fresh.execution == original.execution &&
           fresh.request_id == original.request_id && fresh.decision == original.decision &&
           fresh.origin == original.origin && fresh.edges == original.edges &&
           fresh.previous_end == original.previous_end && fresh.base_end == original.base_end &&
           fresh.required == original.required && fresh.return_exit == original.return_exit &&
           fresh.stations == original.stations && fresh.speed_limits_mps == original.speed_limits_mps &&
           fresh.horizon_speed_limits_mps == original.horizon_speed_limits_mps;
}

std::expected<void, PlanningError> recheck_grants(const PlanningRequest& input, const DecisionBatch& batch,
                                                  PlanningResult& live, DecisionValidation& review) {
    if (review.deferred.size() == batch.dependencies().size()) return {};
    const auto& original = batch.result();
    const auto retained = [&](const auto& id) {
        return batch.dependencies().contains(id) && !review.deferred.contains(id);
    };
    for (const auto& group : original.proposals) {
        if (std::ranges::any_of(group.members, retained)) live.proposals.push_back(group);
    }
    for (const auto& cycle : original.waiting.cycles) {
        if (std::ranges::any_of(cycle.members, retained)) live.waiting.cycles.push_back(cycle);
    }
    auto snapshot = input.snapshot;
    // Новые заявки не получат старых маршрутов. Все исполнения и обязательства остаются в проверке.
    std::erase_if(snapshot.movements, [&](const auto& move) {
        return std::ranges::none_of(live.proposals, [&](const auto& group) {
            return std::ranges::binary_search(group.members, move.robot_id);
        });
    });
    const PlanningRequest trial{input.environment, snapshot, input.state, input.max_route_expansions,
                                input.group_search, input.admission};
    const auto verified = validation::admit(trial, live);
    if (!verified) return std::unexpected(verified.error());

    for (const auto& plan : original.plans) {
        if (plan.required.empty() || review.deferred.contains(plan.robot_id)) continue;
        const auto fresh = std::ranges::find(*verified, plan.robot_id, &RobotPlan::robot_id);
        if (fresh == verified->end() || !same_grant(plan, *fresh))
            review.deferred.emplace(plan.robot_id, DecisionIssue::AdmissionChanged);
        else review.grants.push_back(*fresh);
    }
    std::erase_if(review.grants, [&](const auto& plan) {
        const auto& dependencies = batch.dependencies().at(plan.robot_id);
        if (std::ranges::none_of(dependencies, [&](const auto& id) { return review.deferred.contains(id); }))
            return false;
        review.deferred.emplace(plan.robot_id, DecisionIssue::ChangedDependency);
        return true;
    });
    return {};
}

} // namespace

std::expected<DecisionValidation, PlanningError>
TrafficPlanner::validate_decision(const DecisionBatch& batch, const PlanningRequest& current) const {
    const auto& source = batch.original_;
    const auto& snapshot = current.snapshot;
    if (current.environment.id != source.id.environment || snapshot.id.environment != source.id.environment)
        return std::unexpected(PlanningError::EnvironmentMismatch);
    if (snapshot.id.sequence < source.id.sequence || snapshot.now < source.now ||
        current.state.last_applied != batch.result_.based_on)
        return std::unexpected(PlanningError::StaleSnapshot);
    if (current.admission != batch.admission_ || current.group_search != batch.search_ ||
        snapshot.minimum_robot_gap_m != source.minimum_robot_gap_m || snapshot.conflict_zones != source.conflict_zones ||
        snapshot.required_exits != source.required_exits || snapshot.retired != source.retired ||
        snapshot.recovery != source.recovery || snapshot.reconnections != source.reconnections ||
        current.state.queue != batch.queue_ || current.state.flow != batch.flow_ || current.state.returns != batch.returns_)
        return std::unexpected(PlanningError::StaleSnapshot);

    const auto local = with_observed_loads(current);
    const PlanningRequest request{local ? *local : current.environment, snapshot, current.state,
                                  current.max_route_expansions, current.group_search, current.admission};
    auto live = validation::observe(request);
    if (!live) return std::unexpected(live.error());
    const auto original = participants(source);
    const auto latest = participants(snapshot);
    if (!original) return std::unexpected(original.error());
    if (!latest) return std::unexpected(latest.error());

    DecisionValidation review{source.id, snapshot.id};
    const auto changes = changes_since(*original, *latest, batch.result_, *live);
    check_dependencies(batch, *latest, changes, *live, review);
    if (current.admission) {
        auto check = recheck_grants(request, batch, *live, review);
        if (!check) return std::unexpected(check.error());
        if (!review.grants.empty() && source.id != snapshot.id) {
            // Старые расписания нужны были только для проверки. Переносить их в очередь нельзя.
            live->proposals.clear();
            live->waiting.cycles.clear();
            live->plans = review.grants;
            review.checked_result = std::make_shared<const PlanningResult>(std::move(*live));
        }
    } else {
        for (const auto& group : batch.result_.proposals) {
            if (!group.failure && !group.routes.empty() && usable_group(group, review))
                review.schedules.push_back(group);
        }
    }
    return review;
}

} // namespace traffic_planning_core
