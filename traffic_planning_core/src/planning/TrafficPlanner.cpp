#include "traffic_planning_core/TrafficPlanner.hpp"
#include "planning/DecisionValidation.hpp"
#include "admission/Selection.hpp"
#include "conflicts/ConflictDetector.hpp"
#include "coordination/GroupSearch.hpp"
#include "coordination/deadlocks/Resolution.hpp"
#include "coordination/deadlocks/Returns.hpp"
#include "coordination/flow/Review.hpp"
#include "coordination/flow/BaseChecks.hpp"
#include "state/CommandFeedback.hpp"
#include "state/PlanningCycle.hpp"
#include "state/Reconnection.hpp"
#include "network/NetworkBuilder.hpp"
#include "routing/ApproachSearch.hpp"
#include "routing/StaticRouting.hpp"
#include "routing/Junctions.hpp"
#include "routing/Sipp.hpp"
#include "reservations/Protection.hpp"
#include "reservations/Resources.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <string_view>
#include <utility>

namespace traffic_planning_core {
namespace {

std::expected<void, PlanningError> check_snapshot(const SnapshotId& id, const PlanningState& state) {
    if (id.environment.map_id.empty()) return std::unexpected(PlanningError::MissingMapId);
    if (!state.last_applied) return {};
    if (id.environment != state.last_applied->environment) {
        return std::unexpected(PlanningError::EnvironmentMismatch);
    }
    if (id.sequence < state.last_applied->sequence) return std::unexpected(PlanningError::StaleSnapshot);
    return {};
}

std::expected<void, PlanningError> check_request(const PlanningRequest& request) {
    const auto gap = request.snapshot.minimum_robot_gap_m;
    if (!std::isfinite(gap) || gap < 0) return std::unexpected(PlanningError::InvalidMotionLimits);
    if (request.admission && request.admission->horizon) {
        const auto& horizon = *request.admission->horizon;
        if (!std::isfinite(horizon.base_length_m) || horizon.base_length_m <= 0 ||
            !std::isfinite(horizon.base_extension_threshold_m) || horizon.base_extension_threshold_m < 0 ||
            horizon.base_extension_threshold_m > horizon.base_length_m ||
            (horizon.next_state && horizon.next_state->count() <= 0)) {
            return std::unexpected(PlanningError::InvalidMotionLimits);
        }
    }
    if (request.snapshot.id.environment != request.environment.id) {
        return std::unexpected(PlanningError::EnvironmentMismatch);
    }
    if (const auto valid = check_snapshot(request.snapshot.id, request.state); !valid) return valid;
    if (request.state.last_time && request.snapshot.now < *request.state.last_time) {
        return std::unexpected(PlanningError::StaleSnapshot);
    }
    return {};
}

struct RobotInput {
    const RobotState& robot;
    const GeometryProfile* profile;
};

std::expected<RobotInput, PlanningError> resolve_profile(const PlanningRequest& request, const RobotState& robot) {
    const auto& profiles = request.environment.profiles();
    const GeometryProfile* profile = nullptr;
    if (robot.geometry) {
        const auto it = profiles.find(robot.geometry->profile_id);
        if (it == profiles.end()) return std::unexpected(PlanningError::UnknownProfile);
        profile = &it->second;
    } else if (!profiles.empty()) {
        return std::unexpected(PlanningError::UnknownProfile);
    }
    return RobotInput{robot, profile};
}

std::expected<RobotInput, PlanningError> resolve_robot(const PlanningRequest& request, const std::string& robot_id) {
    const RobotState* robot = nullptr;
    for (const auto& state : request.snapshot.robots) {
        if (state.robot_id != robot_id || state.robot_id.empty()) continue;
        if (robot) return std::unexpected(PlanningError::DuplicateRobot);
        robot = &state;
    }
    if (!robot) return std::unexpected(PlanningError::UnknownRobot);
    return resolve_profile(request, *robot);
}

std::expected<reservations::Estimate, PlanningError> estimate(const PlanningRequest& request,
                                                             const ExecutionState& execution) {
    if (execution.id.environment != request.environment.id) return std::unexpected(PlanningError::EnvironmentMismatch);
    const auto robot = resolve_robot(request, execution.id.robot_id);
    if (!robot) return std::unexpected(robot.error());
    const motion::AssessmentInput input{request.environment.network(), execution, robot->robot, request.snapshot.now,
                                        robot->profile};
    if (auto valid = motion::validate_execution(input); !valid) return std::unexpected(valid.error());
    auto progress = motion::locate(input, request.state);
    if (progress) {
        const auto issue = state::check_reconnection(request, progress->sample);
        if (issue != MotionIssue::None) progress = std::unexpected(issue);
    }
    if (!progress) {
        MotionAssessment unknown;
        unknown.execution = execution.id;
        unknown.issue = progress.error();
        unknown.review_at = request.snapshot.now;
        return reservations::Estimate{std::move(unknown)};
    }
    auto path = routing::remaining_path(input, *progress, robot->profile);
    if (!path) return std::unexpected(path.error());
    auto report = motion::forecast(input, *progress, *path);
    if (!report) return std::unexpected(report.error());
    return reservations::Estimate{std::move(*report), std::move(*path)};
}

std::expected<void, PlanningError> assess_execution(const PlanningRequest& request, const ExecutionState& execution,
                                                   reservations::Estimate& estimate, PlanningResult& result) {
    if (!estimate.report.accepted) return {};
    const auto& id = execution.id.robot_id;
    auto& records = result.reservations.robots.at(id);
    motion::StopConstraints constraints;
    if (request.admission) constraints.horizon = request.admission->horizon;
    constraints.requested = motion::extension_requested(request.state, *estimate.report.accepted, execution.base_end);
    constraints.exits = {id, request.snapshot.required_exits, request.snapshot.minimum_robot_gap_m};
    constraints.pending_extension = records.route && records.route->pending.has_value();
    if (auto conflict = reservations::first_blocker(result.reservations, id)) {
        constraints.first_conflict = conflict->conflict.requested_visit;
        estimate.report.blocked_space = conflict->planned_index;
        result.blockers.emplace(id, conflict->conflict);
    }
    const auto robot = resolve_robot(request, id);
    if (!robot) return std::unexpected(robot.error());
    const motion::AssessmentInput input{request.environment.network(), execution, robot->robot, request.snapshot.now,
                                        robot->profile};
    auto checked = motion::assess_stops(input, constraints, estimate.path, estimate.report);
    if (!checked) return std::unexpected(checked.error());
    reservations::update_intervals(records, estimate.report, request.snapshot.now);
    return {};
}

} // namespace

std::expected<PlanningEnvironment, PlanningError>
TrafficPlanner::prepare_environment(EnvironmentId id) const {
    if (id.map_id.empty()) return std::unexpected(PlanningError::MissingMapId);
    return PlanningEnvironment{std::move(id)};
}

std::expected<PlanningEnvironment, NetworkIssues>
TrafficPlanner::prepare_environment(EnvironmentId id, NetworkDefinition definition,
                                    std::vector<GeometryProfile> profiles) const {
    if (id.map_id.empty()) return std::unexpected(NetworkIssues{{NetworkError::MissingMapId, {}}});
    auto graph = network::build(std::move(definition));
    if (!graph) return std::unexpected(std::move(graph.error()));
    GeometryProfiles registry;
    NetworkIssues issues;
    for (auto& profile : profiles) {
        const auto key = profile.id;
        if (!valid_profile(profile)) issues.push_back({NetworkError::InvalidProfile, key});
        else if (!registry.emplace(key, std::move(profile)).second) {
            issues.push_back({NetworkError::DuplicateId, key});
        }
    }
    if (!issues.empty()) return std::unexpected(std::move(issues));
    routing::prepare_junctions(*graph, registry);
    return PlanningEnvironment{std::move(id), std::move(*graph), std::move(registry)};
}

namespace {

struct FleetAssessment {
    PlanningResult result;
    std::vector<reservations::Estimate> estimates;
    std::optional<PlanningSnapshot> annotated{};

    PlanningRequest input(const PlanningRequest& original) const {
        return {original.environment, annotated ? *annotated : original.snapshot, original.state,
                original.max_route_expansions, original.group_search, original.admission};
    }

    void protect_returns(const PlanningRequest& request) {
        auto& returns = result.waiting.returns;
        returns = deadlocks::known_returns(request, estimates, result.reservations);
        if (returns.empty()) return;

        annotated = request.snapshot;
        auto& exits = annotated->required_exits;
        // Чужой выезд может сдвинуть первую допустимую остановку только дальше по пути.
        // Уточняем защиту до совпадения границ на конечных маршрутах всех участников.
        for (;;) {
            exits.resize(request.snapshot.required_exits.size());
            exits.insert(exits.end(), returns.begin(), returns.end());
            if (returns.size() == 1) return;
            auto next = deadlocks::known_returns(input(request), estimates, result.reservations);
            if (next == returns) return;
            returns = std::move(next);
        }
    }

    void publish_motion() {
        for (auto& estimate : estimates) result.motion.push_back(std::move(estimate.report));
    }
};

std::expected<FleetAssessment, PlanningError> assess_fleet(const PlanningRequest& request,
                                                              const std::function<bool()>& expired = {}) {
    FleetAssessment fleet{{request.snapshot.id, {}}, {}};
    auto& result = fleet.result;
    auto& estimates = fleet.estimates;
    result.based_on = request.state.last_applied;
    result.now = request.snapshot.now;
    std::set<std::string> seen;
    for (const auto& execution : request.snapshot.executions) {
        if (expired && expired()) return std::unexpected(PlanningError::SearchLimitReached);
        if (!seen.insert(execution.id.robot_id).second) return std::unexpected(PlanningError::InvalidExecution);
        auto value = estimate(request, execution);
        if (!value) return std::unexpected(value.error());
        estimates.push_back(std::move(*value));
    }
    // Сначала собираем все действующие права. Порядок роботов в снимке не даёт приоритета.
    if (expired && expired()) return std::unexpected(PlanningError::SearchLimitReached);
    auto table = reservations::collect(request, estimates);
    if (!table) return std::unexpected(table.error());
    result.reservations = std::move(*table);
    if (auto valid = state::reconcile(request, result); !valid) return std::unexpected(valid.error());
    fleet.protect_returns(request);
    const auto input = fleet.input(request);
    for (std::size_t i = 0; i < estimates.size(); ++i) {
        if (expired && expired()) return std::unexpected(PlanningError::SearchLimitReached);
        auto checked = assess_execution(input, input.snapshot.executions[i], estimates[i], result);
        if (!checked) return std::unexpected(checked.error());
    }
    return fleet;
}

// Проверяем заменяемые продолжения тем же путём, что и основной снимок, без повторного запуска PBS.
std::optional<deadlocks::CheckedStop> check_moves(const PlanningRequest& request, const PlanningResult& original,
                                                 std::span<const ExecutionState> moves) {
    auto snapshot = request.snapshot;
    for (const auto& move : moves) {
        const auto& id = move.id.robot_id;
        const auto found = std::ranges::find_if(snapshot.executions, [&](const auto& path) { return path.id == move.id; });
        if (found == snapshot.executions.end()) return {};
        *found = move;
        std::erase_if(snapshot.movements, [&](const auto& goal) { return goal.robot_id == id; });
    }
    const PlanningRequest trial{request.environment, snapshot, request.state, request.max_route_expansions,
                                request.group_search, request.admission};
    auto fleet = assess_fleet(trial);
    if (!fleet) return {};
    fleet->publish_motion();
    fleet->result.proposals = original.proposals;
    for (auto& group : fleet->result.proposals) {
        for (const auto& move : moves) group.routes.erase(move.id.robot_id);
    }
    flow::Manoeuvres manoeuvres;
    for (const auto& move : moves) manoeuvres.emplace(move.id.robot_id, move.edges.size());
    const auto flow = flow::review(fleet->input(trial), fleet->result, {}, manoeuvres);
    for (const auto& move : moves) {
        const auto& id = move.id.robot_id;
        if (flow.limits.at(id).through != move.edges.size()) return {};
    }
    // Проба не может отобрать совместимое продление у независимого участника.
    for (const auto& [id, limit] : original.flow.limits) {
        if (!limit.through || *limit.through <= limit.base_end) continue;
        if (std::ranges::any_of(moves, [&](const auto& move) { return move.id.robot_id == id; })) continue;
        if (flow.limits.at(id).through < limit.through) return {};
    }
    const auto& move = moves.back();
    const auto& records = fleet->result.reservations.robots.at(move.id.robot_id);
    const auto& graph = request.environment.network();
    auto at_stop = *move.observation;
    at_stop.visit = move.edges.size();
    at_stop.edge_id.reset();
    const reservations::Resources resources(graph, snapshot);
    auto area = resources.current(move, at_stop, records.planned.back().space.area);
    const auto it = std::ranges::find(fleet->result.motion, move.id, &MotionAssessment::execution);
    const auto index = static_cast<std::size_t>(it - fleet->result.motion.begin());
    if (!it->arrival_at) return {};
    return deadlocks::CheckedStop{std::move(area), fleet->estimates.at(index).path.legs.back().heading_rad,
                                  *it->arrival_at};
}

std::expected<std::vector<RobotPlan>, PlanningError> select_bases(const PlanningRequest& request,
                                                                  const PlanningResult& assessment,
                                                                  flow::BaseChecks* checks = nullptr) {
    auto batch = admission::prepare(request, assessment);
    const PlanningRequest trial{request.environment, batch.snapshot, request.state, request.max_route_expansions,
                                request.group_search, request.admission};
    auto fleet = assess_fleet(trial);
    if (!fleet) return std::unexpected(fleet.error());
    fleet->publish_motion();
    fleet->result.proposals = assessment.proposals;
    const auto input = fleet->input(trial);
    // Каждый отказ убирает как минимум одну границу. Пересматриваем освободившийся допуск для остальных.
    do {
        fleet->result.flow = flow::review(input, fleet->result, batch.ceilings, batch.manoeuvres, checks);
    } while (!admission::verify({input, fleet->result, fleet->estimates, assessment.reservations}, batch));
    return admission::decisions(std::move(batch), request.snapshot.now);
}

std::expected<std::vector<RobotPlan>, PlanningError> issue_bases(const PlanningRequest& input,
    const FleetAssessment& fleet, flow::BaseChecks& checks) {
    const auto& result = fleet.result;
    // Без нового маршрута, изменения порядка или ограничителя команды исходная оценка
    // уже относится к выдаваемому пути. Совместную проверку пакета всё равно выполняем.
    if (input.admission->review_mode == BaseReviewMode::Selective && input.snapshot.movements.empty() &&
        result.waiting.cycles.empty() && !input.admission->max_new_edges) {
        auto batch = admission::prepare(input, result);
        if (admission::verify({input, result, fleet.estimates, result.reservations}, batch)) {
            return admission::decisions(std::move(batch), input.snapshot.now);
        }
    }
    return select_bases(input, result, &checks);
}

std::expected<void, PlanningError> review(const PlanningRequest& request, FleetAssessment& fleet) {
    auto& result = fleet.result;
    const auto input = fleet.input(request);
    fleet.publish_motion();
    flow::BaseChecks checks(input, result);
    result.flow = flow::review(input, result, {}, {}, request.admission ? &checks : nullptr);
    deadlocks::resolve(input, result, [&](auto moves) { return check_moves(request, result, moves); });
    if (request.admission) {
        auto plans = issue_bases(input, fleet, checks);
        if (!plans) return std::unexpected(plans.error());
        result.plans = std::move(*plans);
    }
    return {};
}

bool improves_departures(const PlanningResult& current, const PlanningResult& trial,
                         const coordination::RejectedExits& exits, const GroupProposal& group) {
    bool advanced = false;
    for (const auto& plan : current.plans) {
        const auto next = std::ranges::find(trial.plans, plan.robot_id, &RobotPlan::robot_id);
        if (next == trial.plans.end()) return false;
        if (!plan.required.empty() && next->required.empty()) return false;
        if (plan.required.empty() && !next->required.empty() && exits.contains(plan.robot_id) &&
            group.routes.contains(plan.robot_id)) advanced = true;
    }
    return advanced;
}

void reconsider_exits(const PlanningRequest& request, PlanningResult& result,
                      std::span<const coordination::Job> jobs, const coordination::CheckDepartures& check) {
    const auto exits = coordination::rejected_exits(request, result);
    if (exits.empty()) return;
    for (std::size_t i = 0; i < result.proposals.size(); ++i) {
        auto& group = result.proposals[i];
        if (!std::ranges::any_of(group.members, [&](const auto& id) { return exits.contains(id); })) continue;
        if (group.branches >= request.group_search->max_branches) {
            group.mark_branch_limit();
            continue;
        }
        // Одна попытка в остатке бюджета группы. Пробный пакет проходит тот же полный допуск.
        auto trial = assess_fleet(request);
        if (!trial) continue;
        auto alternative = coordination::forward_alternative(trial->input(request), result, trial->estimates,
                                                             jobs, exits, group, check);
        if (!alternative) continue;
        trial->result.conflicts = result.conflicts;
        trial->result.proposals = result.proposals;
        trial->result.proposals[i] = std::move(*alternative);
        if (review(request, *trial) && improves_departures(result, trial->result, exits, group)) {
            result = std::move(trial->result);
        }
    }
}

bool can_depart(const PlanningRequest& request, const ReservationTable& live, const GroupProposal& group,
                std::span<const coordination::Departure> departures) {
    if (!request.admission) return true;
    // Проверяем пробную выдачу группы на всех фактических позициях, без рекурсивного вызова plan.
    auto snapshot = request.snapshot;
    std::erase_if(snapshot.movements, [&](const auto& job) {
        return !std::ranges::binary_search(group.members, job.robot_id);
    });
    const PlanningRequest trial{request.environment, snapshot, request.state, request.max_route_expansions,
                                request.group_search, request.admission};
    PlanningResult assessment{snapshot.id, {}};
    assessment.reservations = live;
    assessment.proposals.push_back(group);
    const auto plans = select_bases(trial, assessment);
    if (!plans) return false;
    return std::ranges::all_of(departures, [&](const auto& exit) {
        const auto leader = std::ranges::find(*plans, exit.leader, &RobotPlan::robot_id);
        const auto follower = std::ranges::find(*plans, exit.follower, &RobotPlan::robot_id);
        return leader != plans->end() && leader->base_end >= exit.through && follower != plans->end() &&
               !follower->problem && follower->decision != Decision::Blocked &&
               follower->decision != Decision::InsufficientData;
    });
}

} // namespace

std::optional<PlanningEnvironment> TrafficPlanner::with_observed_loads(const PlanningRequest& request) {
    const auto extra = routing::additional_configurations(request);
    if (extra.empty()) return {};
    auto local = request.environment;
    routing::prepare_junctions(local.network_, local.profiles(), extra);
    return local;
}

namespace {

PlanningRequest for_environment(const PlanningRequest& input, const PlanningEnvironment& environment) {
    return {environment, input.snapshot, input.state, input.max_route_expansions, input.group_search, input.admission};
}

} // namespace

std::expected<PlanningResult, PlanningError>
TrafficPlanner::plan(const PlanningRequest& original) const {
    if (const auto valid = check_request(original); !valid) return std::unexpected(valid.error());
    const auto local = with_observed_loads(original);
    const auto request = for_environment(original, local ? *local : original.environment);
    if (request.admission && request.state.last_applied == request.snapshot.id) {
        return std::unexpected(PlanningError::StaleSnapshot);
    }
    if (!request.snapshot.movements.empty() && !request.group_search) {
        return std::unexpected(PlanningError::RoutingUnavailable);
    }
    auto fleet = assess_fleet(request);
    if (!fleet) return std::unexpected(fleet.error());
    const auto input = fleet->input(request);
    fleet->result.conflicts = conflicts::detect(fleet->result.reservations, input.snapshot.now,
                                               input.snapshot.required_exits);
    const auto check = [&](const GroupProposal& group, std::span<const coordination::Departure> departures) {
        return can_depart(input, fleet->result.reservations, group, departures);
    };
    std::vector<coordination::Job> jobs;
    if (!request.snapshot.movements.empty()) {
        for (const auto& movement : request.snapshot.movements) {
            const auto robot = resolve_robot(request, movement.robot_id);
            if (!robot) return std::unexpected(robot.error());
            jobs.push_back({movement, robot->robot, robot->profile});
        }
        auto proposals = coordination::coordinate(input, fleet->result.reservations, fleet->estimates, jobs, check);
        if (!proposals) return std::unexpected(proposals.error());
        fleet->result.proposals = std::move(*proposals);
    }
    if (auto status = review(request, *fleet); !status) return std::unexpected(status.error());
    if (request.admission && !jobs.empty()) reconsider_exits(request, fleet->result, jobs, check);
    fleet->result.review_at = state::review_time(request.state, fleet->result);
    return std::move(fleet->result);
}

std::expected<PlanningResult, PlanningError> validation::observe(const PlanningRequest& request) {
    if (const auto valid = check_request(request); !valid) return std::unexpected(valid.error());
    auto fleet = assess_fleet(request);
    if (!fleet) return std::unexpected(fleet.error());
    fleet->publish_motion();
    // Проверка не выбирает заново направление потока и не меняет порядок очереди.
    fleet->result.flow.memory = request.state.flow;
    return std::move(fleet->result);
}

std::expected<std::vector<RobotPlan>, PlanningError>
validation::admit(const PlanningRequest& request, const PlanningResult& observed) {
    return select_bases(request, observed);
}

struct RouteEvaluation::Data {
    std::shared_ptr<const PlanningEnvironment> environment;
    std::shared_ptr<const PlanningSnapshot> snapshot;
    std::shared_ptr<const PlanningState> state;
    ReservationTable table;
    std::vector<reservations::Estimate> estimates;
    routing::ApproachSearch search;
    std::map<std::string_view, const RobotState*, std::less<>> robots{};
};

RouteEvaluation::RouteEvaluation(std::unique_ptr<Data> data) : data_(std::move(data)) {}
RouteEvaluation::RouteEvaluation(RouteEvaluation&&) noexcept = default;
RouteEvaluation::~RouteEvaluation() = default;

std::expected<RouteEvaluation, PlanningError>
TrafficPlanner::prepare_routes(std::shared_ptr<const PlanningEnvironment> environment,
                               std::shared_ptr<const PlanningSnapshot> snapshot,
                               std::shared_ptr<const PlanningState> state,
                               RoutingWindow window, const std::function<bool()>& expired) const {
    if (!environment || !snapshot || !state) return std::unexpected(PlanningError::InsufficientData);
    const PlanningRequest original{*environment, *snapshot, *state};
    if (auto valid = check_request(original); !valid) return std::unexpected(valid.error());
    if (!window.valid_at(snapshot->now))
        return std::unexpected(PlanningError::InvalidTimeWindow);
    if (!window.idle_surroundings) return std::unexpected(PlanningError::InsufficientData);
    if (expired && expired()) return std::unexpected(PlanningError::SearchLimitReached);

    auto local = with_observed_loads(original);
    if (local) environment = std::make_shared<const PlanningEnvironment>(std::move(*local));
    auto fleet = assess_fleet({*environment, *snapshot, *state}, expired);
    if (!fleet) return std::unexpected(fleet.error());
    if (fleet->annotated) snapshot = std::make_shared<const PlanningSnapshot>(std::move(*fleet->annotated));
    auto data = std::make_unique<RouteEvaluation::Data>(std::move(environment), std::move(snapshot),
        std::move(state), std::move(fleet->result.reservations), std::move(fleet->estimates),
        routing::ApproachSearch{std::move(window)});
    // collect уже проверил уникальность ID. Снимок принадлежит сессии и остаётся неизменным.
    for (const auto& robot : data->snapshot->robots) data->robots.emplace(robot.robot_id, &robot);
    return RouteEvaluation{std::move(data)};
}

RouteBatch RouteEvaluation::evaluate_routes(ProbeMode mode, std::span<const RouteProbe> probes,
                                            const std::function<bool()>& expired) {
    auto& data = *data_;
    const PlanningRequest request{*data.environment, *data.snapshot, *data.state};
    RouteBatch batch{request.snapshot.id};
    batch.results.reserve(probes.size());
    for (const auto& probe : probes) {
        if (expired && expired()) {
            batch.interrupted = true;
            break;
        }
        const auto found = data.robots.find(probe.robot_id);
        if (found == data.robots.end()) {
            batch.results.push_back({probe, std::unexpected(PlanningError::UnknownRobot)});
            continue;
        }
        const auto robot = resolve_profile(request, *found->second);
        if (!robot) {
            batch.results.push_back({probe, std::unexpected(robot.error())});
            continue;
        }
        auto result = data.search.evaluate({request, data.table, data.estimates, robot->robot,
                                            robot->profile, expired}, mode, probe, batch);
        if (!result && result.error() == PlanningError::SearchLimitReached) {
            batch.interrupted = true;
            break;
        }
        batch.results.push_back({probe, std::move(result)});
    }
    return batch;
}

std::expected<RouteEstimate, PlanningError>
TrafficPlanner::evaluate_route(const PlanningRequest& original, const MovementRequest& candidate) const {
    if (const auto valid = check_request(original); !valid) return std::unexpected(valid.error());
    const auto local = with_observed_loads(original);
    const auto request = for_environment(original, local ? *local : original.environment);
    const auto& graph = request.environment.network();
    if (graph.nodes.empty()) return std::unexpected(PlanningError::RoutingUnavailable);
    const auto input = resolve_robot(request, candidate.robot_id);
    if (!input) return std::unexpected(input.error());
    if (candidate.timing) {
        const auto fleet = assess_fleet(request);
        if (!fleet) return std::unexpected(fleet.error());
        const auto annotated = fleet->input(request);
        auto route = routing::evaluate_timed(annotated, candidate, input->robot, input->profile,
                                             fleet->result.reservations, fleet->estimates);
        if (!route) return route;
        const conflicts::Alternative trial{candidate.robot_id, route->schedule->reservations};
        route->schedule->conflicts = conflicts::detect(fleet->result.reservations, request.snapshot.now,
                                                      annotated.snapshot.required_exits, {&trial, 1});
        return route;
    }
    const auto& paths = request.snapshot.executions;
    const auto path = std::ranges::find_if(paths, [&](const auto& item) {
        return item.id.robot_id == candidate.robot_id;
    });
    const auto tolerance = path == paths.end() ? 0. : path->stop_margin_m();
    return routing::evaluate(graph, input->robot, candidate.goal_id, request.max_route_expansions,
                             input->profile, tolerance, candidate.arrival_node_id);
}

std::expected<PlanningState, PlanningError>
TrafficPlanner::apply_feedback(const PlanningState& state, const PlanningResult& result,
                               const ExecutionFeedback& feedback) const {
    if (feedback.source != result.source) return std::unexpected(PlanningError::FeedbackMismatch);
    if (const auto valid = check_snapshot(result.source, state); !valid) return std::unexpected(valid.error());
    return state::apply(state, result, feedback);
}

std::expected<PlanningState, PlanningError>
TrafficPlanner::apply_feedback(const PlanningState& state, const CommandFeedback& feedback) const {
    return state::resolve_command(state, feedback);
}

} // namespace traffic_planning_core
