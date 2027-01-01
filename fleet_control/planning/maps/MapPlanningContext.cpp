#include "planning/MapPlanningContext.hpp"

#include "EnvironmentChange.hpp"

#include <limits>
#include <optional>
#include <utility>

namespace fleet_control::planning {
namespace {

namespace traffic = traffic_planning_core;
using snapshots::Milliseconds;

// Общий review_at включает контрольные 200 мс ядра. Сроки самих роботов
// могут быть позже. Срок на момент снимка уже рассмотрен этим проходом.
std::optional<Milliseconds> next_motion_review(const traffic::PlanningResult& result) {
    std::optional<Milliseconds> next;
    const auto consider = [&](const auto& report) {
        if (report.review_at > result.now && (!next || report.review_at < next)) next = report.review_at;
    };
    for (const auto& motion : result.motion) consider(motion);
    for (const auto& plan : result.plans) consider(plan);
    return next;
}

bool prepared(const traffic::PlanningEnvironment& environment) {
    return !environment.id.map_id.empty() && environment.id.map_version > 0 && !environment.network().nodes.empty();
}

bool newer(const traffic::EnvironmentId& next, const traffic::EnvironmentId& current) {
    if (next.map_version != current.map_version) return next.map_version > current.map_version;
    return next.revision > current.revision;
}

} // namespace

bool MapCalculation::lost_freshness(Milliseconds now) const {
    const auto& snapshot = inputs.traffic;
    const auto invalid = [&](Milliseconds observed, Milliseconds timeout) {
        // Для смены среды нужны свежие данные обо всех. Обычная оценка учитывает и известную потерю свежести.
        return now - observed > timeout && (previous_version || snapshot.now - observed <= timeout);
    };
    for (const auto& robot : snapshot.robots) {
        const auto& stop = robot.stationary;
        if (stop && invalid(stop->observed_at, stop->max_age)) return true;
    }
    for (const auto& move : snapshot.executions) {
        if (!move.observation || invalid(move.observation->observed_at, move.max_observation_age)) return true;
    }
    return false;
}

MapResult<> PlanningRegistry::add(traffic::PlanningEnvironment environment) {
    if (!prepared(environment)) return std::unexpected(PlanningFailure{MapFailure::InvalidEnvironment});
    const auto id = environment.id.map_id;
    if (maps_.contains(id)) return std::unexpected(PlanningFailure{MapFailure::DuplicateMap});
    maps_.emplace(id, std::unique_ptr<MapPlanningContext>{new MapPlanningContext(std::move(environment), horizon_)});
    return {};
}

MapPlanningContext* PlanningRegistry::find(std::string_view id) {
    const auto it = maps_.find(id);
    return it == maps_.end() ? nullptr : it->second.get();
}

bool PlanningRegistry::remove_empty(std::string_view id) {
    auto* map = find(id);
    if (!map) return true;
    if (map->running() || !map->robots_.empty() || !map->queue_.missions.empty() ||
        !map->recoveries_.empty() || !map->state_->reservations.robots.empty() ||
        !map->state_->unreconciled.empty() || !map->state_->connection_losses.empty()) return false;
    maps_.erase(maps_.find(id));
    return true;
}

void MapPlanningContext::set_inputs_available(bool available) {
    if (inputs_available_ == available) return;
    inputs_available_ = available;
    pending_validation_.reset();
    inputs_changed();
}

MapResult<> MapPlanningContext::publish_environment(traffic::PlanningEnvironment prepared) {
    auto staged = stage(std::move(prepared));
    if (!staged) return staged;
    // До первого снимка нет результата ядра для переноса. Даже тогда нельзя потерять
    // исполнение, которое уже успел сообщить Dispatch.
    if (sequence_ || !recoveries_.empty() || !state_->reservations.robots.empty() ||
        !state_->unreconciled.empty() || !state_->connection_losses.empty()) return {};
    for (const auto& [id, robot] : robots_) {
        if (robot.move || robot.pending || robot.retired || robot.load || robot.binding) return {};
    }
    environment_ = std::move(replacement_);
    return {};
}

MapPlanningContext::MapPlanningContext(traffic::PlanningEnvironment prepared, std::optional<traffic::BaseHorizon> horizon)
    : environment_(std::make_shared<const traffic::PlanningEnvironment>(std::move(prepared))), horizon_(horizon),
      state_(std::make_shared<const traffic::PlanningState>()) {}

MapResult<> MapPlanningContext::stage(traffic::PlanningEnvironment candidate) {
    if (!prepared(candidate)) return std::unexpected(PlanningFailure{MapFailure::InvalidEnvironment});
    if (candidate.id.map_id != environment_->id.map_id)
        return std::unexpected(PlanningFailure{MapFailure::WrongMap});
    if (!newer(candidate.id, replacement_ ? replacement_->id : environment_->id))
        return std::unexpected(PlanningFailure{MapFailure::OutdatedEnvironment});
    replacement_failure_.reset();
    replacement_ = std::make_shared<const traffic::PlanningEnvironment>(std::move(candidate));
    inputs_changed();
    return {};
}

bool MapPlanningContext::discard_replacement(const traffic::EnvironmentId& candidate) {
    if (!replacement_ || replacement_->id != candidate) return false;
    replacement_.reset();
    replacement_failure_.reset();
    inputs_changed();
    return true;
}

void MapPlanningContext::change_planning_policy(traffic::BaseHorizon horizon) {
    // At a cycle boundary, discard resumable calculations only. Installed rights and tickets stay intact.
    horizon_ = horizon;
    pending_validation_.reset();
    paused_.reset();
    traffic_pending_ = true;
    assignment_pending_ = true;
}

MapResult<Calculation> MapPlanningContext::begin(snapshots::SnapshotContext settings, dispatch::Mode mode) {
    return start(Purpose::Traffic, std::move(settings), mode);
}

MapResult<Calculation> MapPlanningContext::begin_validation(snapshots::SnapshotContext settings, dispatch::Mode mode) {
    if (!needs_validation()) return std::unexpected(PlanningFailure{MapFailure::OutdatedResult});
    auto work = start(Purpose::Validation, std::move(settings), mode);
    if (!work) pending_validation_.reset();
    return work;
}

MapResult<Calculation> MapPlanningContext::begin_replacement(snapshots::SnapshotContext settings) {
    if (!replacement_) return std::unexpected(PlanningFailure{MapFailure::NoReplacement});
    if (!can_replace()) return std::unexpected(PlanningFailure{MapFailure::RecoveryRequired});
    auto work = start(Purpose::Replacement, std::move(settings));
    if (work) replacement_failure_.reset();
    else if (const auto* reason = std::get_if<MapFailure>(&work.error().reason);
             reason && (*reason == MapFailure::IncompatibleRoute || *reason == MapFailure::ConflictingProtection))
        replacement_failure_ = work.error();
    return work;
}

snapshots::RobotFrame MapPlanningContext::Robot::planning_frame(const traffic::PlanningEnvironment& target) const {
    auto result = frame();
    if (arrival && arrival->map_version == target.id.map_version) {
        const auto edge = target.network().edges.find(arrival->edge);
        if (edge != target.network().edges.end() && edge->second.edge.to == arrival->node)
            result.arrival_edge = arrival->edge;
    }
    if (binding && !binding_stopped && !awaiting_pick_state && binding->expects_pick() && !load) {
        const auto& shape = *result.observation.state.robot.motion.geometry;
        const auto profile = target.profiles().find(shape.profile_id);
        if (profile != target.profiles().end()) result.pending_loads = profile->second.possible_loads;
    }
    return result;
}

MapResult<Calculation> MapPlanningContext::start(Purpose purpose, snapshots::SnapshotContext settings,
                                                   dispatch::Mode mode) {
    if (!inputs_available_) return std::unexpected(PlanningFailure{MapFailure::IncompleteInputs});
    if (running_) return std::unexpected(PlanningFailure{MapFailure::Running});
    if (sequence_ == std::numeric_limits<std::uint64_t>::max())
        return std::unexpected(PlanningFailure{MapFailure::SequenceExhausted});
    if (state_->last_time && settings.clock.elapsed < *state_->last_time)
        return std::unexpected(PlanningFailure{MapFailure::InvalidTime});

    if (!dispatch_instance_.empty() && settings.dispatch_instance != dispatch_instance_)
        return std::unexpected(PlanningFailure{snapshots::Issue::WrongSession});
    if ((purpose == Purpose::Assignment && !state_->unreconciled.empty()) ||
        (purpose != Purpose::Traffic && (inventory_missing_ || recovery_ready())))
        return std::unexpected(PlanningFailure{MapFailure::RecoveryRequired});
    const bool replacing = purpose == Purpose::Replacement;
    const auto& target = replacing ? replacement_ : environment_;
    std::vector<snapshots::RobotFrame> frames;
    frames.reserve(robots_.size() + recoveries_.size());
    std::vector<traffic::ExecutionId> retired;
    for (const auto& [id, robot] : robots_) {
        if (recovering(id)) continue;
        if (!robot.verified) return std::unexpected(PlanningFailure{MapFailure::UnverifiedRobot, id});
        if (robot.awaiting_load_state(*state_))
            return std::unexpected(PlanningFailure{MapFailure::AwaitingLoadState, id});
        auto& frame = frames.emplace_back(robot.planning_frame(*target));
        if (robot.retired) retired.push_back(*robot.retired);
        if (replacing && frame.move) frame.move->issued.id.environment = target->id;
    }

    for (auto& [id, slot] : recoveries_) {
        if (!slot.staged) continue;
        const auto& robot = slot.staged->robot;
        if (settings.clock.elapsed - robot.history.latest()->observed_at > settings.state_timeout) {
            slot.staged.reset();
            continue;
        }
        frames.push_back(robot.planning_frame(*target));
        if (robot.retired) retired.push_back(*robot.retired);
    }

    settings.sequence = sequence_ + 1;
    auto queue = queue_;
    // Запрет пары может относиться к роботу, который ещё не появился на этой карте.
    std::erase_if(queue.constraints, [&](const auto& rule) {
        return recovering(rule.robot_id) || !robots_.contains(rule.robot_id);
    });
    auto inputs = snapshots::build_snapshots(*target, settings, frames, std::move(queue));
    if (!inputs) return std::unexpected(PlanningFailure{inputs.error().issue, inputs.error().robot_id});
    for (auto& robot : inputs->traffic.robots) {
        const auto slot = recoveries_.find(robot.robot_id);
        robot.revision = slot == recoveries_.end() ? robots_.at(robot.robot_id).revision
                                                   : slot->second.staged->robot.revision;
    }
    inputs->traffic.retired = std::move(retired);
    MapCalculation work{target, state_, std::move(*inputs)};
    work.command_mode = mode;
    work.stop_margin_m = settings.idle_tolerance_m;
    work.start_position_tolerance_m = settings.start_position_tolerance_m;
    work.state_timeout = settings.state_timeout;
    const bool reconciled = !inventory_missing_ && state_->unreconciled.empty();
    if (horizon_ && reconciled && (purpose == Purpose::Traffic || purpose == Purpose::Validation))
        work.admission = traffic::AdmissionOptions{.horizon = horizon_, .review_mode = traffic::BaseReviewMode::Selective};
    if (recovery_ready()) {
        if (auto result = prepare_recovery(work); !result) return std::unexpected(result.error());
    } else if (purpose != Purpose::Assignment && reconciled) {
        prepare_movements(work, settings);
    }
    if (replacing) {
        const auto safe = change::compatible(*environment_, *target, *state_, work.inputs.traffic);
        if (!safe) return std::unexpected(safe.error());
        work.previous_version = state_;
        work.prior = std::make_shared<const traffic::PlanningState>();
    }
    if (purpose == Purpose::Validation) work.to_validate = pending_validation_;
    paused_.reset();
    window_.reset();
    running_ = std::make_shared<const MapCalculation>(std::move(work));
    pending_validation_.reset();
    validated_.reset();
    sequence_ = settings.sequence;
    if (purpose == Purpose::Traffic || purpose == Purpose::Validation) {
        const auto trigger = running_->to_validate ? metrics::Trigger::Validation :
            !running_->inputs.traffic.reconnections.empty() ? metrics::Trigger::Recovery : metrics::Trigger::Inputs;
        timeline_.begin(running_->id(), settings.clock, trigger);
    }
    dirty_ = false;
    return running_;
}

MapReview::MapReview(const MapCalculation& work, Outcome result, metrics::TrafficReview measured,
                     Milliseconds deadline,
                     std::optional<Milliseconds> motion_deadline, std::shared_ptr<const movement::Review> proposals)
    : environment(work.environment), source(work.id()), outcome(std::move(result)), measured_(measured),
      review_at(deadline), motion_at(motion_deadline), movements(std::move(proposals)) {}

MapReview MapCalculation::assess(const traffic::GroupSearchOptions& search, const metrics::Clock& measure) const {
    const PlanningCoordinator coordinator;
    const auto started = metrics::read(measure);
    if (to_validate) {
        auto validation = coordinator.validate_decision(*to_validate, *this, search);
        const metrics::TrafficReview measured{metrics::elapsed(started, metrics::read(measure)), {}, {}};
        if (!validation) return {*this, std::unexpected(PlanningFailure{validation.error()}), measured};
        MapReview reply{*this, prior, measured};
        reply.validation = std::make_shared<const traffic::DecisionValidation>(std::move(*validation));
        return reply;
    }
    auto batch = coordinator.plan_decisions(*this, search);
    const auto elapsed = [&] { return metrics::elapsed(started, metrics::read(measure)); };
    if (!batch) return {*this, std::unexpected(PlanningFailure{batch.error()}), {elapsed(), {}, {}}};
    const auto& result = (*batch)->result();
    std::shared_ptr<const traffic::DecisionValidation> checked;
    if (command_mode == dispatch::Mode::Prepare && admission && !(*batch)->dependencies().empty()) {
        auto validation = coordinator.validate_decision(**batch, *this, search);
        if (!validation) return {*this, std::unexpected(PlanningFailure{validation.error()}),
                                 metrics::summarize(result, elapsed())};
        checked = std::make_shared<const traffic::DecisionValidation>(std::move(*validation));
    }
    const auto measured = metrics::summarize(result, elapsed());
    if (previous_version) {
        const auto safe = change::verify(*previous_version, result);
        if (!safe) return {*this, std::unexpected(safe.error()), measured};
    }
    if (!inputs.traffic.reconnections.empty() && result.unreconciled.empty()) {
        // До последней сверки вся карта остаётся закрытой. Затем проверяем восстановленные права вместе.
        const auto safe = change::check_conflicts(result.reservations);
        if (!safe) return {*this, std::unexpected(safe.error()), measured};
    }
    auto next = traffic::TrafficPlanner{}.apply_feedback(*prior, result, dispatch::unissued(result, *prior));
    if (!next) return {*this, std::unexpected(PlanningFailure{next.error()}), measured};
    auto movements = std::make_shared<const movement::Review>(std::move(*batch), holds);
    MapReview reply{*this, std::make_shared<const traffic::PlanningState>(std::move(*next)), measured,
                    result.review_at, next_motion_review(result), std::move(movements)};
    reply.validation = std::move(checked);
    return reply;
}

bool MapPlanningContext::current(const traffic::SnapshotId& source) const {
    return !needs_review() && !running_ && !replacement_ && state_->last_applied == source;
}

bool MapPlanningContext::abandon(const traffic::SnapshotId& source) {
    if (assignment_ || !running_ || running_->id() != source) return false;
    timeline_.finish(source, metrics::Completion::Failed, {});
    running_.reset();
    dirty_ = true;
    return true;
}

MapResult<> MapPlanningContext::finish(MapReview review, Milliseconds now) {
    const bool replacing = replacement_ && review.environment == replacement_;
    const auto source = review.source;
    const auto measured = review.measurements().core_time;
    const auto proposals = review.movements;
    auto result = apply_review(std::move(review), now);
    record_review(source, measured, proposals, result);
    if (replacing && result) timeline_ = {};
    if (replacing && !result) {
        const auto* reason = std::get_if<MapFailure>(&result.error().reason);
        if (!reason || (*reason != MapFailure::OutdatedResult && *reason != MapFailure::InvalidTime &&
                        (*reason != MapFailure::UnverifiedProtection || !result.error().robot_id.empty())))
            replacement_failure_ = result.error();
    }
    return result;
}

MapResult<> MapPlanningContext::apply_review(MapReview review, Milliseconds now) {
    const auto outdated = std::unexpected(PlanningFailure{MapFailure::OutdatedResult});
    if (assignment_ || !running_ || running_->id() != review.source || running_->environment != review.environment)
        return outdated;
    const auto work = std::move(running_);
    if (dirty_) {
        // Устаревший снимок целиком не применяем. Разрешена одна проверка его независимых предложений.
        if (inputs_available_ && !recovery_ready() && !replacement_ && !work->previous_version && work->prior == state_ && review.movements &&
            !review.movements->decisions->dependencies().empty())
            pending_validation_ = review.movements->decisions;
        return outdated;
    }
    dirty_ = true;
    if (!review.outcome) return std::unexpected(review.outcome.error());
    if (now < work->inputs.traffic.now) return std::unexpected(PlanningFailure{MapFailure::InvalidTime});
    if (work->lost_freshness(now))
        return std::unexpected(PlanningFailure{MapFailure::UnverifiedProtection});

    if (work->to_validate) {
        if (!review.validation || review.validation->checked_on != work->id() ||
            review.validation->source != work->to_validate->result().source || state_ != work->prior)
            return outdated;
        // Проверка не применяет старое состояние. Для новых данных всё ещё нужен обычный проход.
        offer_commands(work, review, now);
        validated_ = std::move(review.validation);
        return {};
    }
    const auto& next = *review.outcome;
    if (!next || next->last_applied != review.source || next->last_time != work->inputs.traffic.now)
        return outdated;
    for (const auto& [id, reply] : work->inputs.traffic.reconnections) {
        if (next->unreconciled.contains(id) || next->connection_losses.contains(id))
            return std::unexpected(PlanningFailure{MapFailure::UnverifiedProtection, id});
    }
    if (work->previous_version) {
        if (replacement_ != work->environment || state_ != work->previous_version) return outdated;
        for (auto& [id, robot] : robots_) {
            if (environment_->id.map_version != replacement_->id.map_version) robot.diagnostics = {};
            if (!robot.move) continue;
            auto& environment = robot.move->issued.id.environment;
            environment.map_version = replacement_->id.map_version;
            environment.revision = replacement_->id.revision;
        }
        environment_ = std::move(replacement_);
        observations_.replaced();
    } else {
        observations_.applied(now);
    }
    validated_.reset();
    offer_commands(work, review, now);
    state_ = next;
    movements_ = std::move(review.movements);
    if (movements_) remember_traffic();
    traffic_pending_ = !work->inputs.traffic.reconnections.empty();
    if (traffic_pending_) finish_recovery(*work);
    review_at_ = review.review_at;
    motion_at_ = review.motion_at;
    for (auto& [id, robot] : robots_) {
        if (recovering(id)) continue;
        robot.load_changed_at.reset();
        if (!robot.retired) continue;
        const auto& record = state_->reservations.robots.at(id);
        if (!record.occupancy || !record.occupancy->confirmed) continue;
        if (!record.route) robot.retired.reset();
        else if (robot.move && record.route->execution == robot.move->issued.id &&
                 !record.route->execution.same_step(*robot.retired)) {
            robot.retired.reset();
            traffic_pending_ = true;
        }
    }
    dirty_ = false;
    return {};
}

} // namespace fleet_control::planning
