#pragma once

#include "planning/PlanningCoordinator.hpp"
#include "planning/dispatch/Commands.hpp"
#include "planning/metrics/PlanningMetrics.hpp"
#include "planning/metrics/Timeline.hpp"
#include "planning/movement/Review.hpp"
#include "planning/movement/Traffic.hpp"
#include "planning/recovery/Recovery.hpp"
#include "planning/service/Frame.hpp"
#include "planning/snapshots/BuildSnapshots.hpp"

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <variant>

namespace fleet_control::planning {

enum class MapFailure {
    InvalidEnvironment, DuplicateMap, WrongMap, OutdatedEnvironment, NoReplacement,
    Running, OutdatedResult, InvalidTime, SequenceExhausted, UnknownRobot, UnverifiedRobot,
    WrongExecution, PendingCommand, PendingLoad, UnconfirmedStop, UnconfirmedLoad, AwaitingLoadState,
    IncompatibleRoute, UnverifiedProtection, ConflictingProtection, InvalidAssignmentPolicy,
    AlreadyAssigned, WrongAssignment, InvalidCommand, AlreadyHandedOff, JournalRequired,
    RecoveryRequired, StaleRecovery, IncompleteInputs
};

struct PlanningFailure {
    std::variant<MapFailure, snapshots::Issue, traffic_planning_core::PlanningError,
                 mission_planning_core::PlanningError> reason;
    std::string robot_id{};
};

template<class T = void>
using MapResult = std::expected<T, PlanningFailure>;

class MapReview {
    friend struct MapCalculation;
    friend class MapPlanningContext;
    using Outcome = MapResult<std::shared_ptr<const traffic_planning_core::PlanningState>>;

    MapReview(const MapCalculation& work, Outcome result, metrics::TrafficReview measured,
              snapshots::Milliseconds deadline = {},
              std::optional<snapshots::Milliseconds> motion_deadline = {},
              std::shared_ptr<const movement::Review> proposals = {});

    std::shared_ptr<const traffic_planning_core::PlanningEnvironment> environment;
    traffic_planning_core::SnapshotId source;
    Outcome outcome;
    metrics::TrafficReview measured_;
    snapshots::Milliseconds review_at;
    std::optional<snapshots::Milliseconds> motion_at;
    std::shared_ptr<const movement::Review> movements;
    std::shared_ptr<const traffic_planning_core::DecisionValidation> validation;

public:
    [[nodiscard]] const metrics::TrafficReview& measurements() const & { return measured_; }
    const metrics::TrafficReview& measurements() const && = delete;
};

// Рабочему потоку нужны только неизменяемые данные одного прохода.
struct MapCalculation {
    MapCalculation(const MapCalculation&) = delete;
    MapCalculation(MapCalculation&&) = default;

    std::shared_ptr<const traffic_planning_core::PlanningEnvironment> environment;
    std::shared_ptr<const traffic_planning_core::PlanningState> prior;
    snapshots::PlanningSnapshots inputs;
    movement::Holds holds;
    dispatch::Mode command_mode{dispatch::Mode::Observe};
    std::optional<double> stop_margin_m{};
    std::optional<double> start_position_tolerance_m{};
    snapshots::Milliseconds state_timeout{};
    std::optional<traffic_planning_core::AdmissionOptions> admission{};
    std::shared_ptr<const traffic_planning_core::DecisionBatch> to_validate{};
    // Только для смены версии. Старая защита нужна для сверки после пересчёта.
    std::shared_ptr<const traffic_planning_core::PlanningState> previous_version{};

    [[nodiscard]] const traffic_planning_core::SnapshotId& id() const { return inputs.traffic.id; }
    [[nodiscard]] bool lost_freshness(snapshots::Milliseconds now) const;
    [[nodiscard]] MapReview assess(const traffic_planning_core::GroupSearchOptions& search,
                                   const metrics::Clock& measure = metrics::Steady::now) const;

private:
    friend class MapPlanningContext;
    MapCalculation(std::shared_ptr<const traffic_planning_core::PlanningEnvironment> target,
                   std::shared_ptr<const traffic_planning_core::PlanningState> state,
                   snapshots::PlanningSnapshots snapshots)
        : environment(std::move(target)), prior(std::move(state)), inputs(std::move(snapshots)) {}
};

using Calculation = std::shared_ptr<const MapCalculation>;

struct LoadChange {
    std::string operation_id;
    std::vector<traffic_planning_core::LoadFootprint> expected_loads;
    std::optional<double> speed_limit_mps{};
};

// Все изменения выполняет один владелец карты. Поток расчёта не получает ссылку на контекст.
class MapPlanningContext {
public:
    MapPlanningContext(const MapPlanningContext&) = delete;
    MapPlanningContext& operator=(const MapPlanningContext&) = delete;

    [[nodiscard]] const auto& environment() const { return *environment_; }
    [[nodiscard]] auto active_snapshot() const { return environment_; }
    // До принятия новой среды выдача назначений приостановлена.
    [[nodiscard]] const auto& assignment_environment() const { return replacement_ ? *replacement_ : *environment_; }
    [[nodiscard]] const auto& state() const { return *state_; }
    [[nodiscard]] bool running() const { return static_cast<bool>(running_); }
    [[nodiscard]] const auto& replacement_failure() const { return replacement_failure_; }
    [[nodiscard]] bool has_replacement() const { return static_cast<bool>(replacement_); }
    [[nodiscard]] bool can_replace() const {
        return inputs_available_ && !inventory_missing_ && replacement_ && recoveries_.empty();
    }
    [[nodiscard]] bool inputs_available() const { return inputs_available_; }
    // Реестр, документ карты и наблюдения должны быть согласованы до нового расчёта.
    void set_inputs_available(bool available);
    // До получения полного списка обязательств могут быть неизвестны даже номера роботов.
    void require_inventory(bool required);
    [[nodiscard]] bool inventory_ready() const { return !inventory_missing_; }
    [[nodiscard]] std::uint32_t add_attempt(const std::string& id) const {
        const auto it = robots_.find(id);
        return it == robots_.end() ? 0 : it->second.add_attempt.value_or(0);
    }
    [[nodiscard]] MapResult<> publish_environment(traffic_planning_core::PlanningEnvironment prepared);
    void change_planning_policy(traffic_planning_core::BaseHorizon horizon);
    [[nodiscard]] bool needs_review() const { return dirty_ || traffic_pending_; }
    [[nodiscard]] bool needs_assignment() const {
        return inputs_available_ && !inventory_missing_ && assignment_pending_ && !queue_.missions.empty() &&
               !replacement_ && !running_ && !recovery_ready() && state_->unreconciled.empty();
    }
    [[nodiscard]] auto review_at() const { return review_at_; }
    [[nodiscard]] std::uint64_t input_revision() const { return input_revision_; }
    [[nodiscard]] metrics::Observations observation_metrics() const { return observations_.totals(); }
    [[nodiscard]] const metrics::Timeline& timeline() const { return timeline_; }
    void order_timing(const std::string& robot, const metrics::Order& event) { timeline_.delivered(robot, event); }
    [[nodiscard]] bool has_paused_assignment() const { return static_cast<bool>(paused_); }
    [[nodiscard]] MapResult<service::Frame> service_frame(snapshots::SnapshotContext settings,
                                                           snapshots::MissionQueue work);
    [[nodiscard]] bool service_current(const service::Frame& frame, snapshots::Milliseconds now) const;
    [[nodiscard]] mission_planning_core::RobotSnapshot service_candidate(const std::string& robot) const;
    [[nodiscard]] bool service_start_allowed(const std::string& robot, const std::string& mission,
                                              snapshots::ClockSample now, snapshots::Milliseconds timeout) const;
    [[nodiscard]] bool needs_clearance(const std::string& robot, const std::string& waiting) const;
    [[nodiscard]] bool current(const traffic_planning_core::SnapshotId& source) const;

    [[nodiscard]] movement::Status movement_status() const;
    [[nodiscard]] movement::TrafficFrame traffic_frame() const;
    [[nodiscard]] const movement::WaitRecord* traffic_wait(const std::string& robot) const;
    [[nodiscard]] std::shared_ptr<const movement::Review> movement_review() const {
        return movements_ && current(movements_->result().source) ? movements_ : nullptr;
    }

    [[nodiscard]] bool needs_validation() const {
        return inputs_available_ && !inventory_missing_ && pending_validation_ && !replacement_ && !running_ &&
               !recovery_ready();
    }
    [[nodiscard]] auto validated_movements() const { return validated_; }
    [[nodiscard]] MapResult<Calculation> begin_validation(snapshots::SnapshotContext settings,
                                                         dispatch::Mode mode = dispatch::Mode::Observe);

    [[nodiscard]] std::shared_ptr<const dispatch::Offers> command_offers() const;
    [[nodiscard]] MapResult<dispatch::Tickets> install_commands(const dispatch::Offers& offers,
                                                                std::span<const dispatch::Selection> selected,
                                                                snapshots::Milliseconds now);
    [[nodiscard]] MapResult<> check_command(const dispatch::Ticket& ticket, snapshots::Milliseconds now,
                                            std::uint32_t add_attempt) const;
    [[nodiscard]] std::optional<dispatch::Handling> settled_command(const dispatch::Ticket& ticket) const;
    [[nodiscard]] MapResult<> take_command(const dispatch::Ticket& ticket, snapshots::Milliseconds now,
                                           std::uint32_t add_attempt = 0);
    [[nodiscard]] MapResult<dispatch::Handling> report_command(const dispatch::Ticket& ticket,
                                                               dispatch::Report report, snapshots::Milliseconds now);

    [[nodiscard]] MapResult<recovery::Tickets> restart(const std::string& instance, std::span<const std::string> roster,
                                                        snapshots::Milliseconds now,
                                                        recovery::Cause cause = recovery::Cause::Restart);
    [[nodiscard]] bool recovered(const recovery::Ticket& ticket) const;
    [[nodiscard]] bool recovery_staged(const recovery::Ticket& ticket) const;
    [[nodiscard]] bool can_resume(const recovery::Ticket& ticket) const;
    [[nodiscard]] const std::string& dispatch_instance() const { return dispatch_instance_; }
    [[nodiscard]] MapResult<recovery::Ticket> interrupt(const std::string& robot, std::string instance,
                                                         snapshots::Milliseconds now, recovery::Cause cause);
    [[nodiscard]] MapResult<> stage_recovery(const recovery::Ticket& ticket, recovery::Evidence evidence,
                                            snapshots::ClockSample now, snapshots::Milliseconds timeout);
    [[nodiscard]] const recovery::Completion* recovered_completion(const std::string& robot) const;
    struct RobotReview {
        recovery::Ticket interruption{};
        bool mismatch{};
        bool protected_execution{};
        bool verified{};
    };
    [[nodiscard]] bool stage_initial_position(const recovery::Ticket& ticket, const recovery::Evidence& evidence,
                                               snapshots::ClockSample now, snapshots::Milliseconds state_timeout,
                                               snapshots::WallTime inventory_expires_at);
    void clear_initial_position(const recovery::Ticket& ticket);
    [[nodiscard]] bool initial_position_ready(const std::string& robot, const snapshots::StateStamp& stamp,
                                               snapshots::WallTime now) const;
    void recovery_mismatch(const recovery::Ticket& ticket);
    [[nodiscard]] RobotReview robot_review(const std::string& id) const;
    [[nodiscard]] bool recovering(const std::string& id) const { return recoveries_.contains(id); }

    [[nodiscard]] const snapshots::Observation* observation(const std::string& robot_id) const;
    [[nodiscard]] bool needs_progress_read(const std::string& robot_id) const;
    [[nodiscard]] bool can_change_map(const std::string& id) const;
    [[nodiscard]] bool confirm_departure(const std::string& id);
    [[nodiscard]] bool tracks_robot(const std::string& id) const {
        return robots_.contains(id) || recoveries_.contains(id) || state_->reservations.robots.contains(id);
    }
    [[nodiscard]] MapResult<snapshots::Change> observe(snapshots::LiveState state, snapshots::ClockSample now,
                                                        snapshots::Milliseconds timeout);
    [[nodiscard]] MapResult<> set_access(const std::string& robot_id, snapshots::AssignmentAccess access,
                                         std::optional<std::string> station_id = {});
    void set_queue(snapshots::MissionQueue queue, assignment::Confirm confirm = {},
                   assignment::MayMove may_move = {});
    [[nodiscard]] MapResult<> synchronize_step(const assignment::Binding& binding, std::uint32_t add_attempt,
                                                snapshots::ConfirmedMove move, snapshots::Milliseconds now,
                                                snapshots::Milliseconds state_timeout);
    [[nodiscard]] MapResult<> record_move(snapshots::ConfirmedMove move);
    [[nodiscard]] MapResult<> confirm_stop(const traffic_planning_core::ExecutionId& execution);
    [[nodiscard]] MapResult<> begin_load_change(const std::string& robot_id, LoadChange change);
    [[nodiscard]] MapResult<> confirm_load_change(const std::string& robot_id, std::string_view operation_id,
                                                  std::uint64_t observation_sequence);

    [[nodiscard]] MapResult<> stage(traffic_planning_core::PlanningEnvironment prepared);
    [[nodiscard]] bool discard_replacement(const traffic_planning_core::EnvironmentId& candidate);
    [[nodiscard]] MapResult<Calculation> begin(snapshots::SnapshotContext settings,
                                               dispatch::Mode mode = dispatch::Mode::Observe);
    [[nodiscard]] MapResult<assignment::Work> begin_assignment(snapshots::SnapshotContext settings,
                                                                assignment::Policy policy);
    [[nodiscard]] MapResult<assignment::Applied>
    apply_assignments(assignment::Review review, snapshots::ClockSample now,
                      std::span<const mission_planning_core::Candidate> accepted);
    [[nodiscard]] const assignment::Binding* binding(const std::string& robot_id) const;
    [[nodiscard]] MapResult<> release_assignment(const std::string& robot_id,
                                                 const traffic_planning_core::SnapshotId& source);
    [[nodiscard]] MapResult<Calculation> begin_replacement(snapshots::SnapshotContext settings);
    [[nodiscard]] MapResult<> finish(MapReview review, snapshots::Milliseconds now);
    [[nodiscard]] bool abandon_assignment(const assignment::Work& work);
    [[nodiscard]] bool abandon(const traffic_planning_core::SnapshotId& source);

private:
    friend class PlanningRegistry;
    friend class ReviewSchedule;
    MapPlanningContext(traffic_planning_core::PlanningEnvironment prepared,
                       std::optional<traffic_planning_core::BaseHorizon> horizon);

    struct LoadHold {
        std::string operation_id;
        std::uint64_t started_after;
        std::vector<traffic_planning_core::LoadFootprint> previous;
        std::vector<traffic_planning_core::LoadFootprint> expected;
        std::optional<double> speed_limit_mps;
    };
    struct PendingCommand {
        dispatch::Ticket ticket;
        std::uint64_t revision;
        snapshots::Milliseconds installed_at;
        snapshots::Milliseconds expires_at;
        snapshots::Milliseconds state_timeout;
        std::optional<snapshots::Milliseconds> handed_at{};
        std::uint64_t after_sequence{};
        std::uint32_t add_attempt{};
        bool acknowledged{};
        bool unknown{};
        std::optional<dispatch::RobotReply> reply{};
        std::optional<double> before_m{};
    };
    struct SettledCommand {
        dispatch::Ticket ticket;
        dispatch::Report report;
        snapshots::Milliseconds state_timeout{};
        bool awaiting_progress{};

        [[nodiscard]] bool accepted() const {
            const auto* reply = std::get_if<dispatch::RobotReply>(&report);
            return reply && reply->result == dispatch::RobotReply::Result::Accepted;
        }

        [[nodiscard]] bool rejected() const {
            const auto* reply = std::get_if<dispatch::RobotReply>(&report);
            return reply && reply->result == dispatch::RobotReply::Result::Rejected;
        }
    };
    struct Arrival {
        std::string edge;
        std::string node;
        std::string registration;
        std::uint64_t map_version;
    };
    struct Robot {
        snapshots::ObservationHistory history;
        std::optional<Arrival> arrival{};
        std::optional<PendingCommand> pending{};
        recovery::Ticket restored_by{};
        std::optional<SettledCommand> settled{};
        snapshots::AssignmentAccess access{};
        std::optional<assignment::Binding> binding{};
        std::optional<std::string> station_id{};
        std::optional<snapshots::ConfirmedMove> move{};
        std::optional<traffic_planning_core::ExecutionId> retired{};
        std::optional<LoadHold> load{};
        std::optional<std::uint64_t> load_changed_at{};
        bool awaiting_pick_state{};
        std::uint64_t move_sequence{};
        std::uint64_t revision{};
        bool binding_stopped{};
        std::optional<std::string> recovery_hold{};
        std::optional<recovery::Completion> completion{};
        std::optional<std::uint32_t> add_attempt{};
        std::uint64_t checkpoint_version{};
        bool verified{};
        bool expired{};
        metrics::BaseWait wait{};
        movement::Diagnostics diagnostics{};
        void observe_wait(const traffic_planning_core::PlanningEnvironment& environment, metrics::WaitMetrics& totals,
                          const snapshots::ConfirmedMove& confirmed);

        void remember_arrival(const traffic_planning_core::ExecutionState& route, std::size_t visit);
        void check_arrival();
        [[nodiscard]] bool state_ahead() const;
        [[nodiscard]] snapshots::RobotFrame frame() const;
        [[nodiscard]] snapshots::RobotFrame planning_frame(const traffic_planning_core::PlanningEnvironment& target) const;
        [[nodiscard]] std::optional<movement::Hold> movement_hold(const MapCalculation& work,
                                                                  snapshots::Milliseconds timeout) const;
        [[nodiscard]] bool awaiting_load_state(const traffic_planning_core::PlanningState& state) const;
    };

    [[nodiscard]] MapResult<dispatch::Handling> report_progress(Robot& robot, const dispatch::Report& report,
                                                                 snapshots::Milliseconds now);
    dispatch::Handling reconcile_progress(Robot& robot, snapshots::Milliseconds now);

    struct RestoredRobot {
        Robot robot;
        std::optional<traffic_planning_core::CommandFeedback> outcome{};
        std::set<std::string> command_ids{};
    };
    struct Recovery {
        recovery::Ticket ticket;
        std::optional<RestoredRobot> staged{};
        bool mismatch{};
        std::optional<snapshots::StateStamp> newest{};
        std::uint64_t checkpoint_version{};
        struct InitialPosition {
            snapshots::StateStamp state;
            snapshots::WallTime expires_at;
        };
        std::optional<InitialPosition> initial_position{};
        [[nodiscard]] bool remember(const snapshots::StateStamp& stamp);
    };
    std::map<std::string, Recovery> recoveries_;
    std::string dispatch_instance_;
    bool inventory_missing_{};
    [[nodiscard]] MapResult<recovery::Tickets> interrupt_group(const std::set<std::string>& ids,
        const std::string& instance, snapshots::Milliseconds now, recovery::Cause cause);
    [[nodiscard]] std::optional<snapshots::Session> previous_session(const std::string& id) const;

    [[nodiscard]] bool recovery_ready() const;
    [[nodiscard]] MapResult<RestoredRobot> restore_robot(const recovery::Request& request,
        recovery::Evidence evidence, snapshots::ClockSample now, snapshots::Milliseconds timeout) const;
    [[nodiscard]] MapResult<> prepare_recovery(MapCalculation& work) const;
    void finish_recovery(const MapCalculation& work);

    using Environment = std::shared_ptr<const traffic_planning_core::PlanningEnvironment>;
    Environment environment_;
    Environment replacement_;
    std::optional<PlanningFailure> replacement_failure_;
    MapResult<> apply_review(MapReview review, snapshots::Milliseconds now);
    void record_review(const traffic_planning_core::SnapshotId& source, std::optional<metrics::Duration> elapsed,
                       const std::shared_ptr<const movement::Review>& proposals, const MapResult<>& applied);
    std::optional<traffic_planning_core::BaseHorizon> horizon_;
    std::shared_ptr<const traffic_planning_core::PlanningState> state_;
    std::map<std::string, Robot> robots_;
    metrics::ObservationTracker observations_;
    metrics::Timeline timeline_;
    snapshots::MissionQueue queue_;
    assignment::Confirm confirm_assignments_;
    assignment::MayMove may_move_;
    std::uint64_t sequence_{};
    std::optional<snapshots::Milliseconds> review_at_;
    std::optional<snapshots::Milliseconds> motion_at_;
    std::uint64_t input_revision_{};
    struct CommandWindow {
        Calculation work;
        std::shared_ptr<const traffic_planning_core::PlanningResult> result;
        std::shared_ptr<const dispatch::Offers> offers;
        snapshots::Milliseconds checked_at;
        snapshots::Milliseconds expires_at;
    };
    std::optional<CommandWindow> window_;
    Calculation running_;
    std::shared_ptr<const movement::Review> movements_;
    std::shared_ptr<const traffic_planning_core::DecisionBatch> pending_validation_;
    std::shared_ptr<const traffic_planning_core::DecisionValidation> validated_;
    bool inputs_available_{true};
    bool dirty_{true};
    bool traffic_pending_{};
    bool assignment_pending_{};

    assignment::Work assignment_;
    assignment::Work paused_;

    void traffic_changed() {
        ++input_revision_;
        window_.reset();
        validated_.reset();
        dirty_ = true;
        paused_.reset();
    }

    void inputs_changed() {
        traffic_changed();
        assignment_pending_ = true;
    }

    [[nodiscard]] std::optional<snapshots::Milliseconds>
    advance_time(snapshots::Milliseconds now, snapshots::Milliseconds state_timeout);

    [[nodiscard]] bool assignment_current(const assignment::Task& task, snapshots::ClockSample now) const;

    enum class Purpose { Traffic, Assignment, Replacement, Validation };
    [[nodiscard]] MapResult<Calculation> start(Purpose purpose, snapshots::SnapshotContext settings,
                                               dispatch::Mode mode = dispatch::Mode::Observe);
    [[nodiscard]] bool may_move(const assignment::Binding& binding) const {
        if (inventory_missing_) return false;
        if (!may_move_) return true;
        const auto& robot = robots_.at(binding.assignment.candidate.robot_id);
        return may_move_(binding, robot.move ? assignment::MoveKind::Continue : assignment::MoveKind::Start);
    }
    void remember_traffic();
    void collect_waits(const movement::Review& review, movement::Status& status) const;
    void offer_commands(const Calculation& work, const MapReview& review, snapshots::Milliseconds now);
    void prepare_movements(MapCalculation& work, const snapshots::SnapshotContext& settings) const;
    [[nodiscard]] MapResult<snapshots::Change> accept_state(snapshots::LiveState state, snapshots::ClockSample now,
                                                            snapshots::Milliseconds timeout);
    [[nodiscard]] MapResult<dispatch::Handling> reconcile_command(Robot& robot, snapshots::Milliseconds now);
    [[nodiscard]] MapResult<dispatch::Handling> apply_outcome(Robot& robot, dispatch::Handling outcome, snapshots::Milliseconds now,
                                                              std::optional<snapshots::ConfirmedMove> move = {});
    [[nodiscard]] MapResult<Robot*> verified_robot(const std::string& id);
};

class PlanningRegistry {
public:
    // Без настроек выдачи остаётся доступен расчёт расписаний для автономного разбора.
    PlanningRegistry() = default;
    explicit PlanningRegistry(traffic_planning_core::BaseHorizon horizon) : horizon_(horizon) {}

    [[nodiscard]] MapResult<> add(traffic_planning_core::PlanningEnvironment prepared);
    [[nodiscard]] MapPlanningContext* find(std::string_view map_id);
    void default_horizon(traffic_planning_core::BaseHorizon horizon) { horizon_ = horizon; }
    [[nodiscard]] bool remove_empty(std::string_view map_id);

private:
    std::optional<traffic_planning_core::BaseHorizon> horizon_;
    std::map<std::string, std::unique_ptr<MapPlanningContext>, std::less<>> maps_;
};

} // namespace fleet_control::planning
