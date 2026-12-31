#pragma once

#include "planning/PlanningCoordinator.hpp"
#include "planning/snapshots/BuildSnapshots.hpp"

#include <map>
#include <memory>
#include <string_view>
#include <utility>
#include <variant>

namespace fleet_control::planning {

enum class MapFailure {
    InvalidEnvironment, DuplicateMap, WrongMap, OutdatedEnvironment, NoReplacement,
    Running, OutdatedResult, InvalidTime, SequenceExhausted, UnknownRobot, UnverifiedRobot,
    WrongExecution, PendingCommand, PendingLoad, UnconfirmedStop, UnconfirmedLoad, AwaitingLoadState,
    IncompatibleRoute, UnverifiedProtection, ConflictingProtection
};

struct PlanningFailure {
    std::variant<MapFailure, snapshots::Issue, traffic_planning_core::PlanningError> reason;
    std::string robot_id{};
};

template<class T = void>
using MapResult = std::expected<T, PlanningFailure>;

class MapReview {
    friend struct MapCalculation;
    friend class MapPlanningContext;
    using Outcome = MapResult<std::shared_ptr<const traffic_planning_core::PlanningState>>;

    MapReview(traffic_planning_core::SnapshotId id, Outcome result, snapshots::Milliseconds deadline = {})
        : source(std::move(id)), outcome(std::move(result)), review_at(deadline) {}

    traffic_planning_core::SnapshotId source;
    Outcome outcome;
    snapshots::Milliseconds review_at;
};

// Рабочему потоку нужны только неизменяемые данные одного прохода.
struct MapCalculation {
    MapCalculation(const MapCalculation&) = delete;
    MapCalculation(MapCalculation&&) = default;

    std::shared_ptr<const traffic_planning_core::PlanningEnvironment> environment;
    std::shared_ptr<const traffic_planning_core::PlanningState> prior;
    snapshots::PlanningSnapshots inputs;
    // Только для смены версии. Старая защита нужна для сверки после пересчёта.
    std::shared_ptr<const traffic_planning_core::PlanningState> previous_version{};

    [[nodiscard]] const traffic_planning_core::SnapshotId& id() const { return inputs.traffic.id; }
    [[nodiscard]] MapReview assess(const traffic_planning_core::GroupSearchOptions& search) const;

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
    [[nodiscard]] const auto& state() const { return *state_; }
    [[nodiscard]] bool running() const { return static_cast<bool>(running_); }
    [[nodiscard]] bool has_replacement() const { return static_cast<bool>(replacement_); }
    [[nodiscard]] bool needs_review() const { return dirty_; }
    [[nodiscard]] auto review_at() const { return review_at_; }
    [[nodiscard]] bool current(const traffic_planning_core::SnapshotId& source) const;

    [[nodiscard]] const snapshots::Observation* observation(const std::string& robot_id) const;
    [[nodiscard]] MapResult<snapshots::Change> observe(snapshots::LiveState state, snapshots::ClockSample now,
                                                        snapshots::Milliseconds timeout);
    [[nodiscard]] MapResult<> set_access(const std::string& robot_id, snapshots::AssignmentAccess access,
                                         std::optional<std::string> station_id = {});
    void set_queue(snapshots::MissionQueue queue);
    [[nodiscard]] MapResult<> record_move(snapshots::ConfirmedMove move);
    [[nodiscard]] MapResult<> confirm_stop(const traffic_planning_core::ExecutionId& execution);
    [[nodiscard]] MapResult<> begin_load_change(const std::string& robot_id, LoadChange change);
    [[nodiscard]] MapResult<> confirm_load_change(const std::string& robot_id, std::string_view operation_id,
                                                  std::uint64_t observation_sequence);

    [[nodiscard]] MapResult<> stage(traffic_planning_core::PlanningEnvironment prepared);
    [[nodiscard]] bool discard_replacement(const traffic_planning_core::EnvironmentId& candidate);
    [[nodiscard]] MapResult<Calculation> begin(snapshots::SnapshotContext settings);
    [[nodiscard]] MapResult<Calculation> begin_replacement(snapshots::SnapshotContext settings);
    [[nodiscard]] MapResult<> finish(MapReview review, snapshots::Milliseconds now);
    [[nodiscard]] bool abandon(const traffic_planning_core::SnapshotId& source);

private:
    friend class PlanningRegistry;
    explicit MapPlanningContext(traffic_planning_core::PlanningEnvironment prepared);

    struct LoadHold {
        std::string operation_id;
        std::uint64_t started_after;
        std::vector<traffic_planning_core::LoadFootprint> previous;
        std::vector<traffic_planning_core::LoadFootprint> expected;
        std::optional<double> speed_limit_mps;
    };
    struct Robot {
        snapshots::ObservationHistory history;
        snapshots::AssignmentAccess access{};
        std::optional<std::string> station_id{};
        std::optional<snapshots::ConfirmedMove> move{};
        std::optional<traffic_planning_core::ExecutionId> retired{};
        std::optional<LoadHold> load{};
        std::optional<std::uint64_t> load_changed_at{};
        std::uint64_t move_sequence{};
        bool verified{};

        [[nodiscard]] snapshots::RobotFrame frame() const;
        [[nodiscard]] bool awaiting_load_state(const traffic_planning_core::PlanningState& state) const;
    };

    using Environment = std::shared_ptr<const traffic_planning_core::PlanningEnvironment>;
    Environment environment_;
    Environment replacement_;
    std::shared_ptr<const traffic_planning_core::PlanningState> state_;
    std::map<std::string, Robot> robots_;
    snapshots::MissionQueue queue_;
    std::uint64_t sequence_{};
    std::optional<snapshots::Milliseconds> review_at_;
    Calculation running_;
    bool dirty_{true};

    [[nodiscard]] MapResult<Calculation> start(const Environment& target, snapshots::SnapshotContext settings);
    [[nodiscard]] MapResult<Robot*> verified_robot(const std::string& id);
};

class PlanningRegistry {
public:
    [[nodiscard]] MapResult<> add(traffic_planning_core::PlanningEnvironment prepared);
    [[nodiscard]] MapPlanningContext* find(std::string_view map_id);

private:
    std::map<std::string, std::unique_ptr<MapPlanningContext>, std::less<>> maps_;
};

} // namespace fleet_control::planning
