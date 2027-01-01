#pragma once

#include "planning/snapshots/BuildSnapshots.hpp"
#include "mission_planning_core/MissionPlanner.hpp"
#include "traffic_planning_core/PlanningResult.hpp"

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>
#include <functional>
#include <memory>
#include <utility>
#include <variant>

namespace fleet_control::planning {

struct MapCalculation;
class MapPlanningContext;
class PlanningCoordinator;

namespace assignment {

struct Policy {
    snapshots::Milliseconds approach_window{}; // Горизонт движения задаёт вызывающая сторона.
    snapshots::Milliseconds time_limit{50};
    std::size_t protection_after_skips{2};
    snapshots::Milliseconds protection_after_wait{std::chrono::seconds{60}};
    bool operator==(const Policy&) const = default;
};

struct Metrics {
    std::size_t selections{};
    std::size_t initial_estimates{};
    std::size_t reverse_searches{};
    std::size_t timed_searches{};
    std::size_t reused_estimates{};
    std::chrono::steady_clock::duration elapsed{};
};

struct Progress {
    std::vector<mission_planning_core::PairEstimate> estimates;
    mission_planning_core::AssignmentCheckpoint checkpoint;
};

class Task {
    friend class planning::MapPlanningContext;
    friend class planning::PlanningCoordinator;
    Task(std::shared_ptr<const MapCalculation> source, snapshots::SnapshotContext context, Policy policy,
         Progress previous = {})
        : source_(std::move(source)), context_(std::move(context)), policy_(policy), previous_(std::move(previous)) {}

    std::shared_ptr<const MapCalculation> source_;
    snapshots::SnapshotContext context_;
    Policy policy_;
    Progress previous_;

public:
    [[nodiscard]] const traffic_planning_core::SnapshotId& id() const;
};

using Work = std::shared_ptr<const Task>;
using Clock = std::function<std::chrono::steady_clock::time_point()>;
using Failure = std::variant<mission_planning_core::PlanningError, traffic_planning_core::PlanningError>;
using Selection = std::expected<mission_planning_core::AssignmentResult, Failure>;

class Review {
    friend class planning::MapPlanningContext;
    friend class planning::PlanningCoordinator;
    explicit Review(Work work) : work_(std::move(work)) {}

    Work work_;
    Selection selection_;
    Metrics metrics_;
    std::vector<mission_planning_core::PairEstimate> estimates_;

public:
    [[nodiscard]] const Selection& selection() const & { return selection_; }
    const Selection& selection() const && = delete;
    [[nodiscard]] Metrics metrics() const { return metrics_; }
};

struct Step {
    std::size_t index{};
    std::uint32_t attempt{1};
    std::string arrival{}; // Для первого шага подъезд фиксирует исходное назначение.

    [[nodiscard]] std::string id() const;
    [[nodiscard]] std::string order(const std::string& mission) const;
    bool operator==(const Step&) const = default;
};

struct Binding {
    traffic_planning_core::SnapshotId source;
    mission_planning_core::MissionRequest mission;
    mission_planning_core::Assignment assignment;
    snapshots::Milliseconds approach_window{};
    Step step{};

    [[nodiscard]] std::optional<mission_planning_core::Candidate> destination() const;
    [[nodiscard]] bool matches(const snapshots::ConfirmedMove& move) const;
    [[nodiscard]] bool follows(const Binding& prior, const snapshots::ConfirmedMove& before,
                               const snapshots::ConfirmedMove& after) const;
    [[nodiscard]] std::size_t visit_index() const;
    [[nodiscard]] bool expects_pick() const;
    [[nodiscard]] bool cargo_confirmed(const snapshots::LiveState& state, bool completed = false) const;
};

struct Applied {
    traffic_planning_core::SnapshotId source;
    std::vector<Binding> bindings;
    mission_planning_core::QueueReview queue;
    std::vector<mission_planning_core::WaitingMission> waiting{};
    std::vector<mission_planning_core::CandidateExclusion> exclusions{};
    std::vector<mission_planning_core::PairEstimate> estimates{};
    std::vector<mission_planning_core::QueueEntry> ranking{};
    std::int64_t evaluated_at_ms{};
    bool partial{};
    std::vector<mission_planning_core::MissingLoadMass> missing_masses{};
};

// Синхронно у владельца карты после проверки всех пар. Обработчик не попадает в рабочий поток.
using Confirm = std::function<bool(const Applied&, snapshots::ClockSample)>;
enum class MoveKind { Start, Continue };
using MayMove = std::function<bool(const Binding&, MoveKind)>;

} // namespace assignment
} // namespace fleet_control::planning
