#pragma once

#include "assignment/PlanningAssignments.hpp"
#include "assignment/ServiceStatus.hpp"

#include <functional>
#include <utility>

namespace fleet_control::planning::service {

struct StopCharging {
    std::string robot;
    std::string mission;
    snapshots::Session session;
    std::uint64_t observation;
};

// Один объект на карту, все методы вызываются в цикле Control.
// Только Search уходит на рабочий поток. Резерв не является разрешением на движение.
class ServiceSchedule {
public:
    using Registration = std::function<std::string(const std::string&)>;
    ServiceSchedule() = default;
    explicit ServiceSchedule(Registration registration) : registration_(std::move(registration)) {}

    [[nodiscard]] Board status(const MapPlanningContext& map, const MissionCatalog& catalog,
                               snapshots::ClockSample now) const;
    [[nodiscard]] bool has_claims() const { return !reservations_.empty() || !occupied_.empty(); }
    void stop_result(const StopCharging& stop, StopOutcome outcome);
    void configure(const compass_config::Automation& settings, std::uint64_t revision);
    [[nodiscard]] MapResult<bool> restore(MapPlanningContext& map, snapshots::SnapshotContext context,
                                          const MissionCatalog& catalog);
    [[nodiscard]] MapResult<Search> prepare(MapPlanningContext& map, snapshots::SnapshotContext context,
                                             const requirements::Stations& rules, const MissionCatalog& catalog);
    [[nodiscard]] MapResult<std::vector<Mission>> reserve(const MapPlanningContext& map, const MissionCatalog& catalog,
                                                          const Search& search, const Result& result,
                                                          snapshots::ClockSample now);
    [[nodiscard]] assignment::ServiceGate gate(const MapPlanningContext& map, const MissionCatalog& catalog,
                                                requirements::Stations rules, runtime::Clock clock) const;
    // Только после однозначного отказа создания. При неизвестном результате место остаётся закреплено.
    void creation_failed(const Mission& job);
    // Вызывается до публикации локальной отмены в том же проходе, без co_await.
    [[nodiscard]] bool withdraw(MapPlanningContext& map, Mission& job, snapshots::ClockSample now);
    [[nodiscard]] std::vector<StopCharging> reconcile(const MapPlanningContext& map, const MissionCatalog& catalog,
                                                       snapshots::ClockSample now);

private:
    struct Reservation {
        Mission job;
        Space space;
        snapshots::Session session;
        traffic_planning_core::EnvironmentId environment;
        traffic_planning_core::GeometryState geometry;
        std::string origin;
        snapshots::Milliseconds timeout;
        snapshots::Milliseconds idle_since;
        std::uint64_t observation;
        StopOutcome stop{};
        bool seen_in_catalog{};
        bool charging_job_started{};
        bool charging_observed{};
    };

    struct Occupied {
        Space place;
        snapshots::Milliseconds timeout;
        std::uint64_t observation;
        std::uint64_t map_version;
        Mission job;
        bool charging_observed;
        StopOutcome stop;
    };

    struct Evaluation {
        std::uint64_t inputs;
        std::uint64_t catalog;
        snapshots::ClockSample at;
        snapshots::Milliseconds timeout;
        bool partial;
        std::map<std::string, ServiceWait> waiting;
        std::vector<mission_planning_core::Candidate> evaluated;
    };
    void remember_evaluation(const Input& input, const Result& result);
    [[nodiscard]] bool same_registration(const Mission& job) const;
    Registration registration_;
    std::optional<Evaluation> evaluation_;
    [[nodiscard]] bool allowed(const MapPlanningContext& map, const Mission& job, const MissionCatalog& catalog,
                               const requirements::Stations& rules, snapshots::ClockSample now) const;

    Policy policy_;
    IdleTimes idle_;
    std::uint64_t revision_{};
    std::map<std::string, Reservation> reservations_;
    std::map<std::string, Occupied> occupied_;
};

} // namespace fleet_control::planning::service
