#pragma once

#include "assignment/PlanningAssignments.hpp"
#include "planning/service/Planning.hpp"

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
        bool stop_requested{};
        bool seen_in_catalog{};
        bool charging_job_started{};
        bool charging_observed{};
    };

    struct Occupied {
        Space place;
        snapshots::Milliseconds timeout;
        std::uint64_t observation;
        std::uint64_t map_version;
    };
    [[nodiscard]] bool allowed(const MapPlanningContext& map, const Mission& job, const MissionCatalog& catalog,
                               const requirements::Stations& rules, snapshots::ClockSample now) const;

    Policy policy_;
    IdleTimes idle_;
    std::uint64_t revision_{};
    std::map<std::string, Reservation> reservations_;
    std::map<std::string, Occupied> occupied_;
};

} // namespace fleet_control::planning::service
