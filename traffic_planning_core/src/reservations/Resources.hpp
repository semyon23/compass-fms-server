#pragma once

#include "traffic_planning_core/PlanningRequest.hpp"

namespace traffic_planning_core::reservations {

bool valid_station(const TransportNetwork& graph, const std::string& station, const std::string& node);

class Resources {
public:
    Resources(const TransportNetwork& graph, const PlanningSnapshot& snapshot);
    SectionUse section(const NetworkEdge& edge) const;
    void refresh(ReservationSpace& space) const;
    void protect_overhangs(ReservationTable& table) const;
    ReservationSpace node(const std::string& id, std::size_t visit, const OccupiedArea& area) const;
    ReservationSpace lane(const NetworkEdge& edge, std::size_t visit, const OccupiedArea& area) const;

    ReservationSpace node(const ExecutionState& execution, std::size_t visit, const OccupiedArea& area) const;
    ReservationSpace lane(const ExecutionState& execution, std::size_t edge, const OccupiedArea& area) const;
    ReservationSpace current(const ExecutionState& execution, const MotionObservation& sample,
                             const OccupiedArea& area) const;
    ReservationSpace stationary(const RobotState& robot, const OccupiedArea& area) const;

private:
    void add_lane(ReservationSpace& space, const NetworkEdge& edge) const;
    void add_node(ReservationSpace& space, const ExecutionState& execution, std::size_t visit) const;
    const TransportNetwork& graph_;
    const PlanningSnapshot& snapshot_;
    std::vector<std::optional<SectionUse>> sections_;
};

struct BatchConflict {
    std::size_t index;
    ReservationConflict conflict;
};

std::optional<BatchConflict> first_conflict(const ReservationTable& live, std::span<const SpaceRequest> requests);

enum class Relation { Separate, Shared, Opposing, Exclusive, Following };
Relation relation(const ResourceUse& a, const ResourceUse& b);
bool intersects(const ReservationSpace& a, const ReservationSpace& b);
bool spacing_only(const ReservationSpace& a, const ReservationSpace& b);

} // namespace traffic_planning_core::reservations
