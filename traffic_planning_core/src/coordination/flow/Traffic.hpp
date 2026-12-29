#pragma once

#include "coordination/flow/SectionGeometry.hpp"
#include "reservations/Resources.hpp"
#include "traffic_planning_core/PlanningResult.hpp"

#include <set>

namespace traffic_planning_core::flow {

struct Participant {
    const ExecutionState& execution;
    const MotionAssessment& report;
    const RobotReservations& records;
    const MovementRequest* movement{};
    const RouteEstimate* proposal{};

    bool pending() const;
    bool ready() const;
    bool follows_route(std::size_t edge) const;
    bool scheduled_wait(std::size_t edge) const;
    MissionPriority priority() const;
};

struct Demand {
    CorridorEntry entry;
    bool forward;
    Milliseconds since;
    MissionPriority priority;
};

struct Section {
    SectionGeometry geometry;
    std::map<std::string, bool> rights{};
    std::set<std::string> lateral{}; // Занята точка слияния, направление ещё не выдано.
    std::map<std::string, Projection> positions{};
    std::vector<Demand> demands{};
    bool inconsistent{};
};

class Traffic {
public:
    Traffic(const PlanningRequest& request, const PlanningResult& result);
    SectionUse use(const std::string& edge) const;
    double additional_gap(double minimum, const std::string& first, const std::string& second) const;
    const TrafficSection& definition(std::size_t index) const;

    const PlanningRequest& request;
    const ReservationTable& live;
    std::map<std::string, Participant, std::less<>> robots;
    std::vector<Section> sections;
    std::map<std::string, std::vector<std::size_t>> junctions;
    FlowReview review;

private:
    reservations::Resources resources_;
    std::map<std::string, double> clearance_;
    void build_sections();
    void collect_participants(const PlanningResult& result);
    std::optional<SectionUse> return_at_tip(const std::string& id) const;
    void collect_rights(const std::string& id, const ReservationSpace& space, bool occupied);
    void retain_tail(const std::string& id, const OccupiedArea& area);
    void collect_demand(const Participant& robot, std::size_t edge);
};

void decide_direction(Traffic& traffic, std::size_t index);

} // namespace traffic_planning_core::flow
