#pragma once

#include "routing/RouteSearch.hpp"
#include "reservations/Protection.hpp"
#include "traffic_planning_core/RouteEvaluation.hpp"

namespace traffic_planning_core::routing {

struct ProbeInput {
    const PlanningRequest& request;
    const ReservationTable& table;
    std::span<const reservations::Estimate> estimates;
    const RobotState& robot;
    const GeometryProfile* profile;
    const std::function<bool()>& expired;
};

class ApproachSearch {
public:
    explicit ApproachSearch(RoutingWindow window) : window_(std::move(window)) {}

    [[nodiscard]] std::expected<Approach, PlanningError>
    evaluate(const ProbeInput& input, ProbeMode mode, const RouteProbe& probe, RouteBatch& batch);

private:
    RoutingWindow window_;
    // Обратный обход учитывает только сеть и скорость. Габариты проверяет SIPP для каждой пробы.
    using Key = std::pair<std::string, double>;
    std::map<Key, Distances> bounds_;

    [[nodiscard]] std::expected<const Distances*, PlanningError>
    bounds(const ProbeInput& input, const RouteProbe& probe, RouteBatch& batch);
};

} // namespace traffic_planning_core::routing
