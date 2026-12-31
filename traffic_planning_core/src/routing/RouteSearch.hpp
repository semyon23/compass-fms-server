#pragma once

#include "traffic_planning_core/PlanningResult.hpp"
#include "traffic_planning_core/model/TransportNetwork.hpp"
#include "traffic_planning_core/PlanningRequest.hpp"
#include "motion/MotionAssessment.hpp"

#include <expected>
#include <functional>
#include <span>
#include <utility>

namespace traffic_planning_core::routing {

using Distances = std::map<std::string, long double, std::less<>>;
using EdgeIds = std::vector<std::string>;

struct PathMetrics {
    long double length_m{};
    long double seconds{};
    long double penalty{};

    [[nodiscard]] long double cost() const { return seconds + penalty; }
};

struct Traversal {
    PathMetrics metrics;
    std::optional<RouteGeometry> geometry{};
    double heading_rad{};
};

enum class Objective { MapCost, EarliestArrival };

struct SearchSpace {
    const TransportNetwork& graph;
    double speed_limit_mps;
    std::set<std::string> goals;
    std::optional<Footprint> footprint{};
    std::optional<double> device_height_m{};
    double initial_heading_rad{};
    Objective objective{Objective::MapCost};
    double position_tolerance_m{};

    [[nodiscard]] std::expected<OccupiedArea, GeometryError> stop_area(const Node& node, double heading_rad) const;

    [[nodiscard]] std::expected<motion::Leg, PlanningError> leg(const NetworkEdge& edge, Pose start,
        std::optional<double> offset = {}) const;

    [[nodiscard]] std::optional<PathMetrics> measure(std::span<const std::string> edges,
                                                     std::span<const double> limits = {}) const;
    [[nodiscard]] std::optional<long double> cost(std::size_t transition) const;
    [[nodiscard]] std::expected<bool, PlanningError> can_finish(const NetworkNode& node, double heading_rad) const;
    [[nodiscard]] std::expected<Traversal, PlanningError> traverse(const std::string& start,
        std::span<const std::string> edges, double heading_rad) const;
};

std::expected<SearchSpace, PlanningError> robot_space(const TransportNetwork& graph,
    const RobotState& robot, const GeometryProfile* profile, double position_tolerance_m);
std::expected<void, PlanningError> set_goals(SearchSpace& space, const std::string& goal,
                                             const std::optional<std::string>& arrival_node = {});
std::expected<EdgeIds, PlanningError> forced_exit(const TransportNetwork& graph, const RobotState& robot);
double entry_heading(const TransportNetwork& graph, const Edge& edge);

class SearchBudget {
public:
    explicit SearchBudget(std::optional<std::size_t> limit, std::function<bool()> expired = {})
        : remaining_(limit), expired_(std::move(expired)) {}

    [[nodiscard]] bool expired() const { return expired_ && expired_(); }
    [[nodiscard]] bool consume() {
        if (expired()) return false;
        if (!remaining_) return true;
        if (*remaining_ == 0) return false;
        --*remaining_;
        return true;
    }

private:
    std::optional<std::size_t> remaining_;
    std::function<bool()> expired_;
};

std::expected<Distances, PlanningError> reverse_dijkstra(const SearchSpace& space, SearchBudget& budget);

std::expected<EdgeIds, PlanningError> a_star(const SearchSpace& space, const std::string& start,
                                            const Distances& lower_bounds, SearchBudget& budget,
                                            double start_heading_rad = 0, const std::string* incoming = nullptr);

} // namespace traffic_planning_core::routing
