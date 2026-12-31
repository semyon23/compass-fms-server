#pragma once

#include "traffic_planning_core/PlanningRequest.hpp"
#include "traffic_planning_core/PlanningResult.hpp"

#include <expected>
#include <functional>
#include <memory>
#include <span>

namespace traffic_planning_core {

enum class ProbeMode { LowerBound, WithTraffic };

struct RouteProbe {
    std::string request_id;
    std::string robot_id;
    std::string target_id;
    std::string arrival_node_id;
    bool operator==(const RouteProbe&) const = default;
};

struct Approach {
    Milliseconds time{}; // От момента снимка до прибытия, включая ожидание.
    std::optional<double> distance_m{}; // Только у проверенного маршрута.
};

struct ProbeResult {
    RouteProbe probe;
    std::expected<Approach, PlanningError> outcome;
};

struct RouteBatch {
    SnapshotId source;
    std::vector<ProbeResult> results{}; // Завершённая часть в порядке запроса.
    std::size_t reverse_searches{};
    std::size_t timed_searches{};
    bool interrupted{};
};

// Один рабочий поток, один снимок. Пробы не меняют права и не мешают друг другу.
class RouteEvaluation {
public:
    RouteEvaluation(RouteEvaluation&&) noexcept;
    ~RouteEvaluation();

    [[nodiscard]] RouteBatch evaluate_routes(ProbeMode mode, std::span<const RouteProbe> probes,
                                              const std::function<bool()>& expired = {});

private:
    friend class TrafficPlanner;
    struct Data;
    explicit RouteEvaluation(std::unique_ptr<Data> data);
    std::unique_ptr<Data> data_;
};

} // namespace traffic_planning_core
