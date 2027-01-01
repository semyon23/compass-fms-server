#pragma once

#include "planning/metrics/Timeline.hpp"

#include <nlohmann/json.hpp>

namespace fleet_control::planning::api {

struct MetricsQuery {
    std::optional<snapshots::WallTime> from{};
    std::optional<snapshots::WallTime> to{};
    std::optional<std::uint64_t> cycle{};
};

[[nodiscard]] std::optional<MetricsQuery> metrics_query(const std::optional<std::string>& from,
    const std::optional<std::string>& to, const std::optional<std::string>& cycle);

[[nodiscard]] nlohmann::json planning_metrics(const metrics::Timeline& timeline,
    const traffic_planning_core::EnvironmentId& map, const MetricsQuery& query, snapshots::WallTime now);

} // namespace fleet_control::planning::api
