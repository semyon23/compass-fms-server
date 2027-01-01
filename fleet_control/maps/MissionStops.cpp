#include "maps/MissionStops.hpp"
#include "traffic_planning_core/model/TransportNetwork.hpp"

#include <algorithm>
#include <set>
#include <utility>
#include <vector>

namespace {

using traffic_planning_core::TransportNetwork;

enum class Direction { Forward, Backward };

std::set<std::string> reachable(const TransportNetwork& network, std::vector<std::string> pending,
                                Direction direction) {
    std::set<std::string> visited(pending.begin(), pending.end());
    while (!pending.empty()) {
        auto node = std::move(pending.back());
        pending.pop_back();
        const auto& current = network.nodes.at(node);
        for (const auto& id : direction == Direction::Forward ? current.outgoing : current.incoming) {
            const auto& road = network.edges.at(id);
            if (road.zone_speed_limit == 0. || road.edge.max_speed == 0.) continue;
            const auto& next = direction == Direction::Forward ? road.edge.to : road.edge.from;
            if (visited.insert(next).second) pending.push_back(next);
        }
    }
    return visited;
}

} // namespace

std::expected<StopArrivals, StopIssue>
mission_arrivals(const TransportNetwork& network, std::span<const std::string> stops) {
    StopArrivals result;
    for (std::size_t i = 0; i < stops.size(); ++i) {
        const auto& id = stops[i];
        if (!network.nodes.contains(id) && !network.stations.contains(id))
            return std::unexpected(StopIssue{StopIssue::Reason::UnknownNode, i});
        auto arrivals = network.destinations(id);
        if (arrivals.empty()) return std::unexpected(StopIssue{StopIssue::Reason::InvalidStop, i});
        if (i != 0) {
            // Следующий шаг может начаться только на достижимом подъезде предыдущей станции.
            const auto seen = reachable(network, result.back(), Direction::Forward);
            std::erase_if(arrivals, [&](const auto& node) { return !seen.contains(node); });
            if (arrivals.empty()) return std::unexpected(StopIssue{StopIssue::Reason::Disconnected, i});
        }
        result.push_back(std::move(arrivals));
    }
    for (std::size_t i = result.size(); i > 1; --i) {
        auto& previous = result[i - 2];
        if (previous.size() == 1) continue;
        const auto seen = reachable(network, result[i - 1], Direction::Backward);
        std::erase_if(previous, [&](const auto& node) { return !seen.contains(node); });
    }
    return result;
}

std::optional<StopIssue> check_stops(const TransportNetwork& network, std::span<const std::string> stops) {
    auto result = mission_arrivals(network, stops);
    if (!result) return result.error();
    return {};
}
