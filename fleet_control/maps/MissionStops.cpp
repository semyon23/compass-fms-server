#include "maps/MissionStops.hpp"
#include "traffic_planning_core/model/TransportNetwork.hpp"

#include <algorithm>
#include <set>
#include <utility>
#include <vector>

namespace {

using traffic_planning_core::TransportNetwork;

std::set<std::string> reachable(const TransportNetwork& network, std::vector<std::string> pending) {
    std::set<std::string> visited(pending.begin(), pending.end());
    while (!pending.empty()) {
        auto node = std::move(pending.back());
        pending.pop_back();
        for (const auto& id : network.nodes.at(node).outgoing) {
            const auto& road = network.edges.at(id);
            if (road.zone_speed_limit == 0. || road.edge.max_speed == 0.) continue;
            if (visited.insert(road.edge.to).second) pending.push_back(road.edge.to);
        }
    }
    return visited;
}

} // namespace

std::optional<StopIssue> check_stops(const TransportNetwork& network, std::span<const std::string> stops) {
    std::vector<std::string> previous;
    for (std::size_t i = 0; i < stops.size(); ++i) {
        const auto& id = stops[i];
        if (!network.nodes.contains(id) && !network.stations.contains(id))
            return StopIssue{StopIssue::Reason::UnknownNode, i};
        auto arrivals = network.destinations(id);
        if (arrivals.empty()) return StopIssue{StopIssue::Reason::InvalidStop, i};
        if (i != 0) {
            // Следующий шаг может начаться только на достижимом подъезде предыдущей станции.
            const auto seen = reachable(network, std::move(previous));
            std::erase_if(arrivals, [&](const auto& node) { return !seen.contains(node); });
            if (arrivals.empty()) return StopIssue{StopIssue::Reason::Disconnected, i};
        }
        previous = std::move(arrivals);
    }
    return {};
}
