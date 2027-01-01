#include "missions/RouteParts.hpp"

std::optional<RouteParts> split_route(std::span<const std::string> nodes, std::span<const std::string> edges,
                                      const fms::v1::MoveProgress& progress) {
    if (progress.total_nodes() != nodes.size() || progress.released_nodes() == 0) return {};
    return fleet_control::planning::movement::split(nodes, edges, progress.last_node_index(),
                                                    progress.released_nodes() - 1, progress.last_node_id());
}
