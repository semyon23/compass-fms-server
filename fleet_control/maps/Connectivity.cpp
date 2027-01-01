#include "maps/Connectivity.hpp"

#include "maps/DraftMap.hpp"
#include "traffic_planning_core/model/TransportNetwork.hpp"

#include <boost/graph/adjacency_list.hpp>
#include <boost/graph/strong_components.hpp>
#include <boost/property_map/property_map.hpp>

#include <algorithm>
#include <format>
#include <map>

namespace fleet_control::planning::environment {
namespace {

std::string first_ids(const std::vector<std::string>& ids) {
    std::string text;
    for (std::size_t i = 0; i < ids.size() && i < 5; ++i) {
        text += (i ? ", " : "") + ids[i];
    }
    return ids.size() > 5 ? text + ", …" : text;
}

// Слабой связности сети недостаточно. В основной части склада нужен и обратный путь.
class Connectivity {
    using Roads = boost::adjacency_list<boost::vecS, boost::vecS, boost::directedS>;
    Roads roads_;
    std::map<std::string, std::size_t> indices_;
    std::map<std::string, std::vector<std::string>> approaches_;

public:
    void node(const std::string& id) { indices_.emplace(id, boost::add_vertex(roads_)); }

    void edge(const std::string& from, const std::string& to) {
        boost::add_edge(indices_.at(from), indices_.at(to), roads_);
    }

    void station(const std::string& id, const std::vector<std::string>& nodes) {
        if (!nodes.empty()) approaches_.emplace(id, nodes);
    }

    std::vector<std::string> warnings() const {
        if (indices_.empty()) return {};
        std::vector<std::size_t> group(indices_.size());
        const auto count = boost::strong_components(roads_,
            boost::make_iterator_property_map(group.begin(), get(boost::vertex_index, roads_)));
        std::vector<std::size_t> sizes(count);
        for (auto index : group) ++sizes[index];
        const auto main = static_cast<std::size_t>(std::ranges::max_element(sizes) - sizes.begin());
        std::vector<std::string> isolated;
        for (const auto& [id, index] : indices_) {
            if (group[index] != main) isolated.push_back(id);
        }
        std::vector<std::string> result;
        if (!isolated.empty()) {
            result.push_back(std::format(
                "{} nodes are not connected both ways with the rest of the map, robots can get stuck there "
                "or cannot reach them: {}", isolated.size(), first_ids(isolated)));
        }
        for (const auto& [id, nodes] : approaches_) {
            const bool connected = std::ranges::any_of(nodes, [&](const auto& node) {
                const auto it = indices_.find(node);
                return it != indices_.end() && group[it->second] == main;
            });
            if (!connected)
                result.push_back(std::format("station {} cannot be reached from the main part of the map", id));
        }
        return result;
    }
};

} // namespace

std::vector<std::string> connectivity_warnings(const traffic_planning_core::TransportNetwork& network) {
    Connectivity check;
    for (const auto& [id, node] : network.nodes) {
        if (!node.neighbours.empty()) check.node(id);
    }
    for (const auto& [id, road] : network.edges) {
        if (road.edge.max_speed == 0. || road.zone_speed_limit == 0.) continue;
        check.edge(road.edge.from, road.edge.to);
    }
    for (const auto& [id, station] : network.stations) {
        if (!network.nodes.contains(id)) check.station(id, station.approaches);
    }
    return check.warnings();
}

std::vector<std::string> draft_warnings(const DraftMap& graph) {
    Connectivity check;
    for (const auto& node : graph.nodes) {
        if (node.has_edges) check.node(node.id);
        else if (node.station) {
            std::vector<std::string> approaches;
            for (const auto index : node.interaction_nodes) approaches.push_back(graph.nodes.at(index).id);
            check.station(node.id, approaches);
        }
    }
    for (const auto& road : graph.edges) {
        if (road.max_speed != 0.) check.edge(graph.nodes.at(road.from).id, graph.nodes.at(road.to).id);
    }
    return check.warnings();
}

} // namespace fleet_control::planning::environment
