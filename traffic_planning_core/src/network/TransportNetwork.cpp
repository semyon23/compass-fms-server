#include "traffic_planning_core/model/TransportNetwork.hpp"

namespace traffic_planning_core {

bool NetworkNode::allows_stop() const {
    return point.rules.usage != NodeUsage::Transit && point.rules.stop != Permission::Forbidden;
}

bool NetworkNode::allows_destination() const {
    return allows_stop() && point.rules.destination != Permission::Forbidden;
}

bool NetworkNode::allows_rotation() const {
    return allows_stop() && point.rules.rotation != Permission::Forbidden;
}

std::vector<std::string> TransportNetwork::destinations(std::string_view id) const {
    if (const auto node = nodes.find(id); node != nodes.end()) {
        if (node->second.allows_destination()) return {node->first};
        return {};
    }

    std::vector<std::string> result;
    const auto station = stations.find(id);
    if (station == stations.end()) return result;
    for (const auto& approach : station->second.approaches) {
        if (nodes.at(approach).allows_destination()) result.push_back(approach);
    }
    return result;
}

} // namespace traffic_planning_core
