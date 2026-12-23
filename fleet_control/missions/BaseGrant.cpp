#include "missions/BaseGrant.hpp"

#include <stdexcept>
#include <utility>

namespace traffic {

fms::v1::RouteNode route_node(const Graph& graph, std::uint32_t index, bool goal) {
    const auto& node = graph.nodes[index];
    fms::v1::RouteNode result;
    result.set_node_id(node.id);
    result.set_x(node.x);
    result.set_y(node.y);
    result.set_map_id(graph.map_id);
    if (goal && node.theta) result.set_theta(*node.theta);
    return result;
}

fms::v1::RouteEdge route_edge(const GraphEdge& edge) {
    fms::v1::RouteEdge result;
    result.set_edge_id(edge.id);
    if (edge.max_speed) result.set_maximum_speed(*edge.max_speed);
    return result;
}

BaseGrant BaseGrant::extend(const std::string& mission, std::size_t step, const Progress& previous,
                            ProtectedRoute route) {
    auto request = ExtensionCommand::prepare(mission, step, previous, route.nodes.size());
    return {std::move(request), std::move(route), {}};
}

std::optional<BaseGrant> BaseGrant::detour(const std::string& mission, std::size_t step,
        const Progress& previous, const Graph& graph, ProtectedRoute base,
        const routing::Route& path, std::size_t edges) {
    // Первую точку объезда робот уже получил в предыдущей base.
    if (!edges || edges > path.edges.size() || path.nodes.size() != path.edges.size() + 1 ||
        base.nodes.empty() || base.nodes.back() != path.nodes.front() ||
        base.map != graph.map_id || base.version != graph.version) return {};

    const auto anchor = base.nodes.size() - 1;
    auto request = ExtensionCommand::prepare(mission, step, previous, base.nodes.size() + edges);
    auto* tail = request.mutable_replace_tail();
    tail->set_from_index(static_cast<std::uint32_t>(anchor));
    for (std::size_t i = 0; i < path.edges.size(); ++i) {
        const auto node = path.nodes[i + 1];
        const auto edge = path.edges[i];
        if (node >= graph.nodes.size() || edge >= graph.edges.size() ||
            graph.edges[edge].from != path.nodes[i] || graph.edges[edge].to != node) return {};
        *tail->add_nodes() = route_node(graph, node, i + 1 == path.edges.size());
        *tail->add_edges() = route_edge(graph.edges[edge]);
    }

    // В резерв входит только разрешённая часть нового пути.
    base.nodes.insert(base.nodes.end(), path.nodes.begin() + 1, path.nodes.begin() + 1 + edges);
    base.edges.insert(base.edges.end(), path.edges.begin(), path.edges.begin() + edges);
    return BaseGrant{std::move(request), std::move(base), {}};
}

void BaseGrant::limit(std::size_t nodes) {
    if (!nodes || nodes > route.nodes.size() || nodes - 1 > route.edges.size() ||
        nodes > request.released_nodes()) throw std::logic_error("invalid base limit");
    route.nodes.resize(nodes);
    route.edges.resize(nodes - 1);
    request.set_released_nodes(static_cast<std::uint32_t>(nodes));
}

} // namespace traffic
