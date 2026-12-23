#pragma once

#include "ReplayScene.hpp"
#include "traffic/LinkedPassages.hpp"
#include <algorithm>

namespace traffic::replay {
struct LinkedFrame {
    std::vector<ProtectedRoute> plans, bases;
    std::map<std::string, std::vector<std::uint32_t>> next;
    std::vector<TrafficOccupant> fleet;

    LinkedFrame(const Graph& graph, const json& frame) {
        frame.at("occupants").get_to(fleet);
        for (const auto& intent : frame.at("future"))
            next[intent.at("robot").get<std::string>()].push_back(
                graph.edge_index.at(intent.at("edge").get<std::string>()));
        for (const auto& row : frame.at("routes")) {
            auto& p = plans.emplace_back();
            p.map = graph.map_id;
            p.version = graph.version;
            row.at("robot").get_to(p.robot);
            row.at("key").get_to(p.key);
            row.at("reached").get_to(p.reached);
            for (const auto& name : row.at("nodes")) {
                const auto node = graph.node_index.at(name.get<std::string>());
                if (!p.nodes.empty()) {
                    const auto edge = std::ranges::find_if(graph.edges, [&](const GraphEdge& e) {
                        return e.from == p.nodes.back() && e.to == node;
                    });
                    REQUIRE(edge != graph.edges.end());
                    p.edges.push_back(edge - graph.edges.begin());
                }
                p.nodes.push_back(node);
            }
            const auto count = row.at("base_nodes").get<std::size_t>();
            REQUIRE(count > p.reached);
            REQUIRE(count <= p.nodes.size());
            auto& base = bases.emplace_back(p);
            row.at("parked").get_to(base.terminal_parking);
            base.nodes.resize(count);
            base.edges.resize(count - 1);
        }
    }

    std::vector<PassageRoute> routes() {
        std::vector<PassageRoute> routes;
        for (std::size_t i = 0; i < plans.size(); ++i)
            routes.push_back({bases[i], plans[i], next[plans[i].robot]});
        return routes;
    }
};
} // namespace traffic::replay
