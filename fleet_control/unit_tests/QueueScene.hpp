#pragma once

#include "traffic/QueueRoute.hpp"
#include "traffic/TrafficPassages.hpp"
#include "unit_tests/ReplayScene.hpp"

#include <filesystem>
#include <fstream>

namespace queue_test {
using namespace traffic;
using nlohmann::json;

inline const auto fixtures = std::filesystem::path(__FILE__).parent_path() / "fixtures";

struct Frame {
    Graph graph;
    DepartureOrder order{.map=graph.map_id, .version=graph.version, .checked_exits=true};
    std::vector<ProtectedRoute> held, paths, waiting;
    std::vector<TrafficOccupant> fleet;
    ProtectedRoute wanted;
    routing::Route via;
    DetourObservation motion;
    TrafficPassages claims;
    std::size_t free{};

    explicit Frame(std::size_t index, const json& data)
        : graph(replay::read_map(json::parse(std::ifstream(
              fixtures / data.at("mapFile").get<std::string>())).at("map"))) {
        const auto& row = data.at("samples").at(index);
        for (const auto& member : data.at("sequence"))
            order.sequence.push_back({member.at("robot"),member.at("key"),member.at("anchor"),member.at("edges")});
        order.revision = data.at("revision");
        row.at("held").get_to(held);
        row.at("paths").get_to(paths);
        row.at("occupants").get_to(fleet);
        const auto it = std::ranges::find(held, order.sequence.front().robot, &ProtectedRoute::robot);
        REQUIRE(it != held.end());
        motion = replay::read_motion(row, *it);
        REQUIRE(row.at("link").at("key") == it->key);
        REQUIRE(row.at("link").at("state") == "moving");
        REQUIRE(row.at("link").at("revision") == order.revision);
        REQUIRE(row.at("link").at("direction") == "other");
        free = row.at("link").at("free_edges");
        row.at("detour").at("nodes").get_to(via.nodes);
        row.at("detour").at("edges").get_to(via.edges);
        row.at("detour").at("seconds").get_to(via.seconds);
        for (const auto& path : paths) {
            const auto found = std::ranges::find(held, path.robot, &ProtectedRoute::robot);
            REQUIRE(found != held.end());
            const auto& base = *found;
            if (path.robot == row.at("self").get<std::string>()) wanted = path;
            if (path.reached == base.edges.size()) waiting.push_back(path);
            for (auto i = path.reached; i < path.nodes.size(); ++i)
                claims.add(graph.map_id, graph.nodes.at(path.nodes[i]).id, path.robot,
                    i < base.nodes.size() ? TrafficPassages::Part::Retained : TrafficPassages::Part::UnreleasedTail);
        }
    }

    bool can_hold(std::size_t offset) const {
        return claims.can_wait(graph.map_id, graph.nodes.at(wanted.nodes.at(wanted.reached + offset)).id, wanted.robot);
    }

    auto compare() const {
        const GrantWindow window{graph, 1.};
        return QueueRoute{graph,window,fleet,held,order,motion,waiting}.compare(
            wanted, via, free, [&](auto i) { return can_hold(i); });
    }
};
} // namespace queue_test
