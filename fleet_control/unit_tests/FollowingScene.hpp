#pragma once

#include "missions/following/FollowingQueue.hpp"
#include "unit_tests/ReplayScene.hpp"
#include "fms_types.pb.h"

#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <filesystem>
#include <fstream>
#include <google/protobuf/util/time_util.h>
#include <set>

namespace following_test {
using namespace traffic;
using namespace fms::v1;

// В кадре нет внутренних объектов MissionRunner. Для допуска сравнения нужны
// только факты о выезде и очереди. Наличие каждого решения проверяем отдельно.
struct Passage {
    bool first{};
    std::size_t edge_limit{};
    std::string lead_robot;
    GrantWindow::PassageEdges shared{};
    bool peer{}, joint{}, merge{}, order{}, retained_order{};
    std::optional<std::size_t> contested_edge;
    bool peer_stop{};
};

struct Scene {
    Graph graph{.map_id = "road", .version = 1};
    std::vector<TrafficOccupant> fleet;
    std::vector<ProtectedRoute> held;
    std::map<std::string, ProtectedRoute> paths;
    std::map<std::string, RobotStatus> robots;
    std::map<std::string, MoveProgress> moves;
    std::map<std::string, std::size_t> steps;
    std::set<std::string> sending;
    std::string instance = "stream";
    std::int64_t now = 100000;

    void observe(const ProtectedRoute& base, const ProtectedRoute& plan, bool driving) {
        const auto& id = base.robot;
        const auto node = graph.nodes.at(base.nodes.at(base.reached));
        paths[id] = plan;
        auto& s = robots[id];
        s.set_robot_id(id);
        s.set_mission_id(base.key.substr(0, base.key.find('/')));
        s.set_last_node_id(node.id);
        s.set_localized(true);
        s.mutable_pose()->set_map_id(graph.map_id);
        s.mutable_pose()->set_x(node.x);
        s.mutable_pose()->set_y(node.y);
        s.set_connection(CONNECTION_STATE_ONLINE);
        s.set_driving(driving);
        s.set_operating_mode(OPERATING_MODE_AUTOMATIC);
        s.mutable_safety()->set_emergency_stop(EMERGENCY_STOP_NONE);
        *s.mutable_last_state_at() = google::protobuf::util::TimeUtil::MillisecondsToTimestamp(now);
        s.mutable_observed_order()->set_node_sequence(2 * base.reached);
        s.mutable_observed_order()->set_order_id(s.mission_id() + "-s0");
        auto& p = moves[id];
        p.set_last_node_id(node.id);
        p.set_last_node_index(base.reached);
        p.set_released_nodes(base.nodes.size());
        p.set_total_nodes(plan.nodes.size());
        p.set_waiting_for_release(!driving && base.nodes.size() < plan.nodes.size());
    }

    auto inspect(const ProtectedRoute& wanted) {
        const auto read = [&](const TrafficOccupant& owner, const ProtectedRoute* base) {
            const auto& s = robots.at(owner.robot);
            FollowingQueue::Peer peer{&s};
            if (base) {
                peer.step.emplace(TrafficChanges::Step{instance, owner.robot, s.mission_id(), steps[owner.robot], 1,
                                                      moves.at(owner.robot), sending.contains(owner.robot)});
                if (paths.contains(owner.robot)) peer.plan = paths.at(owner.robot);
            }
            return peer;
        };
        return FollowingQueue{graph, fleet, held, "stream", now, read}.inspect(wanted);
    }
};

// Номер строки control, сообщение MQTT и проход сохранены в данных.
// Не берём подтверждение из следующего прохода.
struct Frame : Scene {
    ProtectedRoute wanted;
    explicit Frame(const std::string& name, const nlohmann::json* extra = nullptr) {
        const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/following_queue.json";
        static const auto data = nlohmann::json::parse(std::ifstream(file));
        const auto& row = extra ? *extra : data.at("cases").at(name);
        graph = replay::read_map(data.at("maps").at(row.at("map").get<std::string>()));
        row.at("wanted").get_to(wanted);
        row.at("held").get_to(held);
        row.at("occupants").get_to(fleet);
        row.at("at").get_to(now);
        for (const auto& peer : row.at("peers")) {
            const auto id = peer.at("robot").get<std::string>();
            const auto entry = std::ranges::find(held, id, &ProtectedRoute::robot);
            REQUIRE(entry != held.end());
            const auto& base = *entry;
            const auto& state = peer.at("state");
            const auto& pos = peer.at("position");
            observe(base, base, state.at("driving").get<bool>());
            if (peer.contains("plan")) peer.at("plan").get_to(paths.at(id));
            else paths.erase(id);
            peer.at("step").get_to(steps[id]);
            auto& s = robots.at(id);
            s.set_last_node_id(state.at("node").get<std::string>());
            s.mutable_pose()->set_x(pos.at("x").get<double>());
            s.mutable_pose()->set_y(pos.at("y").get<double>());
            s.mutable_observed_order()->set_node_sequence(state.at("sequence").get<unsigned>());
            s.mutable_observed_order()->set_update_id(state.at("update").get<unsigned>());
            s.mutable_observed_order()->set_order_id(state.at("order").get<std::string>());
            *s.mutable_last_state_at() = google::protobuf::util::TimeUtil::MillisecondsToTimestamp(
                now - peer.at("age").get<std::int64_t>());
            const auto& event = peer.at("move");
            auto& p = moves.at(id);
            p.set_last_node_id(event.at("node").get<std::string>());
            p.set_last_node_index(event.at("index").get<unsigned>());
            p.set_total_nodes(peer.at("total").get<unsigned>());
            p.set_released_nodes(event.at("released").get<unsigned>());
            p.set_revision(event.at("revision").get<unsigned>());
            p.set_confirmed_revision(event.at("confirmed").get<unsigned>());
            p.set_waiting_for_release(event.at("waiting").get<bool>());
            p.set_base_requested(event.at("base_request").get<bool>());
        }
    }
    auto queue() { return inspect(wanted); }
};
} // namespace following_test
