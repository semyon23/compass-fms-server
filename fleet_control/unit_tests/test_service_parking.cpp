#include "missions/WorkPoint.hpp"
#include "traffic/TransitYield.hpp"
#include "unit_tests/ReplayScene.hpp"

#include <algorithm>
#include <catch2/catch_approx.hpp>
#include <filesystem>
#include <fstream>
#include <numeric>

namespace {
using namespace traffic;
using Action = ParkingCost::Action;
using json = nlohmann::json;

const auto fixtures = std::filesystem::path(__FILE__).parent_path() / "fixtures";

struct Scene {
    const json& row;
    const json map = json::parse(std::ifstream(fixtures / "v10_fork_followers.json")).at("map");
    Graph graph = replay::read_map(map);
    routing::Router router{graph, map.at("speed").get<double>()};
    GrantWindow window{graph, map.at("speed").get<double>()};
    const std::string owner = "amr-06";
    const std::uint32_t point = graph.node_index.at("n058");
    std::vector<TrafficOccupant> fleet = row.at("occupants").get<std::vector<TrafficOccupant>>();
    std::vector<ProtectedRoute> bases = row.at("held").get<std::vector<ProtectedRoute>>();
    std::vector<std::uint32_t> goals = row.at("goals").get<std::vector<std::uint32_t>>();
    std::map<std::string, ProtectedRoute> held;
    std::vector<TransitPassage> passages;
    std::vector<ParkingContinuation> exits;

    explicit Scene(const json& source) : row(source) {
        for (const auto& base : bases) {
            const auto& id = held.emplace(base.robot, base).first->first;
            for (auto edge : std::span(base.edges).subspan(base.reached)) passages.push_back({id, edge});
            auto node = base.nodes.back();
            for (auto edge : row.at("tails").at(base.robot).get<std::vector<std::uint32_t>>()) {
                REQUIRE(graph.edges.at(edge).from == node);
                passages.push_back({id, edge});
                node = graph.edges.at(edge).to;
            }
            if (node != base.nodes.back()) exits.push_back({base.nodes.back(), node, false, id});
        }
    }

    TransitSnapshot snapshot() const { return {fleet, bases, goals, exits, passages}; }

    std::optional<routing::Route> departure(std::optional<ServiceVisit> visit = {},
                                             std::optional<std::uint32_t> target = {}) {
        const work_point::NearbyExit nearby{passages, target, visit};
        return work_point::departure_with_traffic(graph, router, window, point, owner,
            {fleet, held, goals, exits}, {}, &nearby);
    }

    ServiceVisit visit() const {
        const auto& base = held.at(row.at("guest").get<std::string>());
        return {base.robot, base.nodes.back(), row.at("next").get<std::uint32_t>()};
    }

    TrafficOccupant& idle() { return *std::ranges::find(fleet, owner, &TrafficOccupant::robot); }
};

json records() {
    auto rows = json::parse(std::ifstream(fixtures / "service_parking.json"));
    REQUIRE(rows.size() == 2);
    return rows;
}

// B22: между проходами 926 и 928 базы и положения пяти соседей совпали.
// Для AMR 06 взят итоговый State из строки MQTT 414. B26: полный проход 1099.
// tails — ещё не выданные рёбра последнего order каждого соседа.
TEST_CASE("A service move leaves the short approach and departure open", "[service-parking][service-records]") {
    for (const auto& row : records()) {
        CAPTURE(row.at("run"), row.at("pass"));
        Scene s(row);
        const auto visit = s.visit();
        const auto initial = s.departure();
        REQUIRE(initial);
        const auto original = s.fleet;
        const auto before = s.bases;
        CHECK(s.graph.nodes.at(initial->nodes.back()).id == "n050");
        const auto choice = choose_service_parking(s.graph, s.router, s.window, s.snapshot(), s.owner, visit, *initial);
        REQUIRE(choice.nearest.service_seconds == Catch::Approx(12.0327).margin(0.001));
        CHECK(choice.selected.action == Action::Clear);
        CHECK(choice.nearest.action == Action::MoveAgain);
        CHECK(choice.nearest.extra_seconds == Catch::Approx(row.at("run") == "B22" ? 12.3284 : 7.60855).margin(0.001));
        CHECK(choice.selected.total_seconds() < choice.nearest.total_seconds());
        CHECK(choice.selected.service_seconds == Catch::Approx(16.6195).margin(0.001));
        const auto selected = s.departure(visit);
        REQUIRE(selected);
        CHECK(selected->edges == choice.route.edges);
        std::vector<std::string> ids;
        for (auto node : selected->nodes) ids.push_back(s.graph.nodes.at(node).id);
        CHECK(ids == std::vector<std::string>{"n058", "n070", "n008", "n040", "n059"});
        CHECK(s.fleet == original);
        CHECK(s.bases == before);
        // В B22 выезд нужен только на втором шаге. В B26 важен уже подъезд от n055.
        const auto approach = s.departure(ServiceVisit{visit.robot, visit.approach, {}});
        REQUIRE(approach);
        CHECK(s.graph.nodes.at(approach->nodes.back()).id == (row.at("run") == "B22" ? "n050" : "n059"));
        CHECK(s.departure(visit)->edges == selected->edges);
    }
}

TEST_CASE("The selected visit belongs to the active attempt and physical destination", "[service-parking]") {
    const auto rows = records();
    Scene s(rows.front());
    const auto visit = s.visit();
    const auto& base = s.held.at(std::string(visit.robot));
    Mission guest;
    guest.id = base.key.substr(0, base.key.find('/'));
    guest.robot_id = base.robot;
    guest.map_id = s.graph.map_id;
    guest.state = "RUNNING";
    guest.current_step = 0;
    guest.steps = {{"n058"}, {"n068"}};
    std::vector<std::vector<std::string>> routes{{"n069", "n070", "n058"}, {}};
    for (auto node : rows.front().at("later").at("wanted").at("nodes").get<std::vector<std::uint32_t>>())
        routes[1].push_back(s.graph.nodes.at(node).id);
    auto demand = [&] { return work_point::service_visit(s.graph, s.point, guest, 0, base, routes); };
    REQUIRE(demand());
    CHECK(demand()->approach == visit.approach);
    CHECK(demand()->next == visit.next);
    CHECK_FALSE(work_point::service_visit(s.graph, s.point, guest, 1, base, routes));
    routes[1].front() = "n059";
    CHECK_FALSE(demand()->next);
    routes.pop_back();
    CHECK_FALSE(demand()->next);
    routes[0].back() = "n069";
    CHECK_FALSE(demand());
    routes[0].back() = "n058";
    guest.robot_id = "another";
    CHECK_FALSE(demand());
    guest.robot_id = base.robot;
    guest.state = "CANCELING";
    CHECK_FALSE(demand());
}

TEST_CASE("A forecast cannot replace the original admission checks", "[service-parking]") {
    const auto rows = records();
    Scene s(rows.back());
    const auto visit = s.visit();
    const auto old = s.graph.node_index.at("n050");
    const auto side = s.graph.node_index.at("n059");
    const auto far = s.graph.node_index.at("n047");
    SECTION("a recheck only accepts the named destination") {
        const auto rechecked = s.departure(visit, old);
        REQUIRE(rechecked);
        CHECK(rechecked->nodes.back() == old);
        s.goals.push_back(old);
        CHECK_FALSE(s.departure(visit, old));
    }
    SECTION("a clear road across a second junction is not one permitted corridor grant") {
        REQUIRE(transit_parking_path(s.graph, s.router, s.window, s.snapshot(), s.owner, s.point, far));
        CHECK_FALSE(s.departure(visit, far));
    }
    SECTION("a new job for the idle robot or a late reservation stops the move") {
        s.idle().has_mission = true;
        CHECK_FALSE(s.departure(visit));
        s.idle().has_mission = false;
        s.held.emplace(s.owner, ProtectedRoute{s.owner, "another", s.graph.map_id, 10, {s.point}, {}, 0});
        CHECK_FALSE(s.departure(visit));
    }
    SECTION("an occupied destination is never selected") {
        s.fleet.push_back({"parked", s.graph.map_id, "n059", true, false, 0.55});
        const auto next = s.departure(visit);
        REQUIRE(next);
        CHECK(next->nodes.back() != side);
    }
    SECTION("a newly reserved position cannot be used") {
        s.held.emplace("other", ProtectedRoute{"other", "busy", s.graph.map_id, 10, {side}, {}, 0, true});
        s.fleet.push_back({"other", s.graph.map_id, "n059", true, true, 0.55});
        const auto next = s.departure(visit);
        REQUIRE(next);
        CHECK(next->nodes.back() != side);
    }
    SECTION("if the only legal spot entails a detour, keep it and never invent a second move") {
        s.goals.resize(s.graph.nodes.size());
        std::iota(s.goals.begin(), s.goals.end(), 0u);
        CHECK_FALSE(s.departure(visit));
        std::erase(s.goals, old);
        const auto sole = s.departure(visit);
        REQUIRE(sole);
        CHECK(sole->nodes.back() == old);
        const auto choice = choose_service_parking(s.graph, s.router, s.window, s.snapshot(), s.owner, visit, *sole);
        CHECK(choice.selected.action == Action::Detour);
        CHECK(choice.selected.extra_seconds > 0);
    }
}

TEST_CASE("The later decision uses actual reserves, progress and current jobs", "[service-parking][service-records]") {
    for (const auto& saved : records()) {
        const auto& row = saved.at("later");
        CAPTURE(saved.at("run"), row.at("pass"));
        Scene s(row);
        const auto wanted = row.at("wanted").get<ProtectedRoute>();
        const auto from = s.graph.node_index.at("n050");
        const auto direct = s.router.path_seconds(wanted.edges);
        CHECK(direct == Catch::Approx(41.592).margin(0.001));
        const auto budget = row.at("detour").get<double>() - direct;
        const auto alternative = [&](const std::string& id) {
            return transit_parking_path(s.graph, s.router, s.window, s.snapshot(), s.owner, from, s.graph.node_index.at(id));
        };
        const bool b22 = saved.at("run") == "B22";
        CHECK_FALSE(alternative("n040"));
        CHECK(alternative("n027"));
        CHECK(alternative("n047").has_value() == !b22);
        const auto plan = [&](double seconds) {
            return plan_transit_yield(s.graph, s.router, s.window, s.snapshot(), wanted, std::span(&s.owner, 1), seconds);
        };
        const auto repeat = plan(budget);
        REQUIRE(repeat);
        REQUIRE(repeat->moves.size() == 1);
        const auto& move = repeat->moves.front().route;
        CHECK(s.graph.nodes.at(move.nodes.back()).id == (b22 ? "n027" : "n047"));
        CHECK(repeat->seconds < budget);
        CHECK_FALSE(plan(move.seconds));
        CHECK_FALSE(FixedRouteGate{}.check(s.graph, s.fleet, s.bases, wanted).granted);
        // Пауза, новый заказ или старый резерв не освобождают проход.
        s.idle().stationary = false;
        CHECK_FALSE(plan(budget));
        s.idle().stationary = true;
        s.idle().has_mission = true;
        CHECK_FALSE(plan(budget));
        s.bases.push_back({s.owner, "yield", s.graph.map_id, 10, move.nodes, move.edges, 0});
        s.idle().node = s.graph.nodes.at(move.nodes.back()).id;
        s.idle().pose.reset();
        CHECK_FALSE(FixedRouteGate{}.check(s.graph, s.fleet, s.bases, wanted).granted);
        s.bases.pop_back();
        s.idle().has_mission = false;
        CHECK(FixedRouteGate{}.check(s.graph, s.fleet, s.bases, wanted).granted);
        CHECK_FALSE(plan(budget));
    }
}

TEST_CASE("The short route opens only after the actual service exit", "[service-parking][service-records]") {
    for (const auto& saved : records()) {
        Scene s(saved);
        const auto& frame = saved.at(saved.contains("approach") ? "approach" : "later");
        CAPTURE(saved.at("run"), frame.at("pass"));
        auto fleet = frame.at("occupants").get<std::vector<TrafficOccupant>>();
        auto bases = frame.at("held").get<std::vector<ProtectedRoute>>();
        const auto wanted = frame.at("wanted").get<ProtectedRoute>();
        const auto path = s.departure(s.visit());
        REQUIRE(path);
        const auto check = [&] { return FixedRouteGate{}.check(s.graph, fleet, bases, wanted); };
        CHECK_FALSE(check().granted);
        const auto seconds = s.router.path_seconds(std::span(wanted.edges).subspan(wanted.reached));
        CHECK(frame.at("detour").get<double>() - seconds == Catch::Approx(28.666).margin(0.001));

        // Проекция на копии кадра. Перенос корпуса без снятия прежней base
        // в B26 не должен открыть участок. Резервы остальных роботов сохраняем.
        auto& idle = *std::ranges::find(fleet, s.owner, &TrafficOccupant::robot);
        idle.node = s.graph.nodes.at(path->nodes.back()).id;
        idle.pose.reset();
        idle.stationary = true;
        idle.has_mission = false;
        if (saved.contains("approach")) CHECK_FALSE(check().granted);
        std::erase_if(bases, [&](const auto& base) { return base.robot == s.owner; });
        CHECK(check().granted);
    }
}

// Тупик C в стороне от пути J → G. При большом радиусе корпус заходит на ребро.
// Путь D → G односторонний. Меняем только стоимость прямого ребра.
TEST_CASE("A parking decision accounts for footprint, one-way edges and travel cost", "[service-parking]") {
    Graph g{.map_id = "yard", .version = 7};
    enum : std::uint32_t { P, J, C, S, G, D, A };
    g.nodes = {{"P", 0, 0}, {"J", 0, 4}, {"C", 2, 4.5}, {"S", -5, 4},
               {"G", 10, 4}, {"D", 0, 10}, {"A", -9, 0}};
    for (std::uint32_t i = 0; i < g.nodes.size(); ++i) g.node_index.emplace(g.nodes[i].id, i);
    g.edges = {{"PJ", P, J, 4}, {"JP", J, P, 4}, {"JC", J, C, 2}, {"CJ", C, J, 2},
               {"JS", J, S, 5}, {"SJ", S, J, 5}, {"JG", J, G, 10}, {"JD", J, D, 6},
               {"DG", D, G, 12.5}, {"AP", A, P, 9}};
    std::vector<TrafficOccupant> fleet{{"owner", "yard", "P", true, false, 0.4},
                                      {"guest", "yard", "A", true, true, 0.4}};
    std::map<std::string, ProtectedRoute> held{{"guest", {"guest", "task/0/s0", "yard", 7, {A}, {}, 0}}};
    std::vector<std::uint32_t> goals{P, D, G};
    const std::vector<ParkingContinuation> exits{{A, P, false, "guest"}};
    std::vector<TransitPassage> passages{{"guest", 9}};
    std::optional<std::uint32_t> expected = C;
    SECTION("a long detour costs more than stopping further away") { expected = S; }
    SECTION("a short detour costs less than clearing the lane") { g.edges[6].cost = 7.5; }
    SECTION("equal costs preserve the nearer spot") { g.edges[6].cost = 5.5; }
    SECTION("a smaller body fits without affecting the direct path") { fleet[0].radius = 0.05; }
    SECTION("fleet iteration order does not change the decision") {
        std::ranges::reverse(fleet);
        expected = S;
    }
    SECTION("the new side stop must not cover an unrelated robot's approach") {
        g.nodes.push_back({"X", -5, 12});
        g.nodes.push_back({"Y", -5, 0});
        g.node_index.emplace("X", 7);
        g.node_index.emplace("Y", 8);
        g.edges.push_back({"XY", 7, 8, 12});
        fleet.push_back({"peer", "yard", "X", true, true, 0.4});
        held.emplace("peer", ProtectedRoute{"peer", "other/0/s0", "yard", 7, {7}, {}, 0});
        passages.push_back({"peer", 10});
    }
    SECTION("no detour and no second move leave no usable exit") {
        g.edges[7] = {"DJ", D, J, 6};
        goals.push_back(S);
        expected.reset();
    }
    routing::Router router(g, 1.);
    const GrantWindow window(g, 1.);
    const work_point::NearbyExit nearby{passages, {}, ServiceVisit{"guest", A, G}};
    auto path = work_point::departure_with_traffic(g, router, window, P, "owner", {fleet, held, goals, exits}, {}, &nearby);
    REQUIRE(path.has_value() == expected.has_value());
    if (path) CHECK(path->nodes.back() == *expected);
}
} // namespace
