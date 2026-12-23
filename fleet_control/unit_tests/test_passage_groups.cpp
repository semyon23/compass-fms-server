#include "LinkedFrame.hpp"
#include <array>
#include <filesystem>
#include <fstream>

namespace {
using namespace traffic;
using replay::json;
using replay::LinkedFrame;
using Claim = PassageClaim;

PassageSnapshot snapshot(const Graph& graph, LinkedFrame& frame) {
    const auto routes = frame.routes();
    const auto current = linked_passages(graph, routes);
    REQUIRE(current);
    const std::vector<PassageRoute> reversed(routes.rbegin(), routes.rend());
    CHECK(linked_passages(graph, reversed) == current);
    return *current;
}

std::set<std::string> members(const PassageSnapshot& data, const std::string& robot) {
    const auto groups = passage_groups(data);
    const auto it = std::ranges::find_if(groups, [&](const auto& g) { return g.members.contains(robot); });
    REQUIRE(it != groups.end());
    return it->members;
}

// Изменяем только horizon №8. Все остальные планы и все выданные base остаются на месте.
LinkedFrame via(const Graph& graph, const json& frame, const std::vector<std::string>& nodes) {
    REQUIRE_FALSE(nodes.empty());
    auto copy = frame;
    auto& rows = copy.at("routes");
    auto it = std::ranges::find_if(rows, [](const json& r) { return r.at("robot") == "amr-03"; });
    REQUIRE(it != rows.end());
    auto path = it->at("nodes").get<std::vector<std::string>>();
    REQUIRE(path.back() == nodes.back());
    path.resize(it->at("base_nodes").get<std::size_t>());
    REQUIRE(path.back() == nodes.front());
    path.insert(path.end(), nodes.begin() + 1, nodes.end());
    (*it)["nodes"] = path;
    return LinkedFrame(graph, copy);
}

TEST_CASE("B16: separate current reservations from planned encounters on each branch",
          "[passage-groups][linked-passages][decision-replay]") {
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto data = json::parse(std::ifstream(dir / "v10_passage_groups.json"));
    const auto map = json::parse(std::ifstream(dir / "v10_fork_followers.json")).at("map");
    const auto graph = replay::read_map(map);
    REQUIRE(graph.map_id == data.at("map").get<std::string>());
    REQUIRE(graph.version == data.at("version").get<std::uint32_t>());
    const auto& frames = data.at("frames");
    const std::string eight = "amr-03", two = "amr-06", four = "amr-01", seven = "amr-02";
    for (const auto& [line, frame] : frames.items()) {
        CAPTURE(line);
        LinkedFrame saved(graph, frame);
        const auto initial = saved.bases;
        const auto original = snapshot(graph, saved);
        const auto claims = original.at(eight).neighbors_from(0);
        const auto group = members(original, eight);
        CHECK_FALSE(group.contains("amr-04")); // Маршрут №3 проходит отдельно.

        if (line == "1565") {
            CHECK(claims.at(two) == Claim::Base);
            CHECK(claims.at(four) == Claim::Horizon);
            CHECK(group.contains(two));
            CHECK(group.contains(four));
            continue;
        }
        if (line == "1929") {
            // В кадре ещё действует прежний шаг робота №7. Резерв №4 уже мешает продолжению от n082.
            CHECK(claims.at(four) == Claim::Base);
            CHECK_FALSE(claims.contains(seven));
            continue;
        }
        auto changed = via(graph, frame, frame.at("detour").get<std::vector<std::string>>());
        const auto bypass = snapshot(graph, changed);
        const auto on_detour = bypass.at(eight).neighbors_from(0);
        REQUIRE(changed.bases == initial);
        if (line == "1737") {
            // №2 удерживает n045, №4 уже получила n006. На объезде n049 пока только в плане.
            CHECK(claims.at(two) == Claim::Base);
            CHECK(claims.at(four) == Claim::Base);
            CHECK(on_detour.at(four) == Claim::Horizon);
            CHECK(on_detour.at(two) == Claim::Horizon);
            CHECK(group.contains(two));
            CHECK(group.contains(four));
        } else if (line == "1952") {
            // В n082 основной путь занят №4. На фактически выбранном объезде
            // №4 видна через №7. Это не второй физический запрет для №8.
            CHECK(claims.at(four) == Claim::Base);
            CHECK(claims.at(two) == Claim::Horizon);
            CHECK_FALSE(on_detour.contains(four));
            CHECK(on_detour.at(seven) == Claim::Horizon);
            CHECK(bypass.at(seven).neighbors_from(0).at(four) == Claim::Base);
            CHECK(members(bypass, eight) == std::set<std::string>{four, seven, eight, two});

            // Один кадр, две гипотезы. Во второй закрываем вход в n049 только для Router.
            routing::Router router(graph, map.at("speed").get<double>());
            const auto start = graph.node_index.at("n082");
            const auto goal = graph.node_index.at("n058");
            const auto check_branch = [&](const routing::Router::AllowEdge& allowed,
                                          const std::string& owner, const std::string& blocked) {
                CAPTURE(owner, blocked);
                const auto path = router.route(start, std::span(&goal, 1), allowed);
                REQUIRE(path);
                std::vector<std::string> ids;
                for (auto v : path->nodes) ids.push_back(graph.nodes.at(v).id);
                CAPTURE(ids);
                auto branch = via(graph, frame, ids);
                const auto result = snapshot(graph, branch);
                CHECK(branch.bases == initial);
                CHECK(result.at(eight).neighbors_from(0).at(owner) == Claim::Base);
                CHECK(members(result, eight).contains(four));

                // Независимая проверка владельца первого занятого узла. Команд не выдаём.
                const auto plan = std::ranges::find(branch.plans, eight, &ProtectedRoute::robot);
                REQUIRE(plan != branch.plans.end());
                const auto gate = FixedRouteGate{}.plan_extension(
                    graph, branch.fleet, branch.bases, *plan, [](auto) { return true; });
                CHECK(gate.blocking_robot == owner);
                REQUIRE(gate.free_nodes < plan->nodes.size());
                CHECK(graph.nodes.at(plan->nodes[gate.free_nodes]).id == blocked);
            };
            check_branch({}, four, "n049");
            check_branch([&](auto, auto to) { return to != graph.node_index.at("n049"); }, two, "n044");
        } else {
            REQUIRE(line == "2030");
            // После State в n080 и выезда №2 на n043 прямой резерв №2 больше не мешает.
            CHECK(on_detour.at(two) == Claim::Horizon);
            CHECK_FALSE(on_detour.contains(four));
            CHECK_FALSE(std::ranges::any_of(on_detour, [](const auto& v) { return v.second == Claim::Base; }));
            CHECK(changed.bases == saved.bases);
        }
    }
    CHECK(frames.size() == 5);
}

TEST_CASE("A reservation outranks a horizon only on the remaining visits", "[passage-groups]") {
    // Один сосед занимает первый узел и может снова встретиться через несколько рёбер.
    LinkedPassages view;
    view.sections = {{4, 4, {{"R", 4, 3, false, true, false, false}}},
                     {8, 8, {{"R", 8, 7, false, false, false, false}}}};
    view.future = {{"F", 6}};
    CHECK(view.neighbors_from(4) == PassageNeighbors{{"R", Claim::Base}, {"F", Claim::NextStep}});
    CHECK(view.neighbors_from(6) == PassageNeighbors{{"R", Claim::Horizon}, {"F", Claim::NextStep}});
    CHECK(view.neighbors_from(8) == PassageNeighbors{{"R", Claim::Horizon}});
    CHECK(view.neighbors_from(9).empty());
    std::ranges::reverse(view.sections);
    CHECK(view.neighbors_from(0).at("R") == Claim::Base);
}

TEST_CASE("A far crossing joins a local group only once it matters", "[passage-groups]") {
    Graph graph{.map_id = "plant", .version = 1};
    graph.nodes.resize(9);
    graph.edges = {{"01", 0, 1}, {"12", 1, 2}, {"23", 2, 3}, {"34", 3, 4}, {"45", 4, 5},
                   {"61", 6, 1}, {"73", 7, 3}, {"85", 8, 5}};
    ProtectedRoute main{"M", "m", "plant", 1, {0, 1, 2, 3, 4, 5}, {0, 1, 2, 3, 4}};
    const ProtectedRoute a{"A", "a", "plant", 1, {6, 1}, {5}};
    const ProtectedRoute b{"B", "b", "plant", 1, {7, 3}, {6}};
    const ProtectedRoute c{"C", "c", "plant", 1, {8, 5}, {7}};
    const auto start = [](ProtectedRoute p) {
        p.nodes.resize(1);
        p.edges.clear();
        return p;
    };
    auto base = start(main);
    const auto first = start(a), second = start(b), third = start(c);
    const std::array routes{PassageRoute{base, main}, PassageRoute{first, a},
                            PassageRoute{second, b}, PassageRoute{third, c}};
    const auto groups = [&] {
        const auto snapshot = linked_passages(graph, routes);
        REQUIRE(snapshot);
        return passage_groups(*snapshot);
    };
    // Узел 5 в третьем пересечении M. Для C это первый узел после старта.
    CHECK(groups() == std::vector<PassageGroup>{{{"A", "B", "M"}, {}}, {{"C"}, {}}});
    base = main;
    CHECK(groups() == std::vector<PassageGroup>{{{"A", "B", "C", "M"}, {}}});
    // State в 3 освобождает узел 1. Сам подтверждённый узел 3 остаётся занят.
    main.reached = base.reached = 3;
    CHECK(groups() == std::vector<PassageGroup>{{{"A"}, {}}, {{"B", "C", "M"}, {}}});
    base.edges.back() = 0;
    CHECK_FALSE(linked_passages(graph, routes)); // Запрещена подмена выданного ребра.
}

TEST_CASE("A future step is visible but cannot join two queues", "[passage-groups]") {
    CHECK(passage_groups({}).empty());
    Graph graph{.map_id = "yard", .version = 1};
    graph.nodes.resize(5);
    graph.edges = {{"01", 0, 1}, {"12", 1, 2}, {"23", 2, 3}, {"42", 4, 2}, {"21", 2, 1}, {"32", 3, 2}};
    const ProtectedRoute base{"A", "A1", "yard", 1, {0}, {}};
    const ProtectedRoute plan{"A", "A1", "yard", 1, {0, 1, 2, 3}, {0, 1, 2}};
    const ProtectedRoute peer{"B", "B1", "yard", 1, {3}, {}};
    const ProtectedRoute outside{"C", "C1", "yard", 1, {4}, {}};
    // B уже на пути A. C встретится с A только на следующем шаге.
    const std::array<std::uint32_t, 1> next_b{5};
    const std::array<std::uint32_t, 2> next_c{3, 4};
    const std::array routes{PassageRoute{base, plan}, PassageRoute{peer, peer, next_b},
                            PassageRoute{outside, outside, next_c}};
    const auto data = linked_passages(graph, routes);
    REQUIRE(data);
    CHECK(data->at("A").neighbors_from(0) == PassageNeighbors{{"B", Claim::Base}, {"C", Claim::NextStep}});
    CHECK(passage_groups(*data) == std::vector<PassageGroup>{{{"A", "B"}, {"C"}}, {{"C"}, {}}});
}

TEST_CASE("Passage groups include a cycle of arbitrary length once", "[passage-groups]") {
    PassageSnapshot data;
    constexpr int count = 32;
    for (int i = 0; i < count; ++i) {
        const auto prev = std::to_string((i + count - 1) % count);
        const auto next = std::to_string((i + 1) % count);
        data[std::to_string(i)].sections = {{1, 1, {{prev, 1, 2, false, false, false, false}}},
                                           {2, 2, {{next, 2, 1, false, false, false, false}}}};
    }
    const auto groups = passage_groups(data);
    REQUIRE(groups.size() == 1);
    CHECK(groups.front().members.size() == count);
}
} // namespace
