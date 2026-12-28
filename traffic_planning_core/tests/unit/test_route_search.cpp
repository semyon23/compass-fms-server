#include "../support/NetworkFixture.hpp"
#include "routing/RouteSearch.hpp"

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cmath>
#include <limits>
#include <random>

namespace traffic_planning_core::test {
namespace {

using namespace routing;

TEST_CASE("Reverse Dijkstra charges the original directed edges and all station approaches", "[routing][dijkstra]") {
    auto input = two_way_road();
    input.nodes.push_back({"D", {4, 0}});
    input.edges.push_back({"bd", "B", "D"});
    input.edges[0].cost = 3;
    input.edges[1].max_speed = 0.1;
    input.edges[2].max_speed = 0.5;
    const auto env = prepare(input).value();
    SearchBudget budget(std::nullopt);
    const auto distances = reverse_dijkstra({env.network(), 1, {"B", "D"}}, budget).value();
    CHECK(distances.at("A") == 8);
    CHECK(distances.at("B") == 0);
    CHECK(distances.at("D") == 0);
    CHECK_FALSE(distances.contains("M"));
    const auto reverse = reverse_dijkstra({env.network(), 1, {"A"}}, budget).value();
    CHECK(std::abs(reverse.at("B") - 12) < 1e-12);
    CHECK_FALSE(reverse.contains("D"));
}

TEST_CASE("A star improves a queued goal and reconstructs the original edges", "[routing][astar]") {
    NetworkDefinition input{
        .nodes = {{"A", {0, 0}}, {"B", {1, 0}}, {"C", {2, 0}}},
        .edges = {{"direct", "A", "C"}, {"ab", "A", "B"}, {"bc", "B", "C"}}
    };
    input.edges[0].cost = 10;
    const auto env = prepare(input).value();
    const SearchSpace space{env.network(), 1, {"C"}};
    SearchBudget budget(std::nullopt);
    const Distances lower_bounds{{"A", 2}, {"B", 1}, {"C", 0}};
    const auto path = a_star(space, "A", lower_bounds, budget).value();
    CHECK(path == EdgeIds{"ab", "bc"});
}

TEST_CASE("A repeated relaxation does not spend the search budget on stale entries", "[routing][budget]") {
    NetworkDefinition input{
        .nodes = {{"A", {0, 0}}, {"B", {1, 0}}, {"C", {2, 0}}},
        .edges = {{"ac", "A", "C"}, {"ab", "A", "B"}, {"bc", "B", "C"}}
    };
    input.edges[0].cost = 9;
    const auto env = prepare(input).value();
    SearchBudget budget(3);
    const auto distances = reverse_dijkstra({env.network(), 1, {"C"}}, budget);
    REQUIRE(distances);
    CHECK(distances->at("A") == 2);
}

constexpr std::size_t count = 7;
using Matrix = std::array<std::array<double, count>, count>;

struct Sample {
    NetworkDefinition input;
    Matrix best{};
};

// Эталон на исходных рёбрах. Координаты и пределы выбраны так, чтобы
// все стоимости выражались точно и не требовали допуска при сравнении.
Sample sample_graph(std::mt19937& random) {
    Sample sample;
    for (std::size_t i = 0; i < count; ++i) {
        sample.input.nodes.push_back({std::to_string(i), {static_cast<double>(i), 0}});
        sample.best[i].fill(std::numeric_limits<double>::infinity());
        sample.best[i][i] = 0;
    }
    for (std::size_t i = 0; i < count; ++i) {
        for (std::size_t j = 0; j < count; ++j) {
            if (i == j || random() % 3 != 0) continue;
            const auto from = std::to_string(i);
            const auto to = std::to_string(j);
            const double speed = (random() % 2 == 0) ? 0.5 : 2;
            const double penalty = random() % 6;
            sample.input.edges.push_back({from + "-" + to, from, to, {}, speed, penalty});
            sample.best[i][j] = static_cast<double>(std::max(i, j) - std::min(i, j)) / speed + penalty;
        }
    }
    // Флойд — Уоршелл не использует переходы ядра, его очередь или эвристику.
    for (std::size_t k = 0; k < count; ++k)
        for (std::size_t i = 0; i < count; ++i)
            for (std::size_t j = 0; j < count; ++j)
                sample.best[i][j] = std::min(sample.best[i][j], sample.best[i][k] + sample.best[k][j]);
    return sample;
}

TEST_CASE("Reverse Dijkstra and A star agree with Floyd Warshall on 980 directed queries", "[routing][oracle]") {
    std::mt19937 random(5050);
    for (int sample_index = 0; sample_index < 20; ++sample_index) {
        auto sample = sample_graph(random);
        const auto env = prepare(std::move(sample.input)).value();
        for (std::size_t j = 0; j < count; ++j) {
            const auto goal = std::to_string(j);
            const SearchSpace space{env.network(), 2, {goal}};
            SearchBudget budget(std::nullopt);
            const auto distances = reverse_dijkstra(space, budget).value();
            for (std::size_t i = 0; i < count; ++i) {
                CAPTURE(sample_index, i, j);
                const auto start = std::to_string(i);
                const auto result = a_star(space, start, distances, budget);
                if (!std::isfinite(sample.best[i][j])) {
                    CHECK_FALSE(distances.contains(start));
                    CHECK(result == std::unexpected(PlanningError::NoRoute));
                    continue;
                }
                CHECK(distances.at(start) == sample.best[i][j]);
                REQUIRE(result);
                auto current = start;
                for (const auto& id : *result) {
                    const auto& edge = env.network().edges.at(id).edge;
                    CHECK(edge.from == current);
                    current = edge.to;
                }
                CHECK(current == goal);
                CHECK(space.measure(*result).value().cost() == sample.best[i][j]);
            }
        }
    }
}

} // namespace
} // namespace traffic_planning_core::test
