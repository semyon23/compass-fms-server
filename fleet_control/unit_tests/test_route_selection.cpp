#include "traffic/RouteEvaluation.hpp"
#include "traffic/GroupPassage.hpp"
#include <catch2/catch_test_macros.hpp>
#include <array>
#include <optional>
#include <utility>

namespace {
using namespace traffic;
using Score = std::optional<RouteScore>;

// Сюда попадают уже проверенные варианты. Все значения времени в мс.
RouteScore ready(Time finish, Time wait, Time penalty = 0) {
    return {.finish = finish, .wait = wait, .penalty = penalty, .usable = true};
}

TEST_CASE("Route selection skips missing and unusable scores", "[route-selection]") {
    CHECK_FALSE(select_route_score({}).has_value());
    std::array<Score, 3> scores{std::nullopt, RouteScore{}, std::nullopt};
    CHECK_FALSE(select_route_score(scores).has_value());

    // Нельзя потерять индекс пути, пропустив два закрытых варианта.
    scores[2] = ready(20'000, 3'000);
    CHECK(select_route_score(scores) == 2);
    scores[0] = ready(15'000, 5'000);
    CHECK(select_route_score(scores) == 0);
}

TEST_CASE("Unknown times and invalid costs cannot win a comparison", "[route-selection]") {
    std::array<Score, 6> scores{ready(kForever, 0), ready(1, kForever),
                                ready(kForever - 1, 0, 2), ready(-1, 0),
                                ready(0, -1), ready(0, 0, -1)};
    CHECK_FALSE(select_route_score(scores));
    scores[2] = ready(kForever - 1, 0, 1);
    CHECK_FALSE(select_route_score(scores));
    scores[2] = ready(kForever - 2, 0, 1);
    CHECK(select_route_score(scores) == 2);
}

TEST_CASE("A finish within the tolerance competes on waiting time", "[route-selection]") {
    constexpr Time finish = 20'000;
    std::array<Score, 2> scores{ready(finish, 4'000), ready(finish + passage_tie, 0)};
    CHECK(select_route_score(scores) == 1);
    ++scores[1]->finish;
    CHECK(select_route_score(scores) == 0);
}

TEST_CASE("Map penalty affects the finish comparison, never the predicted wait", "[route-selection]") {
    std::array<Score, 2> scores{ready(20'000, 4'000), ready(19'000, 0, 1'000 + passage_tie)};
    CHECK(select_route_score(scores) == 1);
    ++scores[1]->penalty;
    CHECK(select_route_score(scores) == 0);
    CHECK(scores[1]->finish == 19'000);
    CHECK(scores[1]->wait == 0);
}

TEST_CASE("The original route wins a tie on both criteria", "[route-selection]") {
    std::array<Score, 2> scores{ready(30'000, 5'000), ready(30'000, 5'000)};
    CHECK(select_route_score(scores) == 0);
    scores[1]->wait -= passage_tie;
    CHECK(select_route_score(scores) == 0);
    --scores[1]->wait;
    CHECK(select_route_score(scores) == 1);
}

TEST_CASE("A late candidate cannot move either comparison threshold", "[route-selection]") {
    // Второй путь близок к первому. Третий близок только ко второму.
    std::array<Score, 3> scores{ready(30'000, 6'000),
                                ready(30'000 + passage_tie, 3'000),
                                ready(30'000 + 2 * passage_tie, 0)};
    CHECK(select_route_score(scores) == 1);
    std::swap(scores[1], scores[2]);
    CHECK(select_route_score(scores) == 2);

    // По ожиданию тоже сравниваем с минимумом всей подходящей группы.
    scores = {ready(30'000, 2 * passage_tie), ready(30'000, passage_tie), ready(30'000, 0)};
    CHECK(select_route_score(scores) == 1);
}
} // namespace
