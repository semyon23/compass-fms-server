#include "missions/following/FollowingReview.hpp"
#include "unit_tests/ReplayScene.hpp"

#include <chrono>
#include <filesystem>
#include <fstream>

namespace {
using namespace traffic;
using namespace std::chrono_literals;
using Review = FollowingReview;
using Action = Review::Action;
using State = FollowingQueue::State;
using Direction = FollowingQueue::Direction;
using nlohmann::json;

// В серии A после B37 три разные причины получили одинаковую метку detour.
// Номера строк относятся к исходному control.log. Карта совпадает с v10_route_return.
struct Example {
    const char* line;
    State state;
    Direction direction;
    Action expected;
};

FollowingQueue::Link read_link(const json& row, const Example& example) {
    FollowingQueue::Link link{row.at("robot"), row.at("target"), example.state, example.direction,
        row.at("recheck_at"), row.at("occupied"), row.at("progress"), row.at("key"),
        row.at("free_edges"), row.at("revision"), row.at("has_exit"), row.at("adjacent_update"),
        row.at("arriving")};
    REQUIRE(json(link) == row);
    return link;
}

TEST_CASE("A after B37: rejected following, inconsistent data and a cheaper detour are distinct",
          "[following-results][following-choice]") {
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto rows = json::parse(std::ifstream(dir / "following_results.json"));
    const auto map = json::parse(std::ifstream(dir / "v10_route_return.json")).at("map");
    const auto graph = replay::read_map(map);
    const GrantWindow window(graph, map.at("speed").get<double>());
    const Review::Tick now{100s};
    for (auto example : {Example{"694", State::OutOfSync, Direction::Unknown, Action::OutOfSync},
                         Example{"2873", State::Stopped, Direction::Other, Action::Detour},
                         Example{"5316", State::Moving, Direction::Other, Action::NotApplicable}}) {
        CAPTURE(example.line);
        const auto& row = rows.at(example.line);
        const auto& old = row.at("choice");
        REQUIRE(old.at("action") == "detour");
        REQUIRE(old.at("detour_edges").get<int>() > 0);
        const auto path = row.at("wanted").get<ProtectedRoute>();
        routing::Route via;
        row.at("detour").at("nodes").get_to(via.nodes);
        row.at("detour").at("edges").get_to(via.edges);
        row.at("detour").at("seconds").get_to(via.seconds);
        REQUIRE(row.at("chain").size() == 1);
        const auto leader = read_link(row.at("chain").front(), example);
        std::optional<Review::Tick> cap;
        if (example.expected == Action::OutOfSync) {
            REQUIRE(row.at("pass") == 183);
            REQUIRE(row.at("prior_ms") == 9305);
            REQUIRE_FALSE(leader.adjacent_update);
            cap = now + 9305ms;
        }
        // Допуск остановки отдельно не записан. На этих трёх входах ответ от него не зависит.
        for (const bool safe : {false, true}) {
            Review review;
            const Review::Input input{graph, window, path, via, {&leader, 1}, now, cap, safe, false};
            const auto result = review.choose(input);
            CHECK(result.action == example.expected);
            CHECK(result.direct_ms == old.at("direct_ms"));
            CHECK(result.detour_ms == old.at("detour_ms"));
            CHECK(result.peer == old.at("peer").get<std::string>());
            CHECK(result.edges == old.at("advance_edges"));
            CHECK(result.until == Review::Tick{});
            CHECK_FALSE(review.deadline(path));
            // Уже сохранённый срок тоже остаётся прежним. Последующий State не продлевает его.
            const auto end = review.limit_wait(path, now + 460ms);
            CHECK(review.choose(input).action == result.action);
            CHECK(review.deadline(path) == end);
        }
    }
}
} // namespace
