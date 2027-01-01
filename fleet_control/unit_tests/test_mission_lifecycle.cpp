#include "unit_tests/MissionFixture.hpp"
#include "missions/MissionCatalog.hpp"
#include "missions/MissionLifecycle.hpp"
#include "missions/MissionLoads.hpp"

#include <catch2/catch_test_macros.hpp>
#include <array>

namespace {
using mission_fixture::request;
using namespace mission_lifecycle;

TEST_CASE("Mission queue orders priorities, creation times and stable IDs") {
    MissionCatalog catalog;
    REQUIRE(catalog.accept(request("late", 1, 1500)));
    REQUIRE(catalog.accept(request("z")));
    REQUIRE(catalog.accept(request("a")));
    REQUIRE(catalog.accept(request("critical", 3, 2000)));
    REQUIRE_FALSE(catalog.accept(request("late", 3)));
    const auto queue = catalog.queue();
    REQUIRE(queue.size() == 4);
    CHECK(queue[0]->id == "critical");
    CHECK(queue[1]->id == "a");
    CHECK(queue[2]->id == "z");
    CHECK(queue[3]->id == "late");
}

TEST_CASE("A refused assignment keeps the requested robot, priority and original age") {
    auto job = request("addressed", 2);
    job.requested_robot_id = "R1";
    CHECK_FALSE(assign(job, "R2", 1500));
    REQUIRE(assign(job, "R1", 1500));
    CHECK_FALSE(assign(job, "R1", 1510));
    REQUIRE(return_unstarted(job));
    CHECK(job.state == "QUEUED");
    CHECK(job.robot_id.empty());
    CHECK_FALSE(job.assigned_at_ms);
    CHECK(job.requested_robot_id == "R1");
    CHECK(job.priority == 2);
    CHECK(job.created_at_ms == 1000);
}

TEST_CASE("A queued cancel closes every step once and leaves the original request intact") {
    auto job = request();
    const auto original = job;
    CHECK(request_cancel(job, 1200) == Cancel::ClosedInQueue);
    CHECK(request_cancel(job, 1400) == Cancel::Finished);
    CHECK(job.finished_at_ms == 1200);
    for (const auto& step : job.step_states) CHECK(step.state == "CANCELED");
    CHECK_FALSE(assign(job, "R1", 1500));
    CHECK(same_request(job, original));
}

TEST_CASE("Canceling an assigned, running or paused mission preserves its robot and progress") {
    for (const auto state : {"ASSIGNED", "RUNNING", "PAUSED"}) {
        auto job = request();
        REQUIRE(assign(job, "R1", 1100));
        job.state = state;
        if (job.state != "ASSIGNED") {
            job.current_step = 0;
            job.step_states[0].state = "RUNNING";
        }
        MissionCatalog catalog;
        REQUIRE(catalog.accept(job));
        auto& current = *catalog.find("m1");
        CHECK(request_cancel(current, 1200) == Cancel::NotifyDispatch);
        catalog.publish(current, 1200, "operator", 0);
        CHECK(request_cancel(current, 1300) == Cancel::AlreadyRequested);
        CHECK_FALSE(return_unstarted(current));
        CHECK(current.state == "CANCELING");
        CHECK_FALSE(current.finished_at_ms);
        CHECK(current.current_step == job.current_step);
        CHECK(current.step_states[0].state == job.step_states[0].state);
        CHECK(catalog.busy_robots().contains("R1"));
        CHECK(catalog.queue().empty());
    }
}

TEST_CASE("A retry compares client content, not inferred dependencies or execution state") {
    auto client = request();
    auto accepted = client;
    accepted.steps[0].inferred_drop_mission_id = "drop";
    REQUIRE(assign(accepted, "R1", 1200));
    accepted.step_states[0].attempts = 2;
    CHECK(same_request(client, accepted));
    SECTION("address") { client.requested_robot_id = "R1"; }
    SECTION("priority") { ++client.priority; }
    SECTION("explicit dependency") { client.steps[0].after_drop_mission_id = "drop"; }
    SECTION("action") { client.steps[0].actions.push_back({{"actionType", "lift"}}); }
    SECTION("stop") { client.steps[0].node_id = "C"; }
    CHECK_FALSE(same_request(client, accepted));
}

TEST_CASE("Only one matching unload may supply a pickup implicitly") {
    auto receiver = request("receive");
    auto sender = request("send");
    const auto params = nlohmann::json::array({{{"key", "loadId"}, {"value", "pallet"}}});
    receiver.steps[0].actions.push_back({{"actionType", "pick"}, {"actionParameters", params}});
    sender.steps[0].actions.push_back({{"actionType", "drop"}, {"actionParameters", params}});
    auto other = sender;
    other.id = "other";
    std::array sources{&sender, &other};
    SECTION("ambiguous") {
        CHECK(mission_loads::link_sources(receiver, sources) == 0);
        CHECK(receiver.steps[0].inferred_drop_mission_id.empty());
    }
    SECTION("explicit source") {
        receiver.steps[0].after_drop_mission_id = "later";
        CHECK_FALSE(mission_loads::link_sources(receiver, sources));
        CHECK(mission_loads::drop_source(receiver.steps[0]) == "later");
    }
    SECTION("different map") {
        other.map_id = "second";
        CHECK_FALSE(mission_loads::link_sources(receiver, sources));
        CHECK(mission_loads::drop_source(receiver.steps[0]) == sender.id);
    }
}

TEST_CASE("Input and restore use the same action validation") {
    auto job = request();
    auto& actions = job.steps.front().actions;
    actions.push_back({{"actionType", "pick"}, {"blockingType", nullptr}, {"actionParameters", nullptr}});
    REQUIRE(valid_active(job));
    SECTION("invalid blocking type") { actions.front()["blockingType"] = "BAD"; }
    SECTION("parameter missing value") {
        actions.front()["actionParameters"] = nlohmann::json::array({{{"key", "loadId"}}});
    }
    SECTION("missing type") { actions.front().erase("actionType"); }
    CHECK_FALSE(check_action(actions.front()).valid());
    CHECK_FALSE(valid_active(job));
}

} // namespace
