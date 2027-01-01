#include "unit_tests/MissionFixture.hpp"
#include "missions/MissionCreations.hpp"
#include "missions/MissionLifecycle.hpp"
#include "missions/MissionRecords.hpp"

#include <boost/asio/co_spawn.hpp>
#include <boost/asio/use_future.hpp>
#include <catch2/catch_test_macros.hpp>
#include <future>
#include <stdexcept>

namespace {
namespace db = fms::database::v1;
using mission_fixture::request;
using namespace mission_lifecycle;

TEST_CASE("Five concurrent submissions share one creation and see only the accepted document") {
    namespace asio = boost::asio;
    asio::io_context io;
    MissionCreations pending(io);
    MissionCatalog catalog;
    const auto original = request();
    REQUIRE(pending.begin(original.id));
    const auto duplicate = [&]() -> asio::awaitable<int> {
        co_await pending.wait(original.id);
        const auto* stored = catalog.latest(original.id);
        co_return stored && same_request(original, *stored) ? 200 : 409;
    };
    std::vector<std::future<int>> replies;
    for (int i = 0; i < 4; ++i) {
        REQUIRE_FALSE(pending.begin(original.id));
        replies.push_back(asio::co_spawn(io, duplicate(), asio::use_future));
    }
    io.poll();
    for (auto& reply : replies)
        REQUIRE(reply.wait_for(std::chrono::seconds(0)) == std::future_status::timeout);
    CHECK(catalog.queue().empty());
    REQUIRE(pending.begin("another"));
    pending.finish("another");
    REQUIRE(catalog.accept(original));
    pending.finish(original.id);
    io.run();
    for (auto& reply : replies) CHECK(reply.get() == 200);
    CHECK(catalog.queue().size() == 1);
}

TEST_CASE("Stopping Control releases readers even if the create reply never arrives") {
    namespace asio = boost::asio;
    asio::io_context io;
    MissionCreations pending(io);
    REQUIRE(pending.begin("lost"));
    auto reply = asio::co_spawn(io, pending.wait("lost"), asio::use_future);
    io.poll();
    pending.stop();
    io.run();
    CHECK_NOTHROW(reply.get());
    CHECK_FALSE(pending.pending("lost"));
}

TEST_CASE("User and service missions use insert-only creation with one history event") {
    auto job = request();
    SECTION("operator") {}
    SECTION("service") { job.yield_from = "home"; }
    auto save = mission_records::create(job);
    CHECK(save.create_once());
    REQUIRE(save.events_size() == 1);
    CHECK(save.events(0).type() == "STATE");
    CHECK(mission_json(mission_records::decode(save.mission())) == mission_json(job));
}

TEST_CASE("A terminal state remains visible through an in-flight write and a retry") {
    MissionCatalog catalog;
    REQUIRE(catalog.accept(request()));
    auto& job = *catalog.find("m1");
    REQUIRE(request_cancel(job, 1200) == Cancel::ClosedInQueue);
    catalog.publish(job, 1200, "operator", 0);
    CHECK_FALSE(catalog.find("m1"));
    REQUIRE(catalog.latest("m1"));
    CHECK(catalog.latest("m1")->state == "CANCELED");
    const auto first = mission_records::save(catalog.begin_batch().at("m1"));
    CHECK_FALSE(first.create_once());
    REQUIRE(catalog.latest("m1"));
    CHECK(catalog.latest("m1")->finished_at_ms == 1200);
    CHECK_FALSE(catalog.accept(request()));
    const auto retry = mission_records::save(catalog.begin_batch().at("m1"));
    CHECK(first.SerializeAsString() == retry.SerializeAsString());
    catalog.acknowledge("m1");
    CHECK_FALSE(catalog.has_writes());
    CHECK_FALSE(catalog.latest("m1"));
}

TEST_CASE("An older acknowledgement cannot erase newer changes or terminal proof") {
    MissionCatalog catalog;
    REQUIRE(catalog.accept(request()));
    auto& job = *catalog.find("m1");
    REQUIRE(assign(job, "R1", 1100));
    catalog.publish(job, 1100, "assigned", 0);
    const auto& first = catalog.begin_batch().at("m1");
    job.state = "RUNNING";
    catalog.publish(job, 1200, "", 0);
    job.state = "COMPLETED";
    job.finished_at_ms = 1300;
    catalog.publish(job, 1305, "", 77);
    CHECK(first.mission.state == "ASSIGNED");
    REQUIRE(catalog.latest("m1"));
    CHECK(catalog.latest("m1")->state == "COMPLETED");
    CHECK(catalog.begin_batch().at("m1").mission.state == "ASSIGNED");
    catalog.acknowledge("m1");
    REQUIRE(catalog.has_writes());
    const auto final = mission_records::save(catalog.begin_batch().at("m1"));
    CHECK(final.mission().dispatch_final_version() == 77);
    CHECK(final.mission().state() == "COMPLETED");
    REQUIRE(final.events_size() == 2);
    CHECK(nlohmann::json::parse(final.events(0).details_json()).at("state") == "RUNNING");
    CHECK(nlohmann::json::parse(final.events(1).details_json()).at("state") == "COMPLETED");
    catalog.acknowledge("m1");
    REQUIRE(catalog.last_visit("R1"));
    CHECK(catalog.last_visit("R1")->node == "B");
}

TEST_CASE("An unconfirmed write never blocks another ID in the next batch") {
    MissionCatalog catalog;
    for (const auto& id : {"first", "second"}) {
        REQUIRE(catalog.accept(request(id)));
        auto& job = *catalog.find(id);
        REQUIRE(request_cancel(job, 1200) == Cancel::ClosedInQueue);
        catalog.publish(job, 1200, "", 0);
        CHECK(catalog.begin_batch().contains(id));
    }
    catalog.acknowledge("second");
    CHECK(catalog.latest("first"));
    CHECK_FALSE(catalog.latest("second"));
}

TEST_CASE("Invalid recovery never replaces the live catalog with a partial queue") {
    MissionCatalog live;
    REQUIRE(live.accept(request("before")));
    db::ListActiveMissionsResponse snapshot;
    *snapshot.add_missions() = mission_records::create(request("valid")).mission();
    auto& record = *snapshot.add_missions();
    record = mission_records::create(request("invalid")).mission();
    auto body = nlohmann::json::parse(record.body_json());
    SECTION("wrong ID") { record.set_mission_id("other"); }
    SECTION("wrong map") { record.set_map_id("other"); }
    SECTION("wrong priority") { body["priority"] = "CUSTOM"; }
    SECTION("missing step") { body["stepStates"].erase(0); }
    SECTION("invalid current step") { body["currentStep"] = 4; }
    SECTION("fractional current step") { body["currentStep"] = 0.1; }
    SECTION("negative attempt") { body["stepStates"][0]["attempts"] = -1; }
    SECTION("duplicate ID") { *snapshot.add_missions() = snapshot.missions(0); }
    SECTION("malformed action") { body["steps"][0]["actions"] = {{"actionType", "lift"}}; }
    SECTION("active with final proof") { record.set_dispatch_final_version(5); }
    record.set_body_json(body.dump());
    CHECK_THROWS(live = mission_records::restore(snapshot));
    REQUIRE(live.queue().size() == 1);
    CHECK(live.queue().front()->id == "before");
}

TEST_CASE("Recovery preserves addressed work, busy robots and the last confirmed visit") {
    auto job = request();
    job.requested_robot_id = "R1";
    REQUIRE(assign(job, "R1", 1100));
    REQUIRE(request_cancel(job, 1200) == Cancel::NotifyDispatch);
    db::ListActiveMissionsResponse snapshot;
    *snapshot.add_missions() = mission_records::create(job).mission();
    auto visit = request("finished");
    visit.robot_id = "R1";
    visit.state = "COMPLETED";
    visit.finished_at_ms = 1050;
    *snapshot.add_last_completed_by_robot() = mission_records::create(visit).mission();
    auto catalog = mission_records::restore(snapshot);
    REQUIRE(catalog.find("m1"));
    CHECK(catalog.find("m1")->state == "CANCELING");
    CHECK(catalog.busy_robots().contains("R1"));
    CHECK(catalog.queue().empty());
    REQUIRE(catalog.last_visit("R1"));
    CHECK(catalog.last_visit("R1")->completed_at == 1050);
}

} // namespace
