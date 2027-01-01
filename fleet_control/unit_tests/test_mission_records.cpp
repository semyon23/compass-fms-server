#include "missions/MissionTrace.hpp"
#include "unit_tests/MissionFixture.hpp"
#include "missions/MissionCreations.hpp"
#include "missions/MissionLifecycle.hpp"
#include "missions/MissionRecords.hpp"
#include "missions/Visits.hpp"

#include <boost/asio/co_spawn.hpp>
#include <boost/asio/use_future.hpp>
#include <catch2/catch_test_macros.hpp>
#include <future>
#include <stdexcept>

namespace {
namespace db = fms::database::v1;
using mission_fixture::request;
using namespace mission_lifecycle;

TEST_CASE("One exchange visit survives private checkpoint storage and a failed pickup") {
    using nlohmann::json;
    auto job = request();
    auto& actions = job.steps.front().actions;
    actions = json::parse(R"([
        {"actionType":"drop","actionParameters":[{"key":"loadId","value":"001"}]},
        {"actionType":"pick","actionParameters":[{"key":"loadId","value":"002"}]}])");
    const auto original = job;
    REQUIRE(visits::exchange_error(job.steps.front()).empty());
    visits::prepare(job);
    job.step_states.resize(job.steps.size());
    REQUIRE(job.steps.size() == 3);
    REQUIRE(job.steps.at(1).exchange_pick);
    const auto saved = mission_records::create(job, "ctrl");
    auto restored = mission_records::decode(saved.mission());
    REQUIRE(restored.steps.size() == 3);
    CHECK(same_request(restored, original));
    const auto drop = restored.steps.at(0).actions.at(0).at("actionId");
    const auto pick = restored.steps.at(1).actions.at(0).at("actionId");
    CHECK(drop != pick);
    restored.current_step = 1;
    restored.step_states[0].state = "COMPLETED";
    restored.step_states[0].actions.push_back({{"actionId", drop}, {"actionType", "drop"}, {"status", "FINISHED"}});
    restored.step_states[1].state = "FAILED";
    restored.step_states[1].actions.push_back({{"actionId", pick}, {"actionType", "pick"}, {"status", "FAILED"}});
    const auto view = mission_json(restored);
    CHECK_FALSE(view.contains("_execution"));
    CHECK(view.at("currentStep") == 0);
    CHECK(view.at("steps").size() == 2);
    CHECK(view.at("steps").at(0).at("actions").at(1).at("actionId") == pick);
    const auto& results = view.at("stepStates").at(0).at("actions");
    CHECK(results.at(0).at("status") == "FINISHED");
    CHECK(results.at(1).at("status") == "FAILED");
    CHECK(visits::index(restored, 2) == 1);
}

TEST_CASE("Requeue keeps the external order and starts a distinct assignment attempt") {
    auto input = request();
    input.trace.source = "MES";
    input.trace.external_order = "00042";
    input.trace.due_at = "2027-01-02T10:00:00Z";
    input.requested_robot_id = "R1";
    mission_trace::enqueue(input, 1000);
    const auto initial = mission_records::create(input, "ctrl-5");
    REQUIRE(initial.events_size() == 2);
    CHECK(initial.events(1).type() == "WAIT_STARTED");
    CHECK(nlohmann::json::parse(initial.events(1).details_json()).at("instanceId") == "ctrl-5");
    MissionCatalog catalog;
    REQUIRE(catalog.accept(mission_records::decode(initial.mission())));
    auto& job = *catalog.find("m1");
    job.priority = 2;
    catalog.publish(job, 1050, {}, 0);
    CHECK(job.queued_at() == 1000);
    mission_trace::wait(job, "REQUESTED_ROBOT_BUSY", 1100);
    catalog.record_trace(job, 1100);
    REQUIRE(assign(job, "R1", 1200));
    job.trace.registration = "first";
    catalog.publish(job, 1200, {}, 0);
    const auto attempt = job.trace.attempt_id;
    REQUIRE_FALSE(attempt.empty());
    CHECK_FALSE(job.trace.wait);
    REQUIRE(return_unstarted(job));
    job.confirmed_skips = 2;
    catalog.publish(job, 1300, "returned", 0);
    CHECK(job.created_at_ms == 1000);
    CHECK(job.queued_at() == 1300);
    CHECK(job.confirmed_skips == 0);
    CHECK(job.trace.attempt_id.empty());
    CHECK(job.trace.registration.empty());
    CHECK(job.requested_robot_id == "R1");
    REQUIRE(job.trace.wait);
    CHECK(job.trace.wait->since == 1300);
    REQUIRE(assign(job, "R1", 1400));
    job.trace.registration = "second";
    catalog.publish(job, 1400, {}, 0);
    CHECK(job.trace.attempt_id != attempt);
    const auto saved = mission_records::save(catalog.begin_batch().at("m1"));
    const auto restored = mission_records::decode(saved.mission());
    CHECK(restored.trace.attempts == 2);
    CHECK(restored.trace.external_order == "00042");
    CHECK(restored.trace.due_at == input.trace.due_at);
    CHECK(restored.trace.source == "MES");
    CHECK(restored.queued_at() == 1300);
    std::vector<std::string> waits;
    for (const auto& event : saved.events())
        if (event.type().starts_with("WAIT_")) waits.push_back(event.type());
    const std::vector<std::string> expected{"WAIT_CHANGED", "WAIT_ENDED", "WAIT_STARTED", "WAIT_ENDED"};
    CHECK(waits == expected);
}

TEST_CASE("Order evidence is linked to the registration and recorded once per change") {
    auto job = request();
    REQUIRE(assign(job, "R1", 1100));
    job.trace.registration = "first";
    job.trace.map_instance = "map-A";
    job.trace.map_version = 7;
    for (const auto* outcome : {"ORDER_SENT", "ORDER_UNKNOWN", "ORDER_ACCEPTED"}) {
        const auto before = job;
        job.trace.command = {{"outcome", outcome}, {"orderId", "m1-s0"}, {"orderUpdateId", 1}};
        mission_trace::refresh_wait(job, 1200);
        const auto history = mission_trace::history(&before, job, {});
        REQUIRE_FALSE(history.empty());
        const auto& event = history.back();
        CHECK(event.type == outcome);
        CHECK(event.details.at("registrationId") == "first");
        CHECK(event.details.at("mapVersion") == 7);
        CHECK(event.details.at("assignmentAttemptId") == job.trace.attempt_id);
        CHECK(event.details.at("orderUpdateId") == 1);
        CHECK(mission_trace::history(&job, job, {}).empty());
    }
    CHECK_FALSE(job.trace.wait);
}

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
