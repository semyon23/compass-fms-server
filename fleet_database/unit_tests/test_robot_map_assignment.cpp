#include "EventTable.hpp"
#include "MapTable.hpp"
#include "OperatorCommandTable.hpp"
#include "MissionTable.hpp"
#include "RegistryGuard.hpp"
#include "RobotTable.hpp"

#include <catch2/catch_test_macros.hpp>
#include <nlohmann/json.hpp>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace {

void migrate(pqxx::work& tx, const std::string& filename) {
    std::ifstream input{std::filesystem::path{FMS_MIGRATIONS_DIR} / filename};
    REQUIRE(input.good());
    std::ostringstream sql;
    sql << input.rdbuf();
    auto script = sql.str();
    const std::string create = "CREATE TABLE ";
    for (auto pos = script.find(create); pos != std::string::npos; pos = script.find(create, pos + 1))
        script.replace(pos, create.size(), "CREATE TEMP TABLE ");
    tx.exec(script);
}

template<class Action>
void rejected(const std::string& reason, Action action) {
    try {
        action();
        FAIL("Unexpected success: " << reason);
    } catch (const registry::Conflict& error) {
        CHECK(error.code == reason);
    }
}

dbv1::MapRecord floor_map(const std::string& id) {
    dbv1::MapRecord map;
    map.set_map_id(id);
    map.set_name(id);
    map.set_body_json(R"({"assignedRobots":["historical"]})");
    map.set_image("image");
    return map;
}

TEST_CASE("Assignment rows are private and the event cursor survives redelivery", "[postgresql]") {
    const auto* url = std::getenv("FMS_TEST_DATABASE_URL");
    if (!url || !*url) SKIP("Set FMS_TEST_DATABASE_URL for the mission history test");
    pqxx::connection connection{url};
    pqxx::work tx{connection};
    tx.exec("CREATE TEMP TABLE robots (robot_id text, assigned_map_id text)");
    tx.exec("SET LOCAL search_path TO pg_temp");
    migrate(tx, "005_missions.sql");
    tx.exec("ALTER TABLE missions ADD COLUMN dispatch_final_version bigint");
    tx.exec("CREATE TEMP TABLE events (id bigserial, at timestamptz, source text, type text, "
            "mission_id text, robot_id text, alarm_id text, details jsonb)");
    dbv1::MissionRecord job;
    job.set_mission_id("m1");
    job.set_map_id("floor");
    job.set_state("QUEUED");
    job.set_body_json(R"({"missionRevision":2,"_assignmentCandidates":[{"robotId":"R1"}]})");
    job.mutable_created_at()->set_seconds(1);
    job.mutable_updated_at()->set_seconds(2);
    dbv1::SaveMissionRequest change;
    auto* event = change.add_events();
    event->set_type("WAIT_STARTED");
    event->mutable_at()->set_seconds(2);
    event->set_details_json(R"({"assignmentAttemptId":"m1/1","registrationId":"first"})");
    REQUIRE(save_mission(tx, job));
    insert_mission_events(tx, "m1", change.events());
    CHECK_FALSE(save_mission(tx, job));
    using nlohmann::json;
    CHECK(json::parse(select_mission(tx, "m1").value().body_json()).contains("_assignmentCandidates"));
    CHECK_FALSE(json::parse(select_display_mission(tx, "m1").value().body_json()).contains("_assignmentCandidates"));
    CHECK_FALSE(json::parse(select_missions(tx, {}).at(0).body_json()).contains("_assignmentCandidates"));
    tx.exec("INSERT INTO events (at, source, type, mission_id, details) "
            "SELECT now(), 'MISSION', 'WAIT_CHANGED', 'm1', '{}'::jsonb FROM generate_series(1,1000)");
    EventFilter page;
    page.mission_id = "m1";
    page.limit = 1000;
    const auto first = select_events(tx, page);
    REQUIRE(first.size() == 1000);
    page.before_id = first.back().id + 1;
    const auto overlap = select_events(tx, page);
    REQUIRE(overlap.size() == 2);
    CHECK(overlap.front().id == first.back().id);
    CHECK(json::parse(overlap.back().json).at("registrationId") == "first");
    CHECK(select_mission_events(tx, "m1", 50).empty());
}

TEST_CASE("Operator requests are claimed once and action evidence only advances the journal", "[postgresql]") {
    const auto* url = std::getenv("FMS_TEST_DATABASE_URL");
    if (!url || !*url) SKIP("Set FMS_TEST_DATABASE_URL for the operator command test");
    pqxx::connection connection{url};
    pqxx::work tx{connection};
    tx.exec("CREATE TEMP TABLE events (at timestamptz, source text, type text, robot_id text, details jsonb)");
    tx.exec("SET LOCAL search_path TO pg_temp");
    migrate(tx, "017_operator_commands.sql");

    using operator_commands::execute;
    using Report = dbv1::OperatorActionReport;
    using nlohmann::json;
    dbv1::OperatorCommandRequest request;
    auto* entry = request.mutable_reserve();
    entry->set_robot_id("R6");
    entry->set_registration_id("registration");
    entry->set_operation("POSITION");
    entry->set_request_id("request");
    entry->set_command_id("op-first");
    entry->set_parameters_json(R"({"nodeId":"B"})");
    auto first = execute(tx, request);
    REQUIRE(first.created());
    CHECK(json::parse(first.command_json()).at("completedAt").is_null());
    entry->set_command_id("op-second");
    entry->set_parameters_json(R"({"nodeId":"C"})");
    auto duplicate = execute(tx, request);
    REQUIRE_FALSE(duplicate.created());
    CHECK(duplicate.command_json() == first.command_json());
    CHECK(json::parse(duplicate.parameters_json()).at("nodeId") == "B");

    auto* report = request.mutable_report();
    report->set_robot_id("R6");
    report->set_registration_id("registration");
    report->set_operation("POSITION");
    report->set_command_id("op-first");
    report->mutable_at()->set_seconds(1234);
    auto apply = [&](Report::Outcome outcome) {
        report->set_outcome(outcome);
        return json::parse(execute(tx, request).command_json());
    };
    SECTION("completion can be the first reported state") {
        CHECK(apply(Report::SENT).at("acknowledgedAt").is_null());
        report->set_state_header_id(7);
        const auto done = apply(Report::SUCCEEDED);
        REQUIRE(done.at("commandStatus") == "SUCCEEDED");
        CHECK(done.at("acknowledgedAt") == done.at("completedAt"));
        CHECK(apply(Report::UNKNOWN) == done);
        CHECK(apply(Report::FAILED) == done);
        return;
    }
    SECTION("known refusal cannot be undone by late evidence") {
        CHECK(apply(Report::REJECTED).at("commandStatus") == "REJECTED");
        report->set_state_header_id(1);
        CHECK(apply(Report::SUCCEEDED).at("commandStatus") == "REJECTED");
        return;
    }
    CHECK(apply(Report::UNKNOWN).at("commandStatus") == "UNKNOWN");
    CHECK(apply(Report::SUCCEEDED).at("commandStatus") == "UNKNOWN");
    report->set_state_header_id(0);
    report->set_registration_id("other");
    CHECK(execute(tx, request).command_json().empty());
    report->set_registration_id("registration");
    auto acknowledged = apply(Report::ACKNOWLEDGED);
    REQUIRE(acknowledged.at("commandStatus") == "ACKNOWLEDGED");
    CHECK(acknowledged.at("state").at("headerId") == 0);
    CHECK(apply(Report::ACKNOWLEDGED) == acknowledged);
    CHECK(apply(Report::SENT).at("commandStatus") == "ACKNOWLEDGED");
    report->set_state_header_id(1);
    report->set_reason_code("ACTION_FAILED");
    const auto failed = apply(Report::FAILED);
    REQUIRE(failed.at("commandStatus") == "FAILED");
    CHECK_FALSE(failed.at("completedAt").is_null());
    CHECK(apply(Report::SUCCEEDED) == failed);
    request.set_request_id("request");
    CHECK(json::parse(execute(tx, request).command_json()) == failed);
    request.set_command_id("op-first");
    CHECK(json::parse(execute(tx, request).command_json()) == failed);
    CHECK(tx.exec("SELECT count(*) FROM events")[0][0].as<int>() == 5);
    CHECK(tx.exec("SELECT count(*) FROM events WHERE type='POSITION'")[0][0].as<int>() == 1);
}

TEST_CASE("Working maps survive edits and protect registration boundaries", "[postgresql]") {
    const auto* url = std::getenv("FMS_TEST_DATABASE_URL");
    if (!url || !*url) SKIP("Set FMS_TEST_DATABASE_URL for the registration migration test");
    pqxx::connection connection{url};
    pqxx::work tx{connection};
    tx.exec("CREATE TEMP TABLE isolated_registry_test (id integer)");
    tx.exec("SET LOCAL search_path TO pg_temp");
    for (const auto* file : {"001_robots.sql", "002_robot_status.sql", "003_robot_availability.sql",
                             "004_maps.sql", "005_missions.sql", "008_control_commands.sql",
                             "009_control_command_attempts.sql", "013_control_final_version.sql"})
        migrate(tx, file);
    tx.exec("INSERT INTO robots(robot_id,manufacturer,serial_number) VALUES ('old','K','0')");
    tx.exec("INSERT INTO maps(map_id,name,body) VALUES ('A','A','{}')");
    tx.exec(R"(INSERT INTO robot_status(robot_id,status) VALUES ('old','{"robotId":"old","pose":{"mapId":"A"}}'))");
    migrate(tx, "016_robot_map_assignment.sql");
    migrate(tx, "018_factsheet_revision.sql");
    const auto old = select_robot(tx, "old").value();
    REQUIRE_FALSE(old.spec().registration_id().empty());
    CHECK(old.status().registration_id() == old.spec().registration_id());
    CHECK_FALSE(old.spec().has_assigned_map_id());
    rejected("MAP_NOT_ASSIGNED", [&] { registry::check_request(tx, "A", R"({"requestedRobotId":"old"})"); });
    const auto a = select_map(tx, "A").value();
    REQUIRE_FALSE(a.map_instance_id().empty());
    const auto b = insert_map(tx, floor_map("B"));
    REQUIRE(b.map_instance_id() != a.map_instance_id());

    dbv1::RobotSpec input;
    input.set_robot_id("R6");
    input.set_manufacturer("K");
    input.set_serial_number("6");
    rejected("INVALID_INPUT", [&] { insert_robot(tx, input); });
    input.set_assigned_map_id("missing");
    rejected("MAP_NOT_FOUND", [&] { insert_robot(tx, input); });
    CHECK_FALSE(select_robot(tx, "R6"));
    input.set_assigned_map_id("A");
    const auto robot = insert_robot(tx, input);
    REQUIRE(robot.has_assigned_at());
    CHECK(select_robot(tx, "R6")->spec().assigned_map_id() == "A");
    CHECK(select_robots(tx, false).size() == 2);
    CHECK(select_map(tx, "A")->version() == a.version());

    SECTION("Stale clients cannot assign a replacement robot or use a recreated map") {
        const auto request = R"({"requestedRobotId":"R6"})";
        registry::check_request(tx, "A", request, robot.registration_id(), a.map_instance_id(), "1");
        rejected("REGISTRATION_CHANGED", [&] { registry::check_request(tx, "A", request, "old"); });
        rejected("INVALID_STATE", [&] { registry::check_request(tx, "A", request, {}, b.map_instance_id()); });
        rejected("INVALID_STATE", [&] { registry::check_request(tx, "A", request, {}, {}, "2"); });
        rejected("INVALID_STATE", [&] { registry::check_map_removal(tx, "B", b.map_instance_id(), 2); });
    }

    SECTION("Assignment requires confirmation of the exact pending set") {
        registry::check_request(tx, "A", R"({"requestedRobotId":"R6"})");
        tx.exec(R"(INSERT INTO missions(mission_id,map_id,state,priority,body,created_at,updated_at)
                    VALUES ('M1','A','QUEUED',3,'{"requestedRobotId":"R6","confirmedSkips":2}',now(),now()),
                           ('auto','A','QUEUED',1,'{}',now(),now()))");
        dbv1::UpdateRobotRequest change;
        *change.mutable_spec() = robot;
        change.mutable_spec()->set_name("new name");
        change.mutable_spec()->set_assigned_map_id("B");
        rejected("CONFIRMATION_REQUIRED", [&] { update_robot(tx, change); });
        CHECK(select_robot(tx, "R6")->spec().name().empty());
        change.add_confirmed_mission_ids("M1");
        tx.exec(R"(INSERT INTO missions(mission_id,map_id,state,priority,body,created_at,updated_at)
                    VALUES ('M2','A','QUEUED',2,'{"requestedRobotId":"R6"}',now(),now()))");
        rejected("CONFIRMATION_REQUIRED", [&] { update_robot(tx, change); });
        change.add_confirmed_mission_ids("M2");
        const auto assigned = update_robot(tx, change).value();
        CHECK(assigned.assigned_map_id() == "B");
        CHECK(assigned.registration_id() == robot.registration_id());
        rejected("REGISTRATION_CHANGED", [&] { update_robot(tx, change); });
        rejected("MAP_MISMATCH", [&] { registry::check_request(tx, "A", R"({"requestedRobotId":"R6"})"); });
        rejected("ADDRESSED_MISSIONS", [&] { registry::check_removal(tx, "R6", robot.registration_id()); });
        const auto waiting = select_display_mission(tx, "M1").value();
        CHECK(waiting.state() == "QUEUED");
        CHECK(waiting.robot_id().empty());
        CHECK(nlohmann::json::parse(waiting.body_json()).at("waitingReason") == "MAP_MISMATCH");
        CHECK_FALSE(nlohmann::json::parse(select_mission(tx, "M1")->body_json()).contains("waitingReason"));
        change.clear_confirmed_mission_ids();
        *change.mutable_spec() = assigned;
        change.mutable_spec()->set_assigned_map_id("A");
        REQUIRE(update_robot(tx, change));
        const auto body = nlohmann::json::parse(select_display_mission(tx, "M1")->body_json());
        CHECK_FALSE(body.contains("waitingReason"));
        CHECK(body.at("confirmedSkips") == 2);
        tx.exec("UPDATE missions SET state='CANCELED'");
        registry::check_removal(tx, "R6", robot.registration_id());
    }

    SECTION("Reusing an ID does not reuse observations or passports") {
        fms::v1::RobotStatus status;
        status.set_robot_id("R6");
        status.set_registration_id(robot.registration_id());
        save_robot_status(tx, status);
        REQUIRE(save_factsheet(tx, "R6", "{}", 200));
        REQUIRE(save_factsheet(tx, "R6", R"({"headerId":1})", 200, 21));
        REQUIRE(save_factsheet(tx, "R6", R"({"headerId":2})", 200, 22));
        CHECK_FALSE(save_factsheet(tx, "R6", "{}", 201, 21));
        CHECK_FALSE(save_factsheet(tx, "R6", "{}", 200, 22));
        CHECK(save_factsheet(tx, "R6", R"({"headerId":2})", 200, 22));
        CHECK(select_factsheet(tx, "R6")->revision() == 22);
        REQUIRE(select_factsheet(tx, "R6")->registration_id() == robot.registration_id());
        registry::check_removal(tx, "R6", robot.registration_id());
        REQUIRE(set_robot_deleting(tx, "R6"));
        REQUIRE(delete_robot(tx, "R6") == DeleteResult::Deleted);
        const auto next = insert_robot(tx, input);
        CHECK(next.registration_id() != robot.registration_id());
        CHECK_FALSE(select_robot(tx, "R6")->has_status());
        CHECK_FALSE(select_factsheet(tx, "R6"));
        rejected("REGISTRATION_CHANGED", [&] { save_robot_status(tx, status); });
        rejected("REGISTRATION_CHANGED", [&] { registry::check_removal(tx, "R6", robot.registration_id()); });
    }

    SECTION("Map replacement invalidates deletion and a bound map is protected without telemetry") {
        dbv1::UpdateRobotRequest change;
        *change.mutable_spec() = old.spec();
        change.mutable_spec()->set_assigned_map_id("B");
        REQUIRE(update_robot(tx, change));
        rejected("INVALID_STATE", [&] { registry::check_map_removal(tx, "B", b.map_instance_id()); });
        *change.mutable_spec() = select_robot(tx, "old")->spec();
        change.mutable_spec()->set_assigned_map_id("A");
        REQUIRE(update_robot(tx, change));
        CHECK(update_map(tx, b, b.version(), {}).map.map_instance_id() == b.map_instance_id());
        CHECK(select_map(tx, "B")->image() == "image");
        registry::check_map_removal(tx, "B", b.map_instance_id());
        REQUIRE(delete_map(tx, "B"));
        CHECK(insert_map(tx, floor_map("B")).map_instance_id() != b.map_instance_id());
        rejected("INVALID_STATE", [&] { registry::check_map_removal(tx, "B", b.map_instance_id()); });
    }

    SECTION("Movement and uncertain commands prohibit a map change") {
        dbv1::UpdateRobotRequest change;
        *change.mutable_spec() = robot;
        change.mutable_spec()->set_assigned_map_id("B");
        fms::v1::RobotStatus status;
        status.set_robot_id("R6");
        status.set_registration_id(robot.registration_id());
        status.set_driving(true);
        save_robot_status(tx, status);
        rejected("ROBOT_BUSY", [&] { update_robot(tx, change); });
        status.set_driving(false);
        save_robot_status(tx, status);
        tx.exec("INSERT INTO control_commands(command_id,robot_id,mission_id,map_id,map_version,kind,move_node_id,revision,payload) "
                "VALUES ('unknown','R6','M1','A',1,1,'',0,'x')");
        rejected("INVALID_STATE", [&] { update_robot(tx, change); });
    }
}

} // namespace
