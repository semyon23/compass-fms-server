#include "ControlCommandTable.hpp"
#include "fleet_dispatch.pb.h"

#include <catch2/catch_test_macros.hpp>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace {

namespace db = fms::database::v1;

std::string migration(const std::string& filename) {
    std::ifstream input{std::filesystem::path{FMS_MIGRATIONS_DIR} / filename};
    REQUIRE(input.good());
    std::ostringstream sql;
    sql << input.rdbuf();
    return sql.str();
}

db::ControlCommandRecord extension(const std::string& key, std::uint32_t count) {
    fms::dispatch::v1::ExtendMissionRequest request;
    request.set_mission_id("M");
    request.set_move_node_id("s0");
    request.set_revision(8);
    request.set_released_nodes(count);
    db::ControlCommandRecord row;
    row.set_command_id("planning/2/" + key);
    row.set_robot_id("R6");
    row.set_mission_id(request.mission_id());
    row.set_map_id("floor");
    row.set_map_version(7);
    row.set_kind(db::CONTROL_COMMAND_KIND_EXTEND_MISSION);
    row.set_move_node_id(request.move_node_id());
    row.set_revision(request.revision());
    row.set_request_proto(request.SerializeAsString());
    row.set_recovery_version(1);
    row.set_recovery_json(R"({"schema":"planning/2"})");
    return row;
}

TEST_CASE("Only a proven unsent command releases its logical revision", "[postgresql]") {
    const auto* connection_string = std::getenv("FMS_TEST_DATABASE_URL");
    if (!connection_string || !*connection_string) SKIP("Set FMS_TEST_DATABASE_URL to run the journal migration test");
    pqxx::connection connection{connection_string};
    pqxx::work tx{connection};
    tx.exec("CREATE TEMP TABLE missions (mission_id text PRIMARY KEY, robot_id text, dispatch_final_version bigint)");
    tx.exec("SET LOCAL search_path TO pg_temp");
    auto sql = migration("008_control_commands.sql");
    const std::string create = "CREATE TABLE control_commands";
    sql.replace(sql.find(create), create.size(), "CREATE TEMP TABLE control_commands");
    tx.exec(sql);
    tx.exec(migration("009_control_command_attempts.sql"));

    const auto first = extension("first", 3);
    const auto next = extension("next", 4);
    REQUIRE_FALSE(put_control_command(tx, first));
    tx.exec(migration("015_unsent_control_commands.sql"));
    CHECK_THROWS_AS(put_control_command(tx, next), ControlCommandConflict);
    CHECK_FALSE(cancel_unsent_command(tx, extension("first", 4)));
    CHECK_THROWS_AS(put_control_command(tx, next), ControlCommandConflict);
    SECTION("normal resolution cannot be reclassified") {
        REQUIRE(resolve_control_command(tx, first.command_id()));
        CHECK_FALSE(cancel_unsent_command(tx, first));
        CHECK_THROWS_AS(put_control_command(tx, next), ControlCommandConflict);
    }
    SECTION("a new decision can have a different release at the same revision") {
        REQUIRE(cancel_unsent_command(tx, first));
        REQUIRE(cancel_unsent_command(tx, first));
        REQUIRE_FALSE(put_control_command(tx, next));
        CHECK(put_control_command(tx, first));
        CHECK_THROWS_AS(put_control_command(tx, extension("third", 4)), ControlCommandConflict);
        const auto all = list_control_commands(tx, "R6", true, "M");
        REQUIRE(all.size() == 2);
        CHECK(all.front().resolved());
        CHECK(all.front().cancelled_before_send());
        CHECK_FALSE(all.back().cancelled_before_send());
        CHECK(list_control_commands(tx, "R6", false, "M").size() == 1);

        tx.exec("CREATE TEMP TABLE dispatch_execution_heads "
                "(mission_id text, robot_id text, version bigint, terminal boolean, uncertain boolean)");
        tx.exec("CREATE TEMP TABLE dispatch_add_receipts (mission_id text, attempt bigint)");
        tx.exec("INSERT INTO missions VALUES ('M','R6',5)");
        tx.exec("INSERT INTO dispatch_execution_heads VALUES ('M','R6',5,true,false)");
        tx.exec("INSERT INTO dispatch_add_receipts VALUES ('M',0)");
        db::CloseMissionCommandsRequest final;
        final.set_mission_id("M");
        final.set_robot_id("R6");
        final.set_dispatch_final_version(5);
        final.add_command_ids(next.command_id());
        close_mission_commands(tx, final);
        CHECK(list_control_commands(tx, "R6", false, "M").empty());
    }
    tx.abort();
}

} // namespace
