#include "Fixtures.hpp"
#include "compass_config/FmsConfig.hpp"
#include "compass_config/ConfigError.hpp"
#include <catch2/catch_test_macros.hpp>
#include <limits>

using namespace compass_config;
using namespace std::chrono_literals;

TEST_CASE("Server example supplies separate listener and client settings") {
    const auto config = load_fms(FMS_EXAMPLE);
    CHECK(config.revision == 1);
    CHECK(config.mqtt.tcp.port == 1883);
    CHECK(config.mqtt.websocket.port == 9001);
    CHECK(config.postgresql.server.port == 5432);
    CHECK(config.database.grpc.client.port == 5002);
    CHECK(config.database.http.client.port == 8002);
    CHECK(config.dispatch.grpc.client.port == 5001);
    CHECK(config.dispatch.mqtt_client_id == "fleet_dispatch");
    CHECK(config.control.http.client.port == 8003);
    CHECK(config.gateway.listen == "0.0.0.0");
    CHECK(config.gateway.port == 8080);
}

TEST_CASE("Typed settings separate base admission, assignment and command monitoring") {
    const auto control = load_fms(FMS_EXAMPLE).control;
    CHECK(control.traffic.base_length_m == 8);
    CHECK(control.traffic.start_position_tolerance_m == 0.30);
    CHECK(control.traffic.base_extension_threshold_m == 4);
    CHECK(control.traffic.pbs_max_branches == 256);
    CHECK_FALSE(control.traffic.planning_threads);
    CHECK(control.traffic.route_switch_margin == 1s);
    CHECK(control.traffic.planning_review_interval == 200ms);
    CHECK(control.missions.assignment_time_limit == 50ms);
    CHECK(control.missions.protection_after_wait == 60s);
    CHECK(control.missions.addressed_robot_warning == 300s);
    CHECK(control.monitoring.state_timeout == 30s);
    CHECK(control.monitoring.order_ack_timeout == 10s);
    CHECK(control.monitoring.connection_timeout == 60s);
}

TEST_CASE("Round trip preserves overrides and legitimate zero thresholds") {
    auto config = load_fms(FMS_EXAMPLE);
    config.mqtt.tcp.host = "broker.example.test";
    config.control.traffic.planning_threads = 3;
    config.control.traffic.minimum_robot_gap_m = 0;
    config.control.traffic.base_extension_threshold_m = 0;
    config.control.missions.protection_after_skips = 0;
    config.control.missions.protection_after_wait = 0s;
    config.control.automation.parking_idle_timeout = 0s;
    config.control.automation.clear_path = true;
    config.logging.planning_diagnostics = true;
    config.postgresql.username = "01234";
    const auto saved = serialize_fms(config);
    const auto restored = parse_fms(saved);
    CHECK(restored.postgresql.username == "01234");
    CHECK(restored.control.traffic.planning_threads == 3);
    CHECK(restored.control.automation.clear_path);
    CHECK(restored.control.missions.protection_after_skips == 0);
    CHECK(serialize_fms(restored) == saved);
}

TEST_CASE("Existing deployments inherit the start radius and preserve explicit overrides") {
    auto text = fixtures::read(FMS_EXAMPLE);
    fixtures::replace(text, "start_position_tolerance_m: 0.30", "");
    auto config = parse_fms(text);
    CHECK(config.control.traffic.start_position_tolerance_m == 0.30);
    for (double radius : {0., 0.12}) {
        config.control.traffic.start_position_tolerance_m = radius;
        CHECK(parse_fms(serialize_fms(config)).control.traffic.start_position_tolerance_m == radius);
    }
}

TEST_CASE("Omitted automatic actions default to disabled") {
    auto text = fixtures::read(FMS_EXAMPLE);
    for (const auto* key : {"clear_path: false", "auto_parking: false", "auto_charging: false"})
        fixtures::replace(text, key, "");
    const auto config = parse_fms(text);
    CHECK_FALSE(config.control.automation.clear_path);
    CHECK_FALSE(config.control.automation.auto_parking);
    CHECK_FALSE(config.control.automation.auto_charging);
}

TEST_CASE("Version 1 accepts all original names, explicit zero and enabled actions") {
    auto draft = fixtures::draft();
    fixtures::replace(draft, "CLEAR_PATH: false", "CLEAR_PATH: true");
    fixtures::replace(draft, "PARKING_IDLE_TIMEOUT_SEC: 60", "PARKING_IDLE_TIMEOUT_SEC: 0");
    const auto config = parse_fms(draft);
    CHECK(config.control.missions.assignment_time_limit == 50ms);
    CHECK(config.control.automation.clear_path);
    CHECK(config.control.automation.charging_interrupt_enabled);
    CHECK(config.control.automation.parking_idle_timeout == 0s);
    CHECK(config.control.automation.charging_interrupt_level == 50);
}

TEST_CASE("Neither schema accepts mixed spellings") {
    auto draft = fixtures::draft();
    fixtures::replace(draft, "CLEAR_PATH: false", "CLEAR_PATH: false\n    clear_path: true");
    CHECK_THROWS_AS(parse_fms(draft), ConfigError);
    auto current = fixtures::read(FMS_EXAMPLE);
    fixtures::replace(current, "clear_path: false", "CLEAR_PATH: true");
    CHECK_THROWS_AS(parse_fms(current), ConfigError);
}

TEST_CASE("Strict YAML checks types, keys, section shape and field relationships") {
    const auto example = fixtures::read(FMS_EXAMPLE);
    for (const auto& [key, replacement] : std::initializer_list<std::pair<std::string, std::string>>{
             {"schema_version: 2", "schema_version: 9"}, {"revision: 1", "revision: 0"},
             {"revision: 1", "revision: 1\nrevision: 2"}, {"revision: 1", "revision: -1"},
             {"logging:", "logging: []\nignored:"}, {"mqtt:", "mqtx:"},
             {"base_length_m: 8.0", "base_length_m: 0"}, {"base_length_m: 8.0", "base_length_m: .nan"},
             {"start_position_tolerance_m: 0.30", "start_position_tolerance_m: -0.01"},
             {"start_position_tolerance_m: 0.30", "start_position_tolerance_m: .inf"},
             {"base_extension_threshold_m: 4.0", "base_extension_threshold_m: 8.1"},
             {"pbs_max_branches: 256", "pbs_max_branches: 2.5"}, {"planning_threads: auto", "planning_threads: 0"},
             {"port: 1883", "port: 65536"}, {"port: 1883", "port: 0"}, {"port: 1883", "port: \"1883\""},
             {"host: \"127.0.0.1\"", "host: 0.0.0.0"}, {"host: \"127.0.0.1\"", "host: 127.0.0.999"},
             {"port: 8080", "port: 5001"}, {"port: 8003", "port: 8002"},
             {"mqtt_path: \"/mqtt\"", "mqtt_path: /api/secret"},
             {"clear_path: false", "clear_path: null"}, {"clear_path: false", "clear_path: yes"},
             {"auto_parking: false", "auto_parking: \"true\""},
             {"connection_timeout_ms: 60000", "connection_timeout_ms: 29000"},
             {"parking_idle_timeout_sec: 60", "parking_idle_timeout_sec: -1"},
             {"charging_interrupt_level: 50", "charging_interrupt_level: 101"},
             {"log_level: \"INFO\"", "log_level: \"UNKNOWN\""}, {"log_retention_days: 14", "log_retention_days: 0"}}) {
        DYNAMIC_SECTION(key << " -> " << replacement) {
            auto broken = example;
            fixtures::replace(broken, key, replacement);
            CHECK_THROWS_AS(parse_fms(broken), ConfigError);
        }
    }
}

TEST_CASE("Malformed and multiple documents fail without exposing contents") {
    for (auto text : {"", "[a, b]", "a: 1\n---\nb: 2", "token: [hidden-value", "a: &x [*x]"}) {
        try {
            (void)parse_fms(text);
            FAIL("bad document accepted");
        } catch (const ConfigError& e) {
            CHECK_FALSE(std::string(e.what()).contains("hidden-value"));
        }
    }
}

TEST_CASE("Error identifies the field without printing the submitted value") {
    auto example = fixtures::read(FMS_EXAMPLE);
    fixtures::replace(example, "pbs_max_branches: 256", "pbs_max_branches: private-input");
    try {
        (void)parse_fms(example);
        FAIL("bad number accepted");
    } catch (const ConfigError& e) {
        CHECK(e.field == "fleet_control.traffic.pbs_max_branches");
        CHECK_FALSE(std::string(e.what()).contains("private-input"));
    }
}

TEST_CASE("Programmatically changed nonfinite settings are rejected before serialization") {
    auto config = load_fms(FMS_EXAMPLE);
    config.control.traffic.minimum_robot_gap_m = std::numeric_limits<double>::infinity();
    CHECK_THROWS_AS(serialize_fms(config), ConfigError);
}

TEST_CASE("Startup views use the same endpoints on custom ports") {
    auto text = fixtures::read(FMS_EXAMPLE);
    fixtures::replace(text, "port: 5001", "port: 15001");
    fixtures::replace(text, "port: 5002", "port: 15002");
    fixtures::replace(text, "port: 1883", "port: 1884");
    fixtures::File file(text);
    const auto database = load_database(file.path);
    const auto dispatch = load_dispatch(file.path);
    const auto control = load_control(file.path);
    CHECK(database.service.grpc.client.port == 15002);
    CHECK(control.database.port == database.service.grpc.client.port);
    CHECK(dispatch.database.port == control.database.port);
    CHECK(dispatch.service.grpc.client.port == 15001);
    CHECK(control.dispatch.port == dispatch.service.grpc.client.port);
    CHECK(dispatch.mqtt.port == 1884);
    CHECK(dispatch.monitoring.order_ack_timeout == control.service.monitoring.order_ack_timeout);
    CHECK(control.revision == database.revision);
    CHECK(control.revision == dispatch.revision);
}

TEST_CASE("A draft with no optional automation switches keeps them disabled") {
    auto draft = fixtures::draft();
    for (const auto* key : {"CLEAR_PATH: false", "AUTO_PARKING: false", "AUTO_CHARGING: false"})
        fixtures::replace(draft, key, "");
    const auto settings = parse_fms(draft);
    CHECK_FALSE(settings.control.automation.clear_path);
    CHECK_FALSE(settings.control.automation.auto_parking);
    CHECK_FALSE(settings.control.automation.auto_charging);
    CHECK_THROWS_AS(parse_fms("schema_version: 1"), ConfigError);
    CHECK_THROWS_AS(parse_fms("schema_version: 1\nfleet_control: {}"), ConfigError);
}

TEST_CASE("A remote broker can reuse a local service port, a local broker cannot") {
    auto config = load_fms(FMS_EXAMPLE);
    config.mqtt.tcp.port = config.gateway.port;
    CHECK_THROWS_AS(validate(config), ConfigError);
    config.mqtt.tcp.host = "broker.warehouse.local";
    CHECK_NOTHROW(validate(config));
}

TEST_CASE("String identifiers that look like numbers require explicit quotes") {
    auto text = fixtures::read(FMS_EXAMPLE);
    fixtures::replace(text, "mqtt_client_id: \"fleet_dispatch\"", "mqtt_client_id: 123");
    CHECK_THROWS_AS(parse_fms(text), ConfigError);
    fixtures::replace(text, "mqtt_client_id: 123", "mqtt_client_id: \"123\"");
    CHECK(parse_fms(text).dispatch.mqtt_client_id == "123");
}

TEST_CASE("Version 1 rejects a missing required key even if all optional flags exist") {
    auto draft = fixtures::draft();
    fixtures::replace(draft, "ASSIGNMENT_TIME_LIMIT_MS: 50", "unknown: 50");
    CHECK_THROWS_AS(parse_fms(draft), ConfigError);
}
