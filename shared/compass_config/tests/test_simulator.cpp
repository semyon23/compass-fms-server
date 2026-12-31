#include "Fixtures.hpp"
#include "compass_config/ConfigError.hpp"
#include "compass_config/FmsConfig.hpp"
#include "include/app/SimulatorConfig.hpp"

#include <catch2/catch_test_macros.hpp>

using namespace std::chrono_literals;
using compass_config::ConfigError;

using robot_simulation::load_simulator;

TEST_CASE("Simulator and Dispatch share one broker but use independent identities") {
    auto text = fixtures::read(FMS_EXAMPLE);
    fixtures::replace(text, "port: 1883", "port: 2884");
    fixtures::File server(text);
    std::filesystem::create_directory(server.directory / "credentials");
    std::ofstream(server.directory / "credentials/mqtt_simulator_password") << "robot-test\n";
    const auto config = load_simulator(SIMULATOR_EXAMPLE, server.path);
    const auto dispatch = compass_config::load_dispatch(server.path);
    REQUIRE(config.robots.size() == 2);
    CHECK(config.mqtt.port == 2884);
    CHECK(config.mqtt.port == dispatch.mqtt.port);
    CHECK(config.mqtt.host == dispatch.mqtt.host);
    CHECK(config.mqtt.client_id != dispatch.service.mqtt_client_id);
    CHECK(config.mqtt.password == "robot-test");
    CHECK(config.robots.front().name() == "1");
    CHECK(config.robots.back().initial_state.x == 3);
    CHECK(config.robots.back().initial_state.battery_soc == 65);
    CHECK(config.robots.front().publisher.max_state_interval == 30s);
    CHECK_THROWS_AS(compass_config::load_fms(SIMULATOR_EXAMPLE), ConfigError);
    CHECK_THROWS_AS(load_simulator(FMS_EXAMPLE, server.path), ConfigError);
}

TEST_CASE("Robot-specific sections replace whole common sections as before") {
    fixtures::File file(R"(
mqtt: {client_id: simulator}
initial_state: {x: 4, battery_soc: 14}
motion: {max_speed: 2.5}
publisher: {max_state_interval_ms: 4500}
behavior_tree: {xml_path: alternative.xml}
robots:
  - serial_number: 1
  - serial_number: "02"
    manufacturer: factory
    initial_state: {x: 10}
)");
    const auto config = load_simulator(file.path, FMS_EXAMPLE);
    REQUIRE(config.robots.size() == 2);
    CHECK(config.mqtt.port == 1883);
    CHECK(config.mqtt.password.empty());
    const auto& second = config.robots.back();
    CHECK(config.robots.front().initial_state.battery_soc == 14);
    CHECK(second.name() == "02");
    CHECK(second.identity.manufacturer == "factory");
    CHECK(second.initial_state.battery_soc == InitialStateConfig{}.battery_soc);
    CHECK(second.initial_state.x == 10);
    CHECK(second.motion.max_speed == 2.5);
    CHECK(second.publisher.max_state_interval == 4500ms);
    CHECK(second.behavior_tree.xml_path == "alternative.xml");
}

TEST_CASE("Simulator rejects malformed robot lists, duplicate keys and invalid intervals") {
    for (const auto* text : {"robots: {}", "robots: [{}]", "robots: [{serial_number: ''}]",
                             "robots: [{serial_number: 1, serial_number: 2}]",
                             "robots: [{serial_number: 1, motion: 7}]",
                             "robots: [{serial_number: 1, simulation: {tick_period_ms: 0}}]",
                             "robots: [{serial_number: 1, initial_state: {battery_soc: 101}}]",
                             "robots: [{serial_number: 1, publisher: {min_state_interval_ms: 41000}}]",
                             "mqtt: {port: 65536}\nrobots: [{serial_number: 1}]"}) {
        CAPTURE(text);
        fixtures::File file(std::string("mqtt: {client_id: test}\n") + text);
        CHECK_THROWS_AS(load_simulator(file.path, FMS_EXAMPLE), ConfigError);
    }
}

TEST_CASE("Invalid simulator credentials are not echoed by the adapter") {
    fixtures::File file("mqtt: {password: [private-input]}\nrobots: []");
    try {
        (void)load_simulator(file.path, FMS_EXAMPLE);
        FAIL("bad password accepted");
    } catch (const ConfigError& e) {
        CHECK_FALSE(std::string(e.what()).contains("private-input"));
    }
}

TEST_CASE("Robot profile cannot override the broker, embed passwords or reuse the Dispatch ID") {
    for (const auto* mqtt : {"host: other", "port: 1884", "password: secret", "client_id: fleet_dispatch"}) {
        fixtures::File file(std::string("mqtt: {") + mqtt + "}\nrobots: [{serial_number: 1}]");
        CHECK_THROWS_AS(load_simulator(file.path, FMS_EXAMPLE), ConfigError);
    }
}

TEST_CASE("A simulator connecting to a remote broker needs its own credentials") {
    auto site = compass_config::load_fms(FMS_EXAMPLE);
    site.mqtt.tcp.host = "broker.example";
    fixtures::File server(compass_config::serialize_fms(site));
    fixtures::File anonymous("mqtt: {client_id: simulator, username: ''}\nrobots: [{serial_number: 1}]");
    CHECK_THROWS_AS(load_simulator(anonymous.path, server.path), ConfigError);
    CHECK_THROWS_AS(load_simulator(SIMULATOR_EXAMPLE, server.path), ConfigError);
}
