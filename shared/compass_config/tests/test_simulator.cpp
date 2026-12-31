#include "Fixtures.hpp"
#include "compass_config/ConfigError.hpp"
#include "compass_config/FmsConfig.hpp"
#include "include/app/config_loader.hpp"

#include <catch2/catch_test_macros.hpp>

using namespace std::chrono_literals;
using compass_config::ConfigError;

TEST_CASE("Simulator loads its existing unversioned robot configuration") {
    const auto config = ConfigLoader::load(SIMULATOR_ORIGINAL);
    REQUIRE_FALSE(config.robots.empty());
    CHECK_FALSE(config.robots.front().name().empty());
    CHECK(config.mqtt.port > 0);
}

TEST_CASE("Simulator example stays separate from the FMS schema") {
    const auto config = ConfigLoader::load(SIMULATOR_EXAMPLE);
    REQUIRE(config.robots.size() == 2);
    CHECK(config.mqtt.port == 1883);
    CHECK(config.mqtt.password.empty());
    CHECK(config.robots.front().name() == "1");
    CHECK(config.robots.back().initial_state.x == 3);
    CHECK(config.robots.back().initial_state.battery_soc == 65);
    CHECK(config.robots.front().publisher.max_state_interval == 30s);
    CHECK_THROWS_AS(compass_config::load_fms(SIMULATOR_EXAMPLE), ConfigError);
    CHECK_THROWS_AS(ConfigLoader::load(FMS_EXAMPLE), ConfigError);
}

TEST_CASE("Robot-specific sections replace whole common sections as before") {
    fixtures::File file(R"(
mqtt: {host: localhost, port: 1884, username: robot, password: test}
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
    const auto config = ConfigLoader::load(file.path);
    REQUIRE(config.robots.size() == 2);
    CHECK(config.mqtt.port == 1884);
    CHECK(config.mqtt.password == "test");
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
        fixtures::File file(text);
        CHECK_THROWS_AS(ConfigLoader::load(file.path), ConfigError);
    }
}

TEST_CASE("Invalid simulator credentials are not echoed by the adapter") {
    fixtures::File file("mqtt: {password: [private-input]}\nrobots: []");
    try {
        (void)ConfigLoader::load(file.path);
        FAIL("bad password accepted");
    } catch (const ConfigError& e) {
        CHECK_FALSE(std::string(e.what()).contains("private-input"));
    }
}
