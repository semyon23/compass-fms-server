#include "Fixtures.hpp"
#include "compass_config/ConfigError.hpp"
#include "compass_config/Startup.hpp"
#include <catch2/catch_test_macros.hpp>

using namespace compass_config;
namespace fs = std::filesystem;

namespace {
Startup options(Program program, std::initializer_list<const char*> args) {
    return startup(program, {args.begin(), args.size()});
}
}

TEST_CASE("Default and explicit service configurations use the same path rules") {
    for (auto service : {Program::Control, Program::Database, Program::Dispatch}) {
        CHECK(startup(service, {}).config == installed_file);
        const auto args = options(service, {"--check-config", "--config", "my dir/fms.yaml"});
        CHECK(args.check_only);
        CHECK(args.config == "my dir/fms.yaml");
        CHECK_THROWS_AS(options(service, {"--config"}), ConfigError);
        CHECK_THROWS_AS(options(service, {"--config", "--check-config"}), ConfigError);
        CHECK_THROWS_AS(options(service, {"--config", "a", "--config", "b"}), ConfigError);
        CHECK_THROWS_AS(options(service, {"--mqtt-port", "1234"}), ConfigError);
        CHECK_THROWS_AS(options(service, {"--fms-config", "x"}), ConfigError);
    }
}

TEST_CASE("Only the simulator accepts a separate robot profile") {
    const auto args = options(Program::Simulator, {"--config", "robot.yaml", "--fms-config", "fms.yaml"});
    CHECK(args.config == "robot.yaml");
    CHECK(args.fms_config == "fms.yaml");
    CHECK(options(Program::Control, {"--trace-missions", "M1,M2"}).trace_missions == "M1,M2");
    CHECK_THROWS_AS(options(Program::Dispatch, {"--trace-missions", "X"}), ConfigError);
}

TEST_CASE("Client, listener and health check addresses distinguish wildcards and IPv6") {
    const ServiceEndpoint grpc{"0.0.0.0", {"database.local", 25308}};
    CHECK(address(grpc.client) == "database.local:25308");
    CHECK(listener(grpc) == "0.0.0.0:25308");
    CHECK(address({"::1", 25308}) == "[::1]:25308");
    CHECK(gateway_probe({"::", 9080, "/mqtt"}) == "[::1]:9080");
    CHECK(gateway_probe({"0.0.0.0", 18080, "/mqtt"}) == "127.0.0.1:18080");
}

TEST_CASE("The existing controller retains its own speed, battery threshold and extra radius") {
    const auto defaults = load_control(FMS_EXAMPLE).service.legacy.value_or(LegacyControl{});
    CHECK(defaults.low_battery_percent == 15);
    CHECK(defaults.default_speed_mps == 1);
    CHECK(defaults.traffic_margin_m == 0.05);
    auto text = fixtures::read(FMS_EXAMPLE);
    fixtures::replace(text, "fleet_control:", "fleet_control:\n  legacy: {low_battery_percent: 17, traffic_margin_m: 0.07, default_speed_mps: 1.4}");
    auto config = parse_fms(text);
    const auto migrated = parse_fms(serialize_fms(config));
    REQUIRE(migrated.control.legacy);
    CHECK(migrated.control.legacy->low_battery_percent == 17);
    CHECK(migrated.control.legacy->default_speed_mps == 1.4);
    CHECK(migrated.control.legacy->traffic_margin_m == 0.07);
    CHECK(migrated.control.traffic.minimum_robot_gap_m == 0.30);
    config.control.legacy->default_speed_mps = 0;
    CHECK_THROWS_AS(validate(config), ConfigError);
}

TEST_CASE("Authentication files are independent and malformed passwords stay out of errors") {
    fixtures::File server;
    const auto credentials = server.directory / "credentials";
    fs::create_directory(credentials);
    CHECK_THROWS_AS(password(server.path, Credential::Dispatch), ConfigError);
    std::ofstream(credentials / "mqtt_dispatch_password") << "  spaces preserved  \r\n";
    CHECK(password(server.path, Credential::Dispatch) == "  spaces preserved  ");
    CHECK_THROWS_AS(password(server.path, Credential::Simulator), ConfigError);
    for (const auto* bad : {"", "\n", "sensitive\nsecond-line"}) {
        std::ofstream(credentials / "mqtt_dispatch_password") << bad;
        try {
            (void)password(server.path, Credential::Dispatch);
            FAIL("bad password accepted");
        } catch (const ConfigError& e) {
            CHECK_FALSE(std::string(e.what()).contains("sensitive"));
        }
    }
}

TEST_CASE("libpq receives quoted connection parameters and exactly one secret source") {
    fixtures::File server;
    const auto credentials = server.directory / "credentials";
    fs::create_directory(credentials);
    const Postgres database{{"db.local", 5544}, "site", "fms"};
    CHECK_THROWS_AS(postgres_connection(database, server.path), ConfigError);
    std::ofstream(credentials / "postgresql_password") << "a'b\\c\n";
    const auto connection = postgres_connection(database, server.path);
    CHECK(connection == R"(host='db.local' port=5544 dbname='site' user='fms' password='a\'b\\c')");
    std::ofstream(credentials / "postgresql_passfile") << "test\n";
    CHECK_THROWS_AS(postgres_connection(database, server.path), ConfigError);
    fs::remove(credentials / "postgresql_password");
    const auto passfile = credentials / "postgresql_passfile";
    fs::permissions(passfile, fs::perms::owner_read | fs::perms::group_read);
    CHECK_THROWS_AS(postgres_connection(database, server.path), ConfigError);
    fs::permissions(passfile, fs::perms::owner_read | fs::perms::owner_write);
    fs::resize_file(passfile, 0);
    CHECK_THROWS_AS(postgres_connection(database, server.path), ConfigError);
    std::ofstream(passfile) << "test\n";
    CHECK(postgres_connection(database, server.path).contains(" passfile="));
}

TEST_CASE("All three processes and readiness checks agree on custom ports and timeouts") {
    auto site = load_fms(FMS_EXAMPLE);
    site.database.grpc.client.port = 15102;
    site.database.http.client.port = 18102;
    site.dispatch.grpc.client.port = 15101;
    site.control.http.client.port = 18103;
    site.gateway.port = 18180;
    site.control.monitoring.state_timeout = std::chrono::milliseconds(17777);
    site.control.monitoring.order_ack_timeout = std::chrono::milliseconds(1234);
    site.control.monitoring.connection_timeout = std::chrono::milliseconds(27777);
    fixtures::File file(serialize_fms(site));
    const auto db = load_database(file.path);
    const auto dispatch = load_dispatch(file.path);
    const auto control = load_control(file.path);
    CHECK(address(control.database) == listener(db.service.grpc));
    CHECK(address(dispatch.database) == listener(db.service.grpc));
    CHECK(listener(db.service.http) == "127.0.0.1:18102");
    CHECK(address(control.dispatch) == listener(dispatch.service.grpc));
    CHECK(listener(control.service.http) == "127.0.0.1:18103");
    CHECK(gateway_probe(control.gateway) == "127.0.0.1:18180");
    CHECK(control.service.monitoring.state_timeout == dispatch.monitoring.state_timeout);
    CHECK(dispatch.monitoring.order_ack_timeout.count() == 1234);
    CHECK(dispatch.monitoring.connection_timeout.count() == 27777);
}

TEST_CASE("Anonymous Dispatch is restricted to the private loopback broker") {
    auto site = load_fms(FMS_EXAMPLE);
    site.mqtt.tcp.host = "::1";
    CHECK_THROWS_AS(validate(site), ConfigError);
    site.mqtt.tcp.host = "127.0.0.1";
    site.dispatch.mqtt_username.clear();
    CHECK_NOTHROW(validate(site));
    site.mqtt.tcp.host = "broker.example";
    CHECK_THROWS_AS(validate(site), ConfigError);
}

TEST_CASE("Session deadlines must be representable by the steady clock") {
    auto site = load_fms(FMS_EXAMPLE);
    site.control.monitoring.order_ack_timeout = std::chrono::milliseconds::max();
    CHECK_THROWS_AS(validate(site), ConfigError);
    site.control.monitoring.order_ack_timeout = std::chrono::seconds(1);
    site.control.monitoring.connection_timeout = std::chrono::milliseconds::max();
    CHECK_THROWS_AS(validate(site), ConfigError);
}
