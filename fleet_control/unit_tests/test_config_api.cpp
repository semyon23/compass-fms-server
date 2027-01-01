#include "api/ConfigApi.hpp"
#include "compass_config/ConfigError.hpp"

#include <boost/asio/co_spawn.hpp>
#include <boost/asio/use_future.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cstdlib>
#include <fstream>
#include <stdexcept>

namespace fleet_control::settings::test {
namespace {

namespace fs = std::filesystem;
using nlohmann::json;
constexpr auto token = "test-configuration-key-only-for-local-fixtures";
const std::string auth = std::string("Bearer ") + token;

struct Directory {
    fs::path path;
    Directory() {
        char pattern[] = "/tmp/fms-settings-XXXXXX";
        if (!::mkdtemp(pattern)) throw std::runtime_error("Cannot create isolated configuration");
        path = pattern;
    }
    ~Directory() {
        std::error_code ignored;
        fs::remove_all(path, ignored);
    }
};

struct Site {
    Directory root;
    fs::path file = root.path / "fms_config.yaml";
    ConfigEditor editor{file};
    compass_config::FmsConfig initial = compass_config::load_fms(FMS_CONFIG_EXAMPLE);

    Site() {
        fs::copy_file(FMS_CONFIG_EXAMPLE, file);
        fs::copy_file(FMS_CONFIG_EXAMPLE, root.path / "fms_config.example.yaml");
        fs::create_directory(root.path / "credentials");
        std::ofstream(root.path / "credentials/config_write_token") << token << '\n';
    }
};

json parameter(const json& response, const std::string& key) {
    for (const auto& field : response.at("parameters"))
        if (field.at("key") == key) return field;
    throw std::runtime_error("Missing field " + key);
}

HttpResponse request(ApiRouter& router, std::string body, std::string authorization = auth) {
    asio::io_context io;
    HttpRequest req{body.empty() ? http::verb::get : http::verb::patch, "/api/fms/config", 11};
    if (!authorization.empty()) req.set(http::field::authorization, authorization);
    req.body() = std::move(body);
    auto future = asio::co_spawn(io, router.route_request(req), asio::use_future);
    io.run();
    return future.get();
}

} // namespace

TEST_CASE("FMS settings require a server credential and reject stale browser writes") {
    Site site;
    ApiRouter router;
    int calls{};
    bool changed{};
    ConfigApi api{router, site.file, site.initial, [&](const auto& current, bool replan) {
        ++calls;
        changed = replan && current.service.traffic.base_length_m == 6;
    }};
    const auto body = R"({"expectedVersion":1,"changes":{"base_length_m":6}})";
    CHECK(request(router, body, "Bearer demo").result() == http::status::forbidden);
    CHECK(calls == 0);
    const auto response = request(router, body);
    REQUIRE(response.result() == http::status::ok);
    CHECK(response[http::field::cache_control] == "no-store");
    CHECK(changed);
    const auto stale = request(router, body);
    REQUIRE(stale.result() == http::status::conflict);
    CHECK(json::parse(stale.body()).at("details").at("savedVersion") == 2);
    CHECK(calls == 1);
    const auto view = json::parse(request(router, "", "").body());
    CHECK(view.at("canWrite") == false);
    CHECK_FALSE(view.contains("history"));
    CHECK(parameter(view, "base_length_m").at("active") == 6);
    CHECK(parameter(view, "base_extension_threshold_m").at("max") == 6);
    CHECK(view.dump().find("username") == std::string::npos);
    CHECK(response.body().find(token) == std::string::npos);
}

TEST_CASE("FMS settings reject ambiguous input and require explicit confirmation") {
    for (const auto* body : {
        R"({"expectedVersion":1,"changes":{"auto_parking":true,"auto_parking":false}})",
        R"({"expectedVersion":1,"changes":{"auto_parking":true},"actor":"admin"})",
        R"({"expectedVersion":1,"changes":{"auto_parking":null}})",
        R"({"expectedVersion":1,"changes":{"auto_parking":[]}})",
        R"({"expectedVersion":1.5,"changes":{"auto_parking":false}})",
        R"({"expectedVersion":1,"reset":true})",
        R"({"expectedVersion":2,"rollbackVersion":1,"confirm":false})",
        R"({"expectedVersion":2,"rollbackVersion":1,"reset":true,"confirm":true})"})
        CHECK_FALSE(parse_edit(body));
}

TEST_CASE("FMS settings validate the complete batch before writing any field") {
    Site site;
    ApiRouter router;
    ConfigApi api{router, site.file, site.initial, [](const auto&, bool) {}};
    for (const auto* changes : {R"("base_length_m":2)", R"("pbs_max_branches":0)",
            R"("planning_threads":0)", R"("mqtt.tcp.port":65536)", R"("mqtt.tcp.host":"0.0.0.0")",
            R"("auto_charging":"true")", R"("postgresql.username":"demo")", R"("logging.log_level":"FINE")",
            R"("planning_review_interval_ms":1.5)", R"("charging_interrupt_level":42)"}) {
        const auto body = std::string(R"({"expectedVersion":1,"changes":{"auto_parking":true,)") + changes + "}}";
        INFO(body);
        CHECK(request(router, body).result() == http::status::bad_request);
    }
    const auto blocked = request(router, R"({"expectedVersion":1,"changes":{"minimum_robot_gap_m":7,"auto_parking":true}})");
    CHECK(blocked.result() == http::status::conflict);
    CHECK(json::parse(blocked.body()).at("code") == "MAINTENANCE_REQUIRED");
    const auto start = request(router, R"({"expectedVersion":1,"changes":{"start_position_tolerance_m":0.5}})");
    CHECK(start.result() == http::status::conflict);
    CHECK(json::parse(start.body()).at("code") == "MAINTENANCE_REQUIRED");
    const auto current = compass_config::load_fms(site.file);
    CHECK(current.revision == 1);
    CHECK_FALSE(current.control.automation.auto_parking);
    CHECK_FALSE(fs::exists(site.file.string() + ".history"));
}

TEST_CASE("FMS settings distinguish pending connections from applied planning parameters") {
    Site site;
    const auto edit = parse_edit(R"({"expectedVersion":1,"changes":{"base_length_m":3,"base_extension_threshold_m":2,
        "mqtt.tcp.port":1884,"fleet_control.http.port":8044,"logging.planning_diagnostics":true}})").value();
    const auto result = site.editor.save(site.initial, auth, edit);
    CHECK(result.replan);
    CHECK(result.saved.revision == 2);
    CHECK(result.active.control.traffic.base_length_m == 3);
    CHECK(result.active.logging.planning_diagnostics);
    CHECK(result.active.mqtt.tcp.port == 1883);
    const auto view = config_json(result, {100, {{"base_length_m", 300}}});
    CHECK(view.at("activeVersion").is_null());
    CHECK(parameter(view, "base_length_m").at("appliedAt") == "1970-01-01T00:00:00.300Z");
    CHECK(parameter(view, "fleet_control.http.port").at("active") == 8003);
    CHECK(parameter(view, "fleet_control.http.port").at("gatewayReloadRequired") == true);
    CHECK(parameter(view, "mqtt.tcp.port").at("active").is_null());
    CHECK(parameter(view, "mqtt.tcp.port").at("restartRequired") == true);
    CHECK(parameter(view, "mqtt.tcp.port").at("saved") == 1884);
}

TEST_CASE("FMS settings rollback and reset create audited revisions and preserve credentials") {
    Site site;
    const auto apply = [&](const auto& active, std::string_view body) {
        return site.editor.save(active, auth, parse_edit(body).value());
    };
    auto first = apply(site.initial, R"({"expectedVersion":1,"changes":{"auto_parking":true}})");
    auto second = apply(first.active, R"({"expectedVersion":2,"changes":{"base_length_m":10}})");
    auto back = apply(second.active, R"({"expectedVersion":3,"rollbackVersion":2,"confirm":true})");
    CHECK(back.saved.revision == 4);
    CHECK(back.saved.control.traffic.base_length_m == 8);
    CHECK(back.saved.control.automation.auto_parking);
    auto reset = apply(back.active, R"({"expectedVersion":4,"reset":true,"confirm":true})");
    CHECK(reset.saved.revision == 5);
    CHECK_FALSE(reset.active.control.automation.auto_parking);
    CHECK(reset.saved.postgresql.username == site.initial.postgresql.username);
    auto same = apply(reset.active, R"({"expectedVersion":5,"reset":true,"confirm":true})");
    CHECK_FALSE(same.changed);
    REQUIRE(same.history.size() == 4);
    CHECK(same.history.back().action == Action::Reset);
    CHECK(same.history.at(2).action == Action::Rollback);
    CHECK(config_json(same, {100, {}}).dump().find(token) == std::string::npos);
}

TEST_CASE("FMS settings fail closed when the credential or history is unavailable") {
    Site site;
    const auto change = parse_edit(R"({"expectedVersion":1,"changes":{"auto_parking":true}})").value();
    fs::create_symlink(site.file, site.file.string() + ".history");
    CHECK_FALSE(site.editor.read(site.initial, auth).audit_complete);
    CHECK_THROWS_AS(site.editor.save(site.initial, auth, change), compass_config::ConfigError);
    fs::remove(site.root.path / "credentials/config_write_token");
    CHECK_FALSE(site.editor.read(site.initial, auth).writable);
    CHECK_THROWS_AS(site.editor.save(site.initial, auth, change), compass_config::ConfigError);
    CHECK(compass_config::load_fms(site.file).revision == 1);
}

} // namespace fleet_control::settings::test
