#include "api/ConfigApi.hpp"
#include "compass_config/ConfigError.hpp"

#include <boost/asio/co_spawn.hpp>
#include <boost/asio/use_awaitable.hpp>

#include <chrono>
#include <utility>

namespace fleet_control::settings {
namespace {
using nlohmann::json;

std::int64_t now_ms() {
    using namespace std::chrono;
    return duration_cast<milliseconds>(system_clock::now().time_since_epoch()).count();
}

struct Result {
    http::status status{http::status::ok};
    json error;
    Report report{};
};

Result failure(http::status status, const char* code, const char* message) {
    return {status, {{"code", code}, {"message", message}, {"details", json::object()}}};
}

Result unavailable() {
    return failure(http::status::service_unavailable, "RELOAD_REQUIRED", "Read the configuration before retrying");
}

Result forbidden() {
    return failure(http::status::forbidden, "FORBIDDEN", "Configuration write access required");
}

Result rejected(const compass_config::ConfigError& error, const ConfigEditor& editor,
                const compass_config::FmsConfig& active) {
    using compass_config::Error;
    if (error.field == "authorization") return forbidden();
    if (error.kind == Error::Conflict && error.field == "revision") {
        auto result = failure(http::status::conflict, "VERSION_CONFLICT", "Reload the current configuration");
        result.error["details"]["savedVersion"] = editor.read(active, {}).saved.revision;
        return result;
    }
    const bool maintenance = error.kind == Error::Conflict;
    if (!maintenance && error.kind != Error::Field) return unavailable();
    auto result = maintenance
        ? failure(http::status::conflict, "MAINTENANCE_REQUIRED", "Safe stop has not been verified")
        : failure(http::status::bad_request, "INVALID_INPUT", "Invalid configuration change");
    auto key = error.field;
    if (key.starts_with("fleet_control.") && !key.starts_with("fleet_control.http."))
        key = key.substr(key.rfind('.') + 1);
    if (!parameters(active).contains(key) && key != "rollbackVersion" && key != "reset") key = "changes";
    result.error["details"][key] = result.error.at("message");
    return result;
}

// This coroutine owns its input. It never references the map sessions or the HTTP request.
asio::awaitable<Result> access_file(ConfigEditor editor, compass_config::FmsConfig active,
                                    std::string auth, std::optional<std::string> body) {
    if (!body) co_return Result{http::status::ok, {}, editor.read(active, auth)};
    if (!editor.authorized(auth)) co_return forbidden();
    const auto edit = parse_edit(*body);
    if (!edit) co_return failure(http::status::bad_request, "INVALID_INPUT", "Invalid configuration request");
    try {
        co_return Result{http::status::ok, {}, editor.save(active, auth, *edit)};
    } catch (const compass_config::ConfigError& error) {
        co_return rejected(error, editor, active);
    }
}

HttpResponse response(const HttpRequest& request, http::status status, const json& body) {
    auto output = json_response(request, status, body.dump());
    output.set(http::field::cache_control, "no-store");
    return output;
}
} // namespace

ConfigApi::ConfigApi(ApiRouter& router, std::filesystem::path file, compass_config::FmsConfig active,
                     Publish publish)
    : editor_(std::move(file)), active_(std::move(active)), publish_(std::move(publish)),
      publication_{now_ms(), {}} {
    for (auto method : {http::verb::get, http::verb::patch})
        router.add_route(method, "/api/fms/config",
                         [this](const HttpRequest& req, const PathParams&) { return handle(req); });
}

void ConfigApi::publish(const Report& report) {
    const auto previous = parameters(active_);
    const auto at = now_ms();
    for (const auto& [key, field] : parameters(report.active))
        if (field.value != previous.at(key).value) publication_.updated_ms[key] = at;
    publish_(compass_config::control_settings(report.active), report.replan);
    active_ = report.active;
}

asio::awaitable<HttpResponse> ConfigApi::handle(const HttpRequest& request) {
    if (writing_) {
        const auto busy = failure(http::status::conflict, "WRITE_IN_PROGRESS", "Read again after the pending save");
        co_return response(request, busy.status, busy.error);
    }
    std::string auth;
    if (request.count(http::field::authorization) == 1) {
        const auto header = request[http::field::authorization];
        auth.assign(header.data(), header.size());
    }
    std::optional<std::string> body;
    if (request.method() == http::verb::patch) body = request.body();
    const bool write = body.has_value();
    if (write) writing_ = true;
    Result result;
    try {
        result = co_await asio::co_spawn(files_, access_file(editor_, active_, std::move(auth), std::move(body)),
                                         asio::use_awaitable);
        if (result.report.changed) publish(result.report);
    } catch (const std::exception&) {
        result = unavailable();
    }
    if (write) writing_ = false;
    if (result.status != http::status::ok) co_return response(request, result.status, result.error);
    co_return response(request, result.status, config_json(result.report, publication_));
}

} // namespace fleet_control::settings
