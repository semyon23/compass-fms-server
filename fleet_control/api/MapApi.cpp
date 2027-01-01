#include "MapApi.hpp"
#include <algorithm>
#include <charconv>
#include <limits>
#include "api/MapApplicationJson.hpp"
#include <nlohmann/json.hpp>
#include <random>
#include <spdlog/spdlog.h>
#include "api/ApiCommon.hpp"
#include "api_json.hpp"
#include <format>
#include "maps/Connectivity.hpp"
#include "maps/MapValidation.hpp"

namespace dbv1 = fms::database::v1;
using Control = dbv1::ControlStorage::Stub;
using Registry = dbv1::RobotRegistry::Stub;
using nlohmann::json;
namespace planning = fleet_control::planning;

namespace {

HttpResponse map_busy(const HttpRequest& req) {
    return error_response(req, http::status::conflict, "TRAFFIC_ACTIVE",
                          "map is in use, being edited or awaiting reconciliation");
}

constexpr const char* kRecordFields[] = {"id", "name", "version", "pgmDataUrl", "createdAt", "updatedAt", "mapInstanceId", "zoneSet"};
constexpr const char* kLists[] = {"waypoints", "edges", "stations", "zones", "assignedRobots"};

bool is_record_field(const std::string& key) {
    return std::ranges::find(kRecordFields, key) != std::end(kRecordFields);
}

// map-xxxxxx, как генерирует фронт
std::string new_map_id() {
    static std::mt19937 random{std::random_device{}()};
    static constexpr char kChars[] = "abcdefghijklmnopqrstuvwxyz0123456789";
    std::uniform_int_distribution<size_t> pick(0, sizeof(kChars) - 2);
    std::string id = "map-";
    for (int i = 0; i < 6; ++i) {
        id += kChars[pick(random)];
    }
    return id;
}

HttpResponse invalid_map(const HttpRequest& req, const MapCheck& check) {
    json body{{"code", "INVALID_MAP"},
              {"message", check.errors.front()},
              {"details", {{"errors", check.errors}, {"warnings", check.warnings},
                           {"issues", planning::map_issues_json(check.issues)}}}};
    return json_response(req, http::status::bad_request, body.dump());
}

HttpResponse version_conflict(const HttpRequest& req, uint32_t current_version) {
    json body{{"code", "VERSION_CONFLICT"},
              {"message", "the map was saved by someone else, reload it"},
              {"details", {{"currentVersion", current_version}}}};
    return json_response(req, http::status::conflict, body.dump());
}

HttpResponse maps_loading(const HttpRequest& req) {
    return error_response(req, http::status::service_unavailable, "UNAVAILABLE", "maps are loading, try again later");
}

MapCheck check_for_save(DraftMap& graph, const std::string& id, std::uint64_t version, const json& document) {
    auto result = planning::inspect_map({id, version, 0}, document);
    auto& check = result.check;
    if (check.errors.empty()) {
        graph = read_draft(id, 0, document);
        const auto warnings = result.candidate
            ? planning::environment::connectivity_warnings(result.candidate->network())
            : planning::environment::draft_warnings(graph);
        check.warnings.insert(check.warnings.end(), warnings.begin(), warnings.end());
    }
    return std::move(check);
}

HttpResponse confirmation_required(const HttpRequest& req, const MapCheck& check) {
    json body{{"code", "CONFIRMATION_REQUIRED"},
              {"message", "saving this map has consequences; repeat with ?force=true to save anyway"},
              {"details", {{"warnings", check.warnings}, {"issues", planning::map_issues_json(check.issues)}}}};
    return json_response(req, http::status::conflict, body.dump());
}

}  // namespace

MapApi::MapApi(Services& services, MapStore& maps, Journal& journal, ApiRouter& router)
    : services_(services), maps_(maps), journal_(journal) {
    router.add_route(http::verb::get, "/api/fms/maps/{id}/application",
        [this](const HttpRequest& req, const PathParams& params) { return application(req, params.at("id")); });
    router.add_route(http::verb::post, "/api/fms/maps",
        [this](const HttpRequest& req, const PathParams&) { return create_map(req); });
    router.add_route(http::verb::patch, "/api/fms/maps/{id}",
        [this](const HttpRequest& req, const PathParams& params) { return update_map(req, params.at("id")); });
    router.add_route(http::verb::delete_, "/api/fms/maps/{id}",
        [this](const HttpRequest& req, const PathParams& params) { return delete_map(req, params.at("id")); });
}

asio::awaitable<HttpResponse> MapApi::application(const HttpRequest& req, std::string map_id) {
    if (!maps_.loaded() || maps_.uncertain(map_id) || maps_.editing(map_id)) co_return maps_loading(req);
    const auto* saved = maps_.find(map_id);
    if (!saved) co_return error_response(req, http::status::not_found, "MAP_NOT_FOUND", "Map not found");
    const auto instance = maps_.instance(map_id);
    if (instance.empty()) co_return maps_loading(req);
    if (const auto expected = query_param(req, "expectedMapInstanceId"); expected && *expected != instance)
        co_return error_response(req, http::status::conflict, "INVALID_STATE", "Map was replaced");
    if (const auto requested = query_param(req, "version")) {
        std::uint32_t version{};
        const auto* end = requested->data() + requested->size();
        const auto parsed = std::from_chars(requested->data(), end, version);
        if (parsed.ec != std::errc{} || parsed.ptr != end || !version)
            co_return error_response(req, http::status::bad_request, "INVALID_INPUT", "Invalid map version");
        if (version != saved->version) co_return version_conflict(req, saved->version);
    }
    const auto result = planning::map_application_json(map_id, instance, maps_.application(map_id));
    auto response = json_response(req, http::status::ok, result.dump());
    response.set(http::field::cache_control, "no-store");
    co_return response;
}

// ==================================================================== POST /maps

asio::awaitable<HttpResponse> MapApi::create_map(const HttpRequest& req) {
    if (!maps_.loaded()) {
        co_return maps_loading(req);
    }
    auto body = parse_object(req);
    if (!body) {
        co_return error_response(req, http::status::bad_request, "INVALID_INPUT", "body must be a JSON object");
    }

    FieldErrors errors;
    std::string map_id = string_field(*body, "id", errors);
    std::string name = string_field(*body, "name", errors);
    std::string image = string_field(*body, "pgmDataUrl", errors);
    if (!errors.contains("id") && !map_id.empty() && !valid_id(map_id)) {
        errors["id"] = "1-64 characters: letters, digits, - or _ (the mapId robots use)";
    }
    require(name, "name", errors);
    if (!errors.empty()) {
        co_return invalid_input(req, errors);
    }
    if (map_id.empty()) {
        map_id = new_map_id();
    }

    // Документ — тело как есть, без полей записи; пустые списки — []
    json document = *body;
    for (const char* key : kRecordFields) {
        document.erase(key);
    }
    for (const char* key : kLists) {
        if (!document.contains(key)) {
            document[key] = json::array();
        }
    }
    DraftMap graph;
    auto check = check_for_save(graph, map_id, 1, document);
    if (!check.errors.empty()) co_return invalid_map(req, check);
    auto& warnings = check.warnings;
    if (!warnings.empty() && query_param(req, "force") != "true") {
        co_return confirmation_required(req, check);
    }

    auto lease = maps_.edit(map_id);
    if (!lease) co_return map_busy(req);
    dbv1::CreateMapRequest create;

    create.mutable_map()->set_map_id(map_id);
    create.mutable_map()->set_name(name);
    create.mutable_map()->set_body_json(document.dump());
    create.mutable_map()->set_image(image);
    dbv1::CreateMapResponse created;
    grpc::Status status = co_await services_.call<&Control::PrepareAsyncCreateMap>(*services_.control, create, created);
    if (!status.ok()) {
        if (status.error_code() != grpc::StatusCode::ALREADY_EXISTS) maps_.reconcile(map_id);
        co_return grpc_error(req, status);   // ALREADY_EXISTS → 409
    }

    spdlog::info("[map_api] map {} created: {} nodes, {} edges", map_id, graph.nodes.size(), graph.edges.size());
    maps_.put(created.map(), std::move(graph), std::move(document));

    journal_.add("SYSTEM", {"MAP_SAVED", {{"mapId", map_id}, {"version", created.map().version()},
                                          {"forced", query_param(req, "force") == "true"}}});
    dbv1::MapRecord record = created.map();
    record.set_image(image);   // база возвращает запись без картинки
    co_return json_response(req, http::status::created, map_json(record, true).dump());
}

// ==================================================================== PATCH /maps/{id}

asio::awaitable<HttpResponse> MapApi::update_map(const HttpRequest& req, std::string map_id) {

    auto lease = maps_.edit(map_id);
    if (!lease || (maps_.can_edit && !maps_.can_edit(map_id))) co_return map_busy(req);

    if (!maps_.loaded()) {
        co_return maps_loading(req);
    }
    auto body = parse_object(req);
    if (!body) {
        co_return error_response(req, http::status::bad_request, "INVALID_INPUT", "body must be a JSON object");
    }

    FieldErrors errors;
    auto version = body->find("version");
    if (version == body->end() || !version->is_number_unsigned() || *version == 0 ||
        *version > std::numeric_limits<std::uint32_t>::max()) {
        errors["version"] = "required: the version of the map you loaded";
    }
    if (body->contains("name") && (!(*body)["name"].is_string() || (*body)["name"].get<std::string>().empty())) {
        errors["name"] = "must be a non-empty string";
    }
    std::string image = string_field(*body, "pgmDataUrl", errors);
    if (!errors.empty()) {
        co_return invalid_input(req, errors);
    }
    const auto expected_version = version->get<uint32_t>();

    dbv1::GetMapRequest get;
    get.set_map_id(map_id);
    dbv1::GetMapResponse current;
    grpc::Status status = co_await services_.call<&Control::PrepareAsyncGetMap>(*services_.control, get, current);
    if (!status.ok()) {
        co_return grpc_error(req, status);   // NOT_FOUND → 404
    }
    if (body->contains("mapInstanceId") && body->at("mapInstanceId") != current.map().map_instance_id())
        co_return error_response(req, http::status::conflict, "INVALID_STATE", "Map was replaced");
    if (current.map().version() != expected_version) {
        co_return version_conflict(req, current.map().version());
    }

    // Присланные поля документа заменяют прежние целиком, остальное — как было
    json document = json::parse(current.map().body_json(), nullptr, false);
    if (!document.is_object()) {
        co_return error_response(req, http::status::conflict, "INVALID_MAP", "Cannot merge a malformed map");
    }
    for (const auto& [key, value] : body->items()) {
        if (!is_record_field(key)) {
            document[key] = value;
        }
    }
    DraftMap graph;
    auto check = check_for_save(graph, map_id, std::uint64_t{expected_version} + 1, document);
    if (!check.errors.empty()) co_return invalid_map(req, check);
    auto& warnings = check.warnings;
    auto losing = co_await robots_losing_node(map_id, graph);
    auto& [robots_status, robot_warnings] = losing;
    if (!robots_status.ok()) {
        co_return grpc_error(req, robots_status);
    }
    warnings.insert(warnings.end(), robot_warnings.begin(), robot_warnings.end());
    if (!warnings.empty() && query_param(req, "force") != "true") {
        co_return confirmation_required(req, check);
    }

    dbv1::UpdateMapRequest update;

    update.mutable_map()->set_map_id(map_id);
    update.mutable_map()->set_map_instance_id(current.map().map_instance_id());
    update.mutable_map()->set_name(body->contains("name") ? (*body)["name"].get<std::string>() : current.map().name());
    update.mutable_map()->set_body_json(document.dump());
    update.set_expected_version(expected_version);
    if (body->contains("pgmDataUrl")) {
        update.set_new_image(image);   // null → "" — картинку убрали
    }
    dbv1::UpdateMapResponse updated;
    status = co_await services_.call<&Control::PrepareAsyncUpdateMap>(*services_.control, update, updated);
    if (!status.ok()) maps_.reconcile(map_id);
    if (status.error_code() == grpc::StatusCode::ABORTED) {
        co_return co_await conflict_with_current(req, map_id);   // сохранили, пока мы ждали ответа базы
    }
    if (!status.ok()) {
        co_return grpc_error(req, status);
    }

    maps_.put(updated.map(), std::move(graph), std::move(document));

    journal_.add("SYSTEM", {"MAP_SAVED", {{"mapId", map_id}, {"version", updated.map().version()},
                                      {"forced", query_param(req, "force") == "true"}}});
    spdlog::info("[map_api] map {} saved, version {}", map_id, updated.map().version());

    dbv1::MapRecord record = updated.map();
    record.set_image(update.has_new_image() ? update.new_image() : current.map().image());
    co_return json_response(req, http::status::ok, map_json(record, true).dump());
}


asio::awaitable<HttpResponse> MapApi::conflict_with_current(const HttpRequest& req, const std::string& map_id) {
    dbv1::GetMapRequest get;
    get.set_map_id(map_id);
    dbv1::GetMapResponse current;
    grpc::Status status = co_await services_.call<&Control::PrepareAsyncGetMap>(*services_.control, get, current);
    if (!status.ok()) {
        co_return grpc_error(req, status);
    }
    co_return version_conflict(req, current.map().version());
}

// ==================================================================== DELETE /maps/{id}

asio::awaitable<HttpResponse> MapApi::delete_map(const HttpRequest& req, std::string map_id) {

    auto lease = maps_.edit(map_id);
    if (!lease) co_return map_busy(req);
    if (!maps_.loaded()) co_return maps_loading(req);
    const auto instance = maps_.instance(map_id);
    if (instance.empty()) co_return error_response(req, http::status::not_found, "NOT_FOUND", "Map not found");
    if (maps_.removal_blockers) {
        const auto ids = maps_.removal_blockers(map_id);
        if (!ids.empty()) {
            const json body{{"code", "INVALID_STATE"}, {"message", "Robots or missions still use this map"},
                            {"details", {{"ids", ids}}}};
            co_return json_response(req, http::status::conflict, body.dump());
        }
    }
    if (maps_.can_edit && !maps_.can_edit(map_id)) co_return map_busy(req);
    dbv1::DeleteMapRequest remove;
    remove.set_map_id(map_id);
    remove.set_map_instance_id(instance);
    const auto version = maps_.find(map_id)->version;
    if (query_param(req, "expectedMapInstanceId").value_or(instance) != instance ||
        query_param(req, "expectedMapVersion").value_or(std::to_string(version)) != std::to_string(version))
        co_return error_response(req, http::status::conflict, "INVALID_STATE", "Reload the map");
    remove.set_expected_version(version);
    dbv1::DeleteMapResponse removed;
    const auto status = co_await services_.call<&Control::PrepareAsyncDeleteMap>(*services_.control, remove, removed);
    if (!status.ok()) {
        if (status.error_code() != grpc::StatusCode::FAILED_PRECONDITION) maps_.reconcile(map_id);
        co_return grpc_error(req, status);   // NOT_FOUND → 404
    }
    maps_.remove(map_id);

    journal_.add("SYSTEM", {"MAP_DELETED", {{"mapId", map_id}}});

    spdlog::info("[map_api] map {} deleted", map_id);
    co_return json_response(req, http::status::no_content, "");
}

// ==================================================================== последствия сохранения

asio::awaitable<std::pair<grpc::Status, std::vector<std::string>>> MapApi::robots_losing_node(const std::string& map_id, const DraftMap& graph) {
    dbv1::ListRobotsRequest list;
    dbv1::ListRobotsResponse robots;
    grpc::Status status = co_await services_.call<&Registry::PrepareAsyncListRobots>(*services_.registry, list, robots);
    std::vector<std::string> warnings;
    for (const auto& robot : robots.robots()) {
        if (!robot.has_status() || !robot.status().has_pose() || robot.status().pose().map_id() != map_id) {
            continue;
        }
        const std::string& node = robot.status().last_node_id();
        if (!node.empty() && !graph.find_node(node)) {
            warnings.push_back(std::format("robot {} stands on node {}, which is removed: it will have to be "
                                           "placed on a node again", robot.spec().robot_id(), node));
        }
    }
    co_return std::pair{status, warnings};
}
