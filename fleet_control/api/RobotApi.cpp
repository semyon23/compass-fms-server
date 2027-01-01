#include "RobotApi.hpp"
#include "fleet/RobotMapPolicy.hpp"
#include "maps/MapStore.hpp"
#include "missions/MissionStore.hpp"
#include <algorithm>
#include <cctype>
#include <map>
#include <vector>
#include <nlohmann/json.hpp>
#include <spdlog/spdlog.h>
#include "api/ApiCommon.hpp"
#include "api_json.hpp"

namespace dbv1 = fms::database::v1;
using Registry = dbv1::RobotRegistry::Stub;
using nlohmann::json;

namespace {

void read_labels(const json& body, google::protobuf::Map<std::string, std::string>& labels, FieldErrors& errors) {
    auto it = body.find("labels");
    if (it == body.end() || it->is_null()) {
        return;
    }
    if (!it->is_object()) {
        errors["labels"] = "must be an object with string values";
        return;
    }
    for (const auto& [key, value] : it->items()) {
        if (!value.is_string()) {
            errors["labels"] = "must be an object with string values";
            return;
        }
        labels[key] = value.get<std::string>();
    }
}

bool replaced(const HttpRequest& req, const std::string& registration) {
    const auto expected = query_param(req, "expectedRegistrationId");
    return expected && *expected != registration;
}

std::string assigned_map(const json& body, FieldErrors& errors) {
    auto map = string_field(body, "assignedMapId", errors);
    if (map.find_first_not_of(" \t\r\n") == std::string::npos) errors["assignedMapId"] = "required";
    return map;
}

json change_summary(const dbv1::RobotSpec& original, const std::string& map, const json& ids) {
    return {{"robotId", original.robot_id()}, {"registrationId", original.registration_id()},
            {"configRevision", original.config_revision()}, {"from", original.assigned_map_id()},
            {"to", map}, {"missionIds", ids}, {"count", ids.size()}};
}

bool read_confirmation(const json& body, const dbv1::RobotSpec& original, dbv1::UpdateRobotRequest& update) {
    const auto it = body.find("confirmMapChange");
    if (it == body.end()) return true;
    if (!it->contains("missionIds")) return false;
    const auto& ids = it->at("missionIds");
    if (!ids.is_array() || *it != change_summary(original, update.spec().assigned_map_id(), ids)) return false;
    for (const auto& id : ids) {
        if (!id.is_string()) return false;
        update.add_confirmed_mission_ids(id.get<std::string>());
    }
    return true;
}

HttpResponse update_error(const HttpRequest& req, const grpc::Status& status,
                          const dbv1::RobotSpec& original, const std::string& map) {
    const auto info = json::parse(status.error_details(), nullptr, false);
    if (!info.is_object() || info.value("code", "") != "CONFIRMATION_REQUIRED")
        return grpc_error(req, status);
    const json body{{"code", "CONFIRMATION_REQUIRED"}, {"message", status.error_message()},
                    {"details", change_summary(original, map, info.at("ids"))}};
    return json_response(req, http::status::conflict, body.dump());
}

}  // namespace

RobotApi::RobotApi(Services& services, FleetSync& sync, AvailabilityTracker& availability, MapStore& maps,
                   MissionStore& missions, Journal& journal, ApiRouter& router)
    : services_(services),
      sync_(sync),
      availability_(availability),
      maps_(maps),
      missions_(missions),
      journal_(journal) {

    router.add_route(http::verb::post, "/api/fms/robots",
        [this](const HttpRequest& req, const PathParams&) { return create_robot(req); });
    router.add_route(http::verb::patch, "/api/fms/robots/{id}",
        [this](const HttpRequest& req, const PathParams& params) { return update_robot(req, params.at("id")); });

    router.add_route(http::verb::delete_, "/api/fms/robots/{id}",
    [this](const HttpRequest& req, const PathParams& params) { return delete_robot(req, params.at("id")); });
}

// ==================================================================== POST /robots

asio::awaitable<HttpResponse> RobotApi::create_robot(const HttpRequest& req) {
    auto body = parse_object(req);
    if (!body) {
        co_return error_response(req, http::status::bad_request, "INVALID_INPUT", "body must be a JSON object");
    }

    FieldErrors errors;
    dbv1::RobotSpec spec;
    spec.set_robot_id(string_field(*body, "id", errors));
    spec.set_assigned_map_id(assigned_map(*body, errors));
    spec.set_name(string_field(*body, "name", errors));
    spec.set_manufacturer(string_field(*body, "manufacturer", errors));
    spec.set_serial_number(string_field(*body, "serialNumber", errors));
    read_labels(*body, *spec.mutable_labels(), errors);
    if (!errors.contains("id") && !valid_id(spec.robot_id())) {
        errors["id"] = "required: 1-64 characters, letters, digits, - or _";
    }
    require(spec.manufacturer(), "manufacturer", errors);
    require(spec.serial_number(), "serialNumber", errors);
    if (!errors.empty()) {
        co_return invalid_input(req, errors);
    }

    dbv1::CreateRobotRequest create;
    *create.mutable_spec() = spec;
    dbv1::CreateRobotResponse created;
    grpc::Status status = co_await services_.call<&Registry::PrepareAsyncCreateRobot>(*services_.registry, create, created);
    if (!status.ok()) {
        co_return grpc_error(req, status);
    }
    spdlog::info("[robot_api] robot {} registered ({} / {})", spec.robot_id(), spec.manufacturer(), spec.serial_number());

    dbv1::RobotRecord record;
    *record.mutable_spec() = created.spec();
    availability_.on_robot(record);   // C-4b: availability есть сразу — по контракту она не null
    if (const auto* value = availability_.current(spec.robot_id())) *record.mutable_availability() = *value;
    journal_.add("ROBOT", {"REGISTERED", {{"manufacturer", spec.manufacturer()}, {"serialNumber", spec.serial_number()},
                  {"registrationId", created.spec().registration_id()}, {"assignedMapId", created.spec().assigned_map_id()}}},
                 spec.robot_id());

    co_await sync_.add_to_dispatch(created.spec());
    co_return json_response(req, http::status::created, robot_json(record).dump());
}


// ==================================================================== PATCH /robots/{id}

asio::awaitable<HttpResponse> RobotApi::update_robot(const HttpRequest& req, std::string robot_id) {
    auto body = parse_object(req);
    if (!body) {
        co_return error_response(req, http::status::bad_request, "INVALID_INPUT", "body must be a JSON object");
    }

    FieldErrors errors;
    for (const char* fixed : {"id", "manufacturer", "serialNumber", "registrationId", "configRevision"}) {
        if (body->contains(fixed)) {
            errors[fixed] = "cannot be changed: delete the robot and register it again";
        }
    }
    const bool assigns = body->contains("assignedMapId");
    const auto map = assigns ? assigned_map(*body, errors) : std::string{};
    std::string name = string_field(*body, "name", errors);
    google::protobuf::Map<std::string, std::string> labels;
    read_labels(*body, labels, errors);
    if (!errors.empty()) {
        co_return invalid_input(req, errors);
    }

    // UpdateRobot пишет name и labels целиком: неприсланное берём из базы
    dbv1::GetRobotRequest get;
    get.set_robot_id(robot_id);
    dbv1::GetRobotResponse current;
    grpc::Status status = co_await services_.call<&Registry::PrepareAsyncGetRobot>(*services_.registry, get, current);
    if (!status.ok()) {
        co_return grpc_error(req, status);
    }

    dbv1::UpdateRobotRequest update;
    if (replaced(req, current.robot().spec().registration_id()))
        co_return error_response(req, http::status::conflict, "REGISTRATION_CHANGED", "Reload the robot");
    const auto& original = current.robot().spec();
    const bool changing = assigns && map != original.assigned_map_id();
    auto access = changing ? missions_.operator_access(robot_id) : std::nullopt;
    *update.mutable_spec() = original;
    if (changing) {
        if (original.lifecycle() != dbv1::ROBOT_LIFECYCLE_ACTIVE)
            co_return error_response(req, http::status::conflict, "INVALID_STATE", "Deletion is pending");
        if (!access || robot_map::busy(current.robot().status()) ||
            (availability_.live_status(robot_id) && robot_map::busy(*availability_.live_status(robot_id))))
            co_return error_response(req, http::status::conflict, "ROBOT_BUSY", "Robot is busy");
        if (!availability_.may_reassign(original))
            co_return error_response(req, http::status::conflict, "INVALID_STATE", "Awaiting reconciliation");
        update.mutable_spec()->set_assigned_map_id(map);
        if (!read_confirmation(*body, original, update))
            co_return error_response(req, http::status::conflict, "REGISTRATION_CHANGED", "Repeat the map change");
    } else if (body->contains("confirmMapChange")) {
        co_return error_response(req, http::status::conflict, "REGISTRATION_CHANGED", "Reload the robot");
    }
    if (body->contains("name")) {
        update.mutable_spec()->set_name(name);   // null → "" → в ответе name = id
    }
    if (body->contains("labels")) {
        *update.mutable_spec()->mutable_labels() = labels;
    }
    dbv1::UpdateRobotResponse updated;
    status = co_await services_.call<&Registry::PrepareAsyncUpdateRobot>(*services_.registry, update, updated);
    if (!status.ok()) {
        if (changing && status.error_code() != grpc::StatusCode::INVALID_ARGUMENT &&
            status.error_code() != grpc::StatusCode::NOT_FOUND &&
            status.error_code() != grpc::StatusCode::FAILED_PRECONDITION)
            availability_.assignment_uncertain(robot_id);
        co_return update_error(req, status, original, map);
    }

    dbv1::RobotRecord record = current.robot();   // статус — тот, что был; spec — новый
    *record.mutable_spec() = updated.spec();
    availability_.on_robot(record);
    if (const auto* value = availability_.current(robot_id)) *record.mutable_availability() = *value;
    if (changing)
        journal_.add("ROBOT", {"MAP_ASSIGNED", {{"from", original.assigned_map_id()}, {"to", map},
                     {"registrationId", original.registration_id()}}}, robot_id);
    co_return json_response(req, http::status::ok, robot_json(record).dump());
}

asio::awaitable<HttpResponse> RobotApi::delete_robot(const HttpRequest& req, std::string robot_id) {
    dbv1::GetRobotRequest get;
    get.set_robot_id(robot_id);
    dbv1::GetRobotResponse current;
    grpc::Status status = co_await services_.call<&Registry::PrepareAsyncGetRobot>(*services_.registry, get, current);
    if (!status.ok()) {
        co_return grpc_error(req, status);
    }

    std::vector<std::string> addressed;
    for (const auto* job : missions_.active())
        if (job->requested_robot_id == robot_id) addressed.push_back(job->id);
    if (!addressed.empty()) {
        const json body{{"code", "ADDRESSED_MISSIONS"}, {"message", "Finish or cancel addressed missions first"},
                        {"details", {{"ids", addressed}}}};
        co_return json_response(req, http::status::conflict, body.dump());
    }

    if (replaced(req, current.robot().spec().registration_id()))
        co_return error_response(req, http::status::conflict, "REGISTRATION_CHANGED", "Reload the robot");
    // force не может обойти журнал назначенной Control миссии.
    auto access = missions_.operator_access(robot_id);
    if (!access)
        co_return error_response(req, http::status::conflict, "ROBOT_BUSY",
                                 "robot unavailable for deletion, finish or cancel its Control mission first");
    const std::string& mission_id = current.robot().status().mission_id();
    bool force = query_param(req, "force") == "true";
    if (!mission_id.empty() && !force) {
        co_return error_response(req, http::status::conflict, "ROBOT_BUSY",
                                 "robot " + robot_id + " is executing mission " + mission_id +
                                 "; use ?force=true to cancel it");
    }

    // С этого шага удаление принято: дальше отвечаем 202, даже если dispatch не ответит
    dbv1::SetRobotDeletingRequest mark;
    mark.set_robot_id(robot_id);
    mark.set_registration_id(current.robot().spec().registration_id());
    dbv1::SetRobotDeletingResponse marked;
    status = co_await services_.call<&Registry::PrepareAsyncSetRobotDeleting>(*services_.registry, mark, marked);
    if (!status.ok()) {
        co_return grpc_error(req, status);
    }
    spdlog::info("[robot_api] robot {} is being deleted{}", robot_id,
                 mission_id.empty() ? "" : ", its mission " + mission_id + " is canceled");

    availability_.set_deleting(robot_id);   // C-4b
    journal_.add("ROBOT", {"DELETED", {{"registrationId", current.robot().spec().registration_id()}, {"force", force}, {"canceledMission", mission_id.empty() ? json(nullptr) : json(mission_id)}}},
             robot_id);
    co_await sync_.finish_delete(robot_id, current.robot().spec().registration_id());

    dbv1::RobotRecord record = current.robot();
    record.mutable_spec()->set_lifecycle(dbv1::ROBOT_LIFECYCLE_PENDING_DELETE);
    co_return json_response(req, http::status::accepted, robot_json(record).dump());
}
