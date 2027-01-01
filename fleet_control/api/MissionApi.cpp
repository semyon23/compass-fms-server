#include "MissionApi.hpp"
#include "missions/MissionTrace.hpp"
#include "missions/Visits.hpp"
#include "fleet/RobotMapPolicy.hpp"
#include "assignment/Requirements.hpp"
#include "missions/MissionLifecycle.hpp"
#include "missions/MissionLoads.hpp"
#include "missions/MissionStore.hpp"

#include <format>
#include <google/protobuf/util/time_util.h>
#include <nlohmann/json.hpp>
#include <random>
#include <utility>

#include "api/ApiCommon.hpp"

namespace dbv1 = fms::database::v1;
using Registry = dbv1::RobotRegistry::Stub;
using nlohmann::json;

namespace {

// m-xxxxxxxx, если клиент не прислал свой id
std::string new_mission_id() {
    static std::mt19937 random{std::random_device{}()};
    static constexpr char kChars[] = "abcdefghijklmnopqrstuvwxyz0123456789";
    std::uniform_int_distribution<size_t> pick(0, sizeof(kChars) - 2);
    std::string id = "m-";
    for (int i = 0; i < 8; ++i) {
        id += kChars[pick(random)];
    }
    return id;
}

// Действие шага: {actionType, blockingType?, actionParameters?}. Остальные поля (descriptor и т.п.) — как есть
void check_action(const json& action, const std::string& path, FieldErrors& errors) {
    if (!action.is_object()) {
        errors[path] = "must be an object {actionType, blockingType?, actionParameters?}";
        return;
    }
    const auto check = mission_lifecycle::check_action(action);
    if (check.valid()) {
        const auto field = fleet_control::planning::requirements::invalid_field(action);
        if (!field.empty()) errors[path + "." + field] = "invalid action parameter or load requirement";
    }
    if (!check.type) errors[path + ".actionType"] = "required: a non-empty string";
    if (!check.blocking) errors[path + ".blockingType"] = "NONE, SOFT, SINGLE or HARD";
    if (!check.parameters) errors[path + ".actionParameters"] = "must be an array of {key: string, value}";
}

// Шаги запроса. Ошибки — с путём до поля: steps[1].nodeId, steps[0].actions[2].actionType
std::vector<MissionStep> read_steps(const json& body, FieldErrors& errors) {
    std::vector<MissionStep> steps;
    auto list = body.find("steps");
    if (list == body.end() || !list->is_array() || list->empty()) {
        errors["steps"] = "required: at least one step {nodeId, actions?}";
        return steps;
    }
    for (size_t i = 0; i < list->size(); ++i) {
        const json& item = (*list)[i];
        const std::string path = std::format("steps[{}]", i);
        if (!item.is_object()) {
            errors[path] = "must be an object {nodeId, actions?}";
            continue;
        }
        MissionStep step;
        auto node = item.find("nodeId");
        if (node == item.end() || !node->is_string() || node->get_ref<const std::string&>().empty()) {
            errors[path + ".nodeId"] = "required: a node id of the map";
        } else {
            step.node_id = node->get<std::string>();
        }
        if (auto actions = item.find("actions"); actions != item.end() && !actions->is_null()) {
            if (!actions->is_array()) {
                errors[path + ".actions"] = "must be an array";
            } else {
                for (size_t j = 0; j < actions->size(); ++j) {
                    check_action((*actions)[j], std::format("{}.actions[{}]", path, j), errors);
                }
                step.actions = *actions;
            }
        }
        if (auto after = item.find("afterDropMissionId"); after != item.end() && !after->is_null()) {
            if (!after->is_string() || !valid_id(after->get_ref<const std::string&>()) ||
                mission_loads::pickup_load(step).empty()) {
                errors[path + ".afterDropMissionId"] = "requires a mission id and one pick with loadId";
            } else {
                step.after_drop_mission_id = after->get<std::string>();
            }
        }
        if (errors.empty()) {
            if (const auto issue = visits::exchange_error(step); !issue.empty()) errors[path + ".actions"] = issue;
        }
        steps.push_back(std::move(step));
    }
    return steps;
}

// Повтор POST с тем же id: тот же запрос — миссия как сейчас (200), другой — 409
HttpResponse repeated(const HttpRequest& req, const Mission& request, const Mission& existing) {
    if (same_request(request, existing)) {
        return json_response(req, http::status::ok, mission_json(existing).dump());
    }
    return error_response(req, http::status::conflict, "ALREADY_EXISTS",
                          "mission " + existing.id + " already exists with different content");
}

HttpResponse not_ready(const HttpRequest& req) {
    return error_response(req, http::status::service_unavailable, "UNAVAILABLE",
                          "maps or missions are loading, try again later");
}

Mission read_mission(const json& body, FieldErrors& errors) {
    Mission mission;
    mission.id = string_field(body, "id", errors);
    if (!errors.contains("id") && !mission.id.empty() && !valid_id(mission.id)) {
        errors["id"] = "1-64 characters: letters, digits, - or _";
    }
    const auto source = string_field(body, "source", errors);
    if (!source.empty() && source != "UI" && source != "MES" && source != "UNKNOWN")
        errors["source"] = "expected UI, MES or UNKNOWN";
    if (!source.empty()) mission.trace.source = source;
    mission.trace.external_order = string_field(body, "externalOrderId", errors);
    mission.trace.due_at = string_field(body, "dueAt", errors);
    google::protobuf::Timestamp due;
    if (!mission.trace.due_at.empty() && !google::protobuf::util::TimeUtil::FromString(mission.trace.due_at, &due))
        errors["dueAt"] = "expected RFC 3339 timestamp";
    mission.name = string_field(body, "name", errors);
    require(mission.name, "name", errors);
    mission.map_id = string_field(body, "mapId", errors);
    require(mission.map_id, "mapId", errors);
    mission.requested_robot_id = string_field(body, "requestedRobotId", errors);
    if (const auto equipment = body.find("requiredEquipment"); equipment != body.end()) {
        if (equipment->is_array()) {
            for (const auto& item : *equipment)
                mission.required_equipment.push_back(item.is_string() ? item.get<std::string>() : std::string{});
        }
        if (!equipment->is_array() || !valid_equipment(mission.required_equipment))
            errors["requiredEquipment"] = "expected unique non-empty equipment codes";
    }
    if (auto priority = body.find("priority"); priority != body.end() && !priority->is_null()) {
        auto value = priority->is_string() ? priority_from_name(priority->get<std::string>()) : std::nullopt;
        if (value) {
            mission.priority = *value;
        } else {
            errors["priority"] = "LOW, NORMAL, HIGH or CRITICAL";
        }
    }
    mission.steps = read_steps(body, errors);
    for (std::size_t i = 0; i < mission.steps.size(); ++i) {
        const auto& source = mission.steps[i].after_drop_mission_id;
        if (!source.empty() && source == mission.id)
            errors[std::format("steps[{}].afterDropMissionId", i)] = "must refer to another mission";
    }
    return mission;
}

HttpResponse invalid_stop(const HttpRequest& req, const Mission& mission, StopIssue issue) {
    using Reason = StopIssue::Reason;
    if (issue.reason == Reason::Unavailable) return not_ready(req);
    if (issue.reason == Reason::UnknownMap)
        return invalid_input(req, {{"mapId", "map " + mission.map_id + " not found"}});

    const auto i = issue.step;
    const auto& id = mission.steps.at(i).node_id;
    if (issue.reason == Reason::Disconnected)
        return error_response(req, http::status::bad_request, "INVALID_MISSION",
            std::format("no route from step {} ({}) to step {} ({})", i - 1, mission.steps.at(i - 1).node_id, i, id));

    const auto reason = issue.reason == Reason::UnknownNode ? "no node " + id + " on map " + mission.map_id
                                                            : "no allowed stop at " + id;
    return invalid_input(req, {{std::format("steps[{}].nodeId", i), reason}});
}

} // namespace

MissionApi::MissionApi(Services& services, MissionStore& missions, CheckStops check, Cancel cancel, ApiRouter& router)
    : services_(services), missions_(missions), check_stops_(std::move(check)), cancel_(std::move(cancel)) {
    router.add_route(http::verb::post, "/api/fms/missions",
        [this](const HttpRequest& req, const PathParams&) { return create_mission(req); });
    router.add_route(http::verb::post, "/api/fms/missions/{id}/cancel",
        [this](const HttpRequest& req, const PathParams& params) { return cancel_mission(req, params.at("id")); });
}

asio::awaitable<HttpResponse> MissionApi::create_mission(const HttpRequest& req) {
    if (!missions_.loaded()) co_return not_ready(req);
    auto body = parse_object(req);
    if (!body) co_return error_response(req, http::status::bad_request, "INVALID_INPUT", "body must be a JSON object");
    FieldErrors errors;
    auto mission = read_mission(*body, errors);
    if (!errors.empty()) co_return invalid_input(req, errors);

    // Для уже принятого ID важен исходный запрос. Карта и реестр роботов могли измениться.
    const bool generated = mission.id.empty();
    for (int attempt = 0; attempt < 5; ++attempt) {
        if (generated) mission.id = new_mission_id();
        auto [status, existing] = co_await missions_.get(mission.id);
        if (!status.ok()) co_return grpc_error(req, status);
        if (!existing) co_return co_await submit(req, std::move(mission));
        if (!generated) co_return repeated(req, mission, *existing);
    }
    co_return error_response(req, http::status::internal_server_error, "INTERNAL", "cannot generate a mission id");
}

asio::awaitable<HttpResponse> MissionApi::submit(const HttpRequest& req, Mission mission) {
    MissionStore::Expected expected{query_param(req, "expectedRegistrationId").value_or(""),
                                    query_param(req, "expectedMapInstanceId").value_or(""),
                                    query_param(req, "expectedMapVersion").value_or("")};
    if (mission.requested_robot_id.empty() && !expected.registration.empty())
        co_return invalid_input(req, {{"requestedRobotId", "required with expectedRegistrationId"}});
    if (!mission.requested_robot_id.empty()) {
        dbv1::GetRobotRequest get;
        get.set_robot_id(mission.requested_robot_id);
        dbv1::GetRobotResponse robot;
        const auto status = co_await services_.call<&Registry::PrepareAsyncGetRobot>(*services_.registry, get, robot);
        if (missions_.known(mission.id)) {
            auto [read, existing] = co_await missions_.get(mission.id);
            if (!read.ok()) co_return grpc_error(req, read);
            if (existing) co_return repeated(req, mission, *existing);
        }
        if (status.error_code() == grpc::StatusCode::NOT_FOUND)
            co_return invalid_input(req, {{"requestedRobotId", "robot " + mission.requested_robot_id + " not found"}});
        if (!status.ok()) co_return grpc_error(req, status);
        const auto& registration = robot.robot().spec().registration_id();
        if (!expected.registration.empty() && registration != expected.registration)
            co_return error_response(req, http::status::conflict, "REGISTRATION_CHANGED", "Reload the robot");
        expected.registration = registration;
        if (const auto issue = robot_map::conflict(robot.robot().spec(), mission.map_id); !issue.empty())
            co_return error_response(req, http::status::conflict, issue, "Robot needs this working map");
    }

    std::vector<std::string> stops;
    for (const auto& step : mission.steps) stops.push_back(step.node_id);
    if (const auto issue = check_stops_(mission.map_id, stops)) co_return invalid_stop(req, mission, *issue);
    visits::prepare(mission);
    if (auto step = mission_loads::link_sources(mission, missions_.active()))
        co_return invalid_input(req, {{std::format("steps[{}].afterDropMissionId", visits::index(mission, *step)),
                                      "multiple matching drop missions, specify source"}});

    mission.step_states.resize(mission.steps.size());
    mission.created_at_ms = mission.updated_at_ms = now_ms();
    mission_trace::enqueue(mission, mission.created_at_ms);
    missions_.identify_map(mission);
    const auto status = co_await missions_.create(mission, {}, std::move(expected));
    if (status.ok()) co_return json_response(req, http::status::created, mission_json(mission).dump());
    if (status.error_code() == grpc::StatusCode::ALREADY_EXISTS ||
        status.error_code() == grpc::StatusCode::FAILED_PRECONDITION) {
        auto [read, existing] = co_await missions_.get(mission.id);
        if (!read.ok()) co_return grpc_error(req, read);
        if (existing) co_return repeated(req, mission, *existing);
    }
    co_return grpc_error(req, status);
}

asio::awaitable<HttpResponse> MissionApi::cancel_mission(const HttpRequest& req, std::string mission_id) {
    if (!missions_.loaded()) co_return not_ready(req);
    auto [read, existing] = co_await missions_.get(mission_id);
    if (!read.ok()) co_return grpc_error(req, read);
    if (!existing)
        co_return error_response(req, http::status::not_found, "NOT_FOUND", "mission " + mission_id + " not found");
    if (existing->finished())
        co_return error_response(req, http::status::conflict, "INVALID_STATE",
                                 "mission " + mission_id + " is already " + existing->state);

    auto* mission = missions_.find(mission_id);
    if (!mission) co_return not_ready(req);
    if (mission->state == "QUEUED") {
        if (mission_lifecycle::request_cancel(*mission, now_ms()) != mission_lifecycle::Cancel::ClosedInQueue)
            co_return not_ready(req);
        auto document = missions_.changed(*mission, "canceled by operator");
        co_return json_response(req, http::status::accepted, document.dump());
    }

    // Действующую команду отменяет исполнитель через журнал. До подтверждения робот остаётся занят.
    const auto status = co_await cancel_(mission_id);
    if (!status.ok()) co_return grpc_error(req, status);
    auto [get_status, current] = co_await missions_.get(mission_id);
    if (!get_status.ok()) co_return grpc_error(req, get_status);
    if (!current) co_return not_ready(req);
    co_return json_response(req, http::status::accepted, mission_json(*current).dump());
}
