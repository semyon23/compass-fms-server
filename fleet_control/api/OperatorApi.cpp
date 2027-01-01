#include "api/OperatorApi.hpp"
#include "api/ApiCommon.hpp"

#include <boost/uuid/random_generator.hpp>
#include <boost/uuid/uuid_io.hpp>
#include <nlohmann/json.hpp>

namespace fleet_control::planning::api {
namespace {

namespace db = fms::database::v1;
using nlohmann::json;

std::string uuid() {
    return boost::uuids::to_string(boost::uuids::random_generator{}());
}

std::string operation(OperatorAction action) {
    if (action == OperatorAction::Pause) return "PAUSE";
    return action == OperatorAction::Resume ? "RESUME" : "POSITION";
}

std::optional<std::string> request_key(const HttpRequest& req, json& body) {
    auto key = query_param(req, "requestId");
    const auto header = req.find("Idempotency-Key");
    if (header != req.end()) {
        const std::string value(header->value());
        if (key && *key != value) return {};
        key = value;
    }
    if (body.contains("requestId")) {
        if (!body["requestId"].is_string() || (key && body["requestId"] != *key)) return {};
        key = body["requestId"].get<std::string>();
        body.erase("requestId");
    }
    if (key && !valid_id(*key)) return {};
    return key ? *key : uuid();
}

std::optional<HttpResponse> validate_position(const HttpRequest& req, const json& body, const MapStore& maps) {
    FieldErrors errors;
    const auto map = string_field(body, "mapId", errors);
    const auto node = string_field(body, "nodeId", errors);
    require(map, "mapId", errors);
    require(node, "nodeId", errors);
    if (body.contains("theta") && !body.at("theta").is_null() && !body.at("theta").is_number())
        errors["theta"] = "must be a number, radians";
    if (!errors.empty()) return invalid_input(req, errors);
    auto point = maps.locate(map, node);
    if (point) return {};
    if (point.error() == LocationIssue::UnknownMap)
        return error_response(req, http::status::not_found, "NOT_FOUND", "map " + map + " not found");
    if (point.error() == LocationIssue::UnknownNode)
        return invalid_input(req, {{"nodeId", "no node " + node + " on map " + map}});
    return error_response(req, http::status::service_unavailable, "UNAVAILABLE", "Map is synchronizing");
}

HttpResponse show(const HttpRequest& req, const db::OperatorCommandReply& reply, const std::string& instance,
                  const std::string& dispatch_instance, const db::OperatorReservation* intent = nullptr) {
    if (reply.command_json().empty())
        return error_response(req, http::status::not_found, "NOT_FOUND", "Unknown command");
    auto body = json::parse(reply.command_json());
    if (intent && (body.at("robotId") != intent->robot_id() || body.at("registrationId") != intent->registration_id() ||
                   body.at("operation") != intent->operation() ||
                   json::parse(reply.parameters_json()) != json::parse(intent->parameters_json())))
        return error_response(req, http::status::conflict, "REQUEST_CONFLICT", "Request ID already in use");
    if (body.at("commandStatus") == "ACCEPTED" && reply.control_instance() != instance) {
        body["commandStatus"] = "UNKNOWN";
        body["reasonCode"] = "CONTROL_RESTARTED";
        body["reason"] = "No dispatch receipt before restart";
    }
    if ((body.at("commandStatus") == "SENT" || body.at("commandStatus") == "ACKNOWLEDGED") &&
        !dispatch_instance.empty() && body.at("dispatchInstanceId") != dispatch_instance) {
        body["commandStatus"] = "UNKNOWN";
        body["reasonCode"] = "DISPATCH_RESTARTED";
        body["reason"] = "Dispatch restarted before a terminal result was saved";
    }
    auto response = json_response(req, http::status::ok, body.dump());
    response.set(http::field::cache_control, "no-store");
    return response;
}

} // namespace

OperatorApi::OperatorApi(Services& services, AvailabilityTracker& fleet, MapStore& maps, PlanningMaps& planning,
                         MissionStore& missions, std::string instance, ApiRouter& router)
    : services_(services), fleet_(fleet), maps_(maps), planning_(planning), missions_(missions),
      instance_(std::move(instance)) {
    const auto route = [&](const std::string& name, OperatorAction action) {
        router.add_route(http::verb::post, "/api/fms/robots/{id}/" + name,
            [this, action](const HttpRequest& req, const PathParams& params) {
                return submit(req, params.at("id"), action);
            });
    };
    route("pause", OperatorAction::Pause);
    route("resume", OperatorAction::Resume);
    route("position", OperatorAction::Position);
    router.add_route(http::verb::get, "/api/fms/robots/{id}/recovery-assessment",
        [this](const HttpRequest& req, const PathParams& params) { return recovery(req, params.at("id")); });
    router.add_route(http::verb::get, "/api/fms/commands/{id}",
        [this](const HttpRequest& req, const PathParams& params) { return read(req, params.at("id")); });
    router.add_route(http::verb::get, "/api/fms/commands",
        [this](const HttpRequest& req, const PathParams&) { return read(req, {}); });
}

asio::awaitable<grpc::Status> OperatorApi::store(const db::OperatorCommandRequest& request,
                                                 db::OperatorCommandReply& reply) {
    using Storage = db::ControlStorage::Stub;
    co_return co_await services_.call<&Storage::PrepareAsyncOperatorCommand>(*services_.control, request, reply);
}

asio::awaitable<HttpResponse> OperatorApi::read(const HttpRequest& req, std::string id) {
    const auto key = query_param(req, "requestId");
    if (id.empty() ? (!key || !valid_id(*key)) : (key.has_value() || !valid_id(id)))
        co_return error_response(req, http::status::bad_request, "INVALID_INPUT", "Supply one command or request ID");
    db::OperatorCommandRequest request;
    if (key) request.set_request_id(*key);
    else request.set_command_id(id);
    db::OperatorCommandReply reply;
    const auto status = co_await store(request, reply);
    if (!status.ok()) co_return grpc_error(req, status);
    co_return show(req, reply, instance_, fleet_.traffic_instance());
}

asio::awaitable<HttpResponse> OperatorApi::submit(const HttpRequest& req, std::string robot, OperatorAction action) {
    auto body = req.body().empty() && action != OperatorAction::Position
        ? std::optional{json::object()} : parse_object(req);
    if (!body) co_return error_response(req, http::status::bad_request, "INVALID_INPUT", "Expected JSON object");
    const auto key = request_key(req, *body);
    if (!key) co_return error_response(req, http::status::bad_request, "INVALID_INPUT", "Invalid request ID");
    for (const auto* name : {"expectedRegistrationId", "expectedAssessmentId"}) {
        if (auto expected = query_param(req, name)) {
            if (body->contains(name) && body->at(name) != *expected)
                co_return error_response(req, http::status::bad_request, "INVALID_INPUT", "Conflicting preconditions");
            (*body)[name] = *expected;
        }
    }

    db::OperatorReservation input;
    input.set_request_id(*key);
    input.set_robot_id(robot);
    const auto initial = assess(robot);
    input.set_registration_id(initial.registration);
    input.set_operation(operation(action));
    input.set_parameters_json(body->dump());
    db::OperatorCommandRequest lookup;
    lookup.set_request_id(*key);
    db::OperatorCommandReply previous;
    const auto found = co_await store(lookup, previous);
    if (!found.ok()) co_return grpc_error(req, found);
    if (input.registration_id() != fleet_.registration(robot))
        co_return error_response(req, http::status::conflict, "REGISTRATION_CHANGED", "Reload the robot");
    if (!previous.command_json().empty()) co_return show(req, previous, instance_, fleet_.traffic_instance(), &input);

    if (action == OperatorAction::Position) {
        if (auto error = validate_position(req, *body, maps_)) co_return std::move(*error);
    }
    const auto view = assess(robot);
    if (view.registration.empty())
        co_return error_response(req, http::status::not_found, "NOT_FOUND", "Robot not registered");
    if (body->contains("expectedRegistrationId") && body->at("expectedRegistrationId") != view.registration)
        co_return error_response(req, http::status::conflict, "REGISTRATION_CHANGED", "Reload the robot");
    if (initial.id != view.id ||
        (body->contains("expectedAssessmentId") && body->at("expectedAssessmentId") != view.id))
        co_return error_response(req, http::status::conflict, "ASSESSMENT_CHANGED", "Reload the assessment");
    if (action == OperatorAction::Position && body->at("mapId") != view.map)
        co_return error_response(req, http::status::conflict, view.map.empty() ? "MAP_NOT_ASSIGNED" : "MAP_MISMATCH",
                                 "Robot needs this working map");
    if ((body->contains("expectedMapVersion") && body->at("expectedMapVersion") != view.version) ||
        (body->contains("expectedMapInstanceId") && body->at("expectedMapInstanceId") != view.map_instance))
        co_return error_response(req, http::status::conflict, "INVALID_STATE", "Reload the working map");
    if (const auto& code = view.decision.denial(action); !code.empty())
        co_return error_response(req, http::status::conflict, code, "Robot does not permit this operation");

    input.set_command_id("op-" + uuid());
    input.set_map_id(view.map);
    input.set_map_version(view.version);
    input.set_map_instance_id(view.map_instance);
    input.set_control_instance(instance_);
    input.set_assessment_id(view.id);
    input.set_dispatch_instance(view.dispatch);
    db::OperatorCommandRequest reserve;
    *reserve.mutable_reserve() = input;
    db::OperatorCommandReply receipt;
    const auto status = co_await store(reserve, receipt);
    if (!status.ok()) co_return grpc_error(req, status);
    if (!receipt.created()) {
        input.set_registration_id(fleet_.registration(robot));
        co_return show(req, receipt, instance_, fleet_.traffic_instance(), &input);
    }
    co_return co_await send(req, action, std::move(input), std::move(receipt));
}

} // namespace fleet_control::planning::api
