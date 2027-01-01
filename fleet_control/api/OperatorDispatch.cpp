#include "api/OperatorApi.hpp"
#include "fleet/RobotMapPolicy.hpp"

#include <google/protobuf/util/time_util.h>
#include <nlohmann/json.hpp>

namespace fleet_control::planning::api {
namespace {

namespace db = fms::database::v1;
namespace dp = fms::dispatch::v1;
using Dispatch = dp::FleetDispatch::Stub;
using Report = db::OperatorActionReport;
using nlohmann::json;

template<auto Rpc, class Response, class Request>
asio::awaitable<grpc::Status> send_request(Services& services, const db::OperatorReservation& input,
                                       const dp::OperatorContext& context, Request request) {
    request.set_robot_id(input.robot_id());
    request.set_registration_id(input.registration_id());
    *request.mutable_operator_context() = context;
    Response response;
    const auto status = co_await services.call<Rpc>(*services.dispatch, request, response);
    if (status.ok() && response.command_id() != input.command_id())
        co_return grpc::Status{grpc::StatusCode::UNKNOWN, "Unmatched Dispatch receipt"};
    co_return status;
}

asio::awaitable<grpc::Status> position(Services& services, const db::OperatorReservation& input,
                                       const dp::OperatorContext& context, MapStore& maps, MissionStore& missions,
                                       const fms::v1::RobotStatus& status) {
    auto lease = maps.position(input.map_id());
    auto access = missions.operator_access(input.robot_id());
    if (!lease || !access)
        co_return grpc::Status{grpc::StatusCode::FAILED_PRECONDITION, "ROBOT_BUSY"};
    const auto parameters = json::parse(input.parameters_json());
    const auto node = parameters.at("nodeId").get<std::string>();
    const auto location = maps.locate(input.map_id(), node);
    if (!location) co_return grpc::Status{grpc::StatusCode::FAILED_PRECONDITION, "INVALID_STATE"};
    auto theta = location->theta;
    if (parameters.contains("theta") && !parameters.at("theta").is_null())
        theta = parameters.at("theta").get<double>();
    if (!theta && status.has_pose() && status.pose().map_id() == input.map_id()) theta = status.pose().theta();

    dp::InitializePositionRequest request;
    request.mutable_pose()->set_x(location->x);
    request.mutable_pose()->set_y(location->y);
    request.mutable_pose()->set_theta(theta.value_or(0.0));
    request.mutable_pose()->set_map_id(input.map_id());
    request.set_last_node_id(node);
    co_return co_await send_request<&Dispatch::PrepareAsyncInitializePosition, dp::InitializePositionResponse>(
        services, input, context, std::move(request));
}

Report outcome(const db::OperatorReservation& input, const grpc::Status& status) {
    Report report;
    report.set_robot_id(input.robot_id());
    report.set_registration_id(input.registration_id());
    report.set_command_id(input.command_id());
    report.set_operation(input.operation());
    *report.mutable_at() = google::protobuf::util::TimeUtil::GetCurrentTime();
    if (status.ok()) {
        report.set_outcome(Report::SENT);
        return report;
    }
    const auto code = status.error_code();
    const bool rejected = code == grpc::StatusCode::FAILED_PRECONDITION ||
                          code == grpc::StatusCode::NOT_FOUND || code == grpc::StatusCode::INVALID_ARGUMENT;
    report.set_outcome(rejected ? Report::REJECTED : Report::UNKNOWN);
    report.set_reason_code(rejected ? "INVALID_STATE" : "DISPATCH_UNCONFIRMED");
    if (rejected && (status.error_message() == "robot busy" || status.error_message() == "ROBOT_BUSY"))
        report.set_reason_code("ROBOT_BUSY");
    else if (rejected && status.error_message() == "observation changed") report.set_reason_code("ASSESSMENT_CHANGED");
    else if (rejected && status.error_message() == "registration changed") report.set_reason_code("REGISTRATION_CHANGED");
    else if (rejected && status.error_message() == "ASSESSMENT_CHANGED") report.set_reason_code("ASSESSMENT_CHANGED");
    report.set_reason(status.error_message());
    return report;
}

} // namespace

asio::awaitable<HttpResponse> OperatorApi::send(const HttpRequest& req, OperatorAction action,
                                                db::OperatorReservation input, db::OperatorCommandReply receipt) {
    // Re-read the registry after the reservation. No RPC may intervene between the final check and dispatch.
    db::GetRobotRequest get;
    get.set_robot_id(input.robot_id());
    db::GetRobotResponse record;
    auto status = co_await services_.call<&db::RobotRegistry::Stub::PrepareAsyncGetRobot>(*services_.registry, get, record);
    const auto current = assess(input.robot_id());
    const auto& spec = record.robot().spec();
    const auto* live = fleet_.live_status(input.robot_id(), current.dispatch);
    const auto& denied = current.decision.denial(action);
    if (!status.ok() || !live || spec.lifecycle() != db::ROBOT_LIFECYCLE_ACTIVE ||
        spec.registration_id() != input.registration_id() || spec.assigned_map_id() != input.map_id() ||
        !robot_map::after_assignment(spec, *live) || current.id != input.assessment_id() || !denied.empty()) {
        status = grpc::Status{grpc::StatusCode::FAILED_PRECONDITION, denied.empty() ? "ASSESSMENT_CHANGED" : denied};
    } else if (action == OperatorAction::Position && robot_map::busy(record.robot().status())) {
        status = grpc::Status{grpc::StatusCode::FAILED_PRECONDITION, "ROBOT_BUSY"};
    } else {
        dp::OperatorContext context;
        context.set_command_id(input.command_id());
        context.set_dispatch_instance(current.dispatch);
        context.set_observation_epoch(current.epoch);
        if (action != OperatorAction::Pause) {
            context.set_header_id(*current.header);
            context.set_mission_id(live->mission_id());
        }
        if (action == OperatorAction::Pause)
            status = co_await send_request<&Dispatch::PrepareAsyncPauseRobot, dp::PauseRobotResponse>(
                services_, input, context, dp::PauseRobotRequest{});
        else if (action == OperatorAction::Resume)
            status = co_await send_request<&Dispatch::PrepareAsyncResumeRobot, dp::ResumeRobotResponse>(
                services_, input, context, dp::ResumeRobotRequest{});
        else
            status = co_await position(services_, input, context, maps_, missions_, *live);
    }

    db::OperatorCommandRequest update;
    *update.mutable_report() = outcome(input, status);
    db::OperatorCommandReply result;
    const auto saved = co_await store(update, result);
    json body;
    if (!saved.ok() || result.command_json().empty()) {
        body = json::parse(receipt.command_json());
        body["commandStatus"] = "UNKNOWN";
        body["reasonCode"] = "RECEIPT_UNAVAILABLE";
        body["reason"] = "Read the command again";
    } else {
        body = json::parse(result.command_json());
    }
    if (body.at("commandStatus") == "REJECTED") {
        body["code"] = body.at("reasonCode");
        body["message"] = body.at("reason");
        co_return json_response(req, http::status::conflict, body.dump());
    }
    co_return json_response(req, http::status::accepted, body.dump());
}

} // namespace fleet_control::planning::api
