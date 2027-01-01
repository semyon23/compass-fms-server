#include "OperatorCommandTable.hpp"

#include <google/protobuf/util/time_util.h>
#include <nlohmann/json.hpp>

namespace operator_commands {
namespace {

using google::protobuf::util::TimeUtil;
using nlohmann::json;
using Report = db::OperatorActionReport;

json optional_text(const std::string& value) {
    return value.empty() ? json(nullptr) : json(value);
}

json accepted(const db::OperatorReservation& input) {
    const auto parameters = json::parse(input.parameters_json());
    return {{"commandId", input.command_id()}, {"requestId", input.request_id()},
            {"robotId", input.robot_id()}, {"registrationId", input.registration_id()},
            {"operation", input.operation()}, {"commandStatus", "ACCEPTED"},
            {"mapId", optional_text(input.map_id())}, {"mapInstanceId", optional_text(input.map_instance_id())},
            {"mapVersion", input.map_version() ? json(input.map_version()) : json(nullptr)},
            {"nodeId", parameters.contains("nodeId") ? parameters.at("nodeId") : json(nullptr)},
            {"assessmentId", input.assessment_id()}, {"dispatchInstanceId", input.dispatch_instance()},
            {"actionId", nullptr},
            {"acceptedAt", TimeUtil::ToString(TimeUtil::GetCurrentTime())}, {"sentAt", nullptr},
            {"acknowledgedAt", nullptr}, {"completedAt", nullptr}, {"state", nullptr},
            {"reasonCode", nullptr}, {"reason", nullptr}};
}

void log_event(pqxx::work& tx, const json& command, const std::string& type, const std::string& at) {
    tx.exec("INSERT INTO events(at, source, type, robot_id, details) "
            "VALUES ($1::timestamptz, 'ROBOT', $2, $3, $4::jsonb)",
            pqxx::params{at, type, command.at("robotId").get<std::string>(), command.dump()});
}

bool reserve(pqxx::work& tx, const db::OperatorReservation& input) {
    const auto command = accepted(input);
    auto inserted = tx.exec(
        "INSERT INTO operator_commands(request_id,command_id,control_instance,parameters,document) "
        "VALUES ($1,$2,$3,$4::jsonb,$5::jsonb) ON CONFLICT(request_id) DO NOTHING RETURNING command_id",
        pqxx::params{input.request_id(), input.command_id(), input.control_instance(),
                     input.parameters_json(), command.dump()});
    if (inserted.empty()) return false;
    log_event(tx, command, "COMMAND_ACCEPTED", command.at("acceptedAt").get<std::string>());
    return true;
}

std::string sent_event(const std::string& operation) {
    if (operation == "PAUSE") return "PAUSED";
    if (operation == "RESUME") return "RESUMED";
    return "POSITION";
}

// Dispatch can report a result before Control receives the RPC reply.
std::string advance(json& command, const Report& report, const std::string& at) {
    const auto previous = command.at("commandStatus").get<std::string>();
    if (report.outcome() == Report::SENT) {
        if (!command.at("sentAt").is_null() || previous == "REJECTED") return {};
        command["sentAt"] = at;
        command["actionId"] = report.command_id();
        if (previous == "ACCEPTED") command["commandStatus"] = "SENT";
        return sent_event(report.operation());
    }
    if (!command.at("completedAt").is_null()) return {};
    if (report.outcome() == Report::UNKNOWN || report.outcome() == Report::REJECTED) {
        const bool rejected = report.outcome() == Report::REJECTED;
        if (previous == "UNKNOWN" || (rejected && previous != "ACCEPTED")) return {};
        if (report.reason_code() == "DISPATCH_UNCONFIRMED" && previous != "ACCEPTED") return {};
        if (rejected) command["completedAt"] = at;
        command["commandStatus"] = rejected ? "REJECTED" : "UNKNOWN";
        command["reasonCode"] = optional_text(report.reason_code());
        command["reason"] = optional_text(report.reason());
        return rejected ? "COMMAND_REJECTED" : "COMMAND_UNKNOWN";
    }
    if (!report.has_state_header_id()) return {};
    const bool acknowledged = report.outcome() == Report::ACKNOWLEDGED;
    const bool failed = report.outcome() == Report::FAILED;
    if (!acknowledged && !failed && report.outcome() != Report::SUCCEEDED) return {};
    if (acknowledged && !command.at("acknowledgedAt").is_null()) return {};
    if (command.at("acknowledgedAt").is_null()) command["acknowledgedAt"] = at;
    command["actionId"] = report.command_id();
    command["state"] = {{"headerId", report.state_header_id()}, {"receivedAt", at},
                        {"observationEpoch", report.observation_epoch()}};
    command["reasonCode"] = optional_text(report.reason_code());
    command["reason"] = optional_text(report.reason());
    if (acknowledged) {
        command["commandStatus"] = "ACKNOWLEDGED";
        return "COMMAND_ACKNOWLEDGED";
    }
    command["completedAt"] = at;
    command["commandStatus"] = failed ? "FAILED" : "SUCCEEDED";
    return failed ? "COMMAND_FAILED" : "COMMAND_SUCCEEDED";
}

} // namespace

db::OperatorCommandReply execute(pqxx::work& tx, const db::OperatorCommandRequest& request) {
    db::OperatorCommandReply result;
    if (request.has_reserve()) result.set_created(reserve(tx, request.reserve()));
    const auto& report = request.report();
    const bool by_key = request.has_reserve() || request.has_request_id();
    const auto& key = request.has_reserve() ? request.reserve().request_id() : request.request_id();
    const auto& id = request.has_report() ? report.command_id() : request.command_id();
    std::string query = "SELECT document, parameters, control_instance FROM operator_commands WHERE ";
    query += by_key ? "request_id=$1" : "command_id=$1";
    if (request.has_report()) query += " FOR UPDATE";
    auto rows = tx.exec(query, pqxx::params{by_key ? key : id});
    if (rows.empty()) return result;
    result.set_command_json(rows[0][0].as<std::string>());
    result.set_parameters_json(rows[0][1].as<std::string>());
    result.set_control_instance(rows[0][2].as<std::string>());
    if (!request.has_report()) return result;

    auto command = json::parse(result.command_json());
    if (command.at("robotId") != report.robot_id() || command.at("registrationId") != report.registration_id() ||
        command.at("operation") != report.operation() || !report.has_at()) return {};
    const auto at = TimeUtil::ToString(report.at());
    const auto event = advance(command, report, at);
    if (!event.empty()) {
        result.set_command_json(command.dump());
        tx.exec("UPDATE operator_commands SET document=$2::jsonb WHERE command_id=$1",
                pqxx::params{id, result.command_json()});
        log_event(tx, command, event, at);
    }
    return result;
}

} // namespace operator_commands
