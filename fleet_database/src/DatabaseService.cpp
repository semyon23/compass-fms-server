#include "../include/DatabaseService.hpp"
#include "../include/RobotTable.hpp"
#include "RegistryGuard.hpp"
#include "../include/MapTable.hpp"
#include "../include/MissionTable.hpp"
#include "../include/EventTable.hpp"
#include "../include/AlarmTable.hpp"
#include "../include/ControlCommandTable.hpp"
#include "OperatorCommandTable.hpp"
#include "../include/ExecutionOrder.hpp"
#include "ExecutionHead.hpp"
#include "spdlog/spdlog.h"
#include <google/protobuf/util/time_util.h>
#include <nlohmann/json.hpp>
#include <boost/algorithm/hex.hpp>
#include <set>
#include <iterator>
#include <algorithm>
#include <cstdint>
#include <google/protobuf/util/message_differencer.h>
using Registry = dbv1::RobotRegistry::AsyncService;
using Storage = dbv1::DispatchStorage::AsyncService;

using CreateRobotRPC          = agrpc::ServerRPC<&Registry::RequestCreateRobot>;
using UpdateRobotRPC          = agrpc::ServerRPC<&Registry::RequestUpdateRobot>;
using SetRobotDeletingRPC     = agrpc::ServerRPC<&Registry::RequestSetRobotDeleting>;
using DeleteRobotRPC          = agrpc::ServerRPC<&Registry::RequestDeleteRobot>;
using GetRobotRPC             = agrpc::ServerRPC<&Registry::RequestGetRobot>;
using ListRobotsRPC           = agrpc::ServerRPC<&Registry::RequestListRobots>;
using GetFactsheetRPC         = agrpc::ServerRPC<&Registry::RequestGetFactsheet>;
using GetExecutionCheckpointRPC = agrpc::ServerRPC<&Storage::RequestGetExecutionCheckpoint>;
using LoadDispatchSnapshotRPC = agrpc::ServerRPC<&Storage::RequestLoadDispatchSnapshot>;
using SaveRobotStatusRPC      = agrpc::ServerRPC<&Storage::RequestSaveRobotStatus>;
using SaveFactsheetRPC        = agrpc::ServerRPC<&Storage::RequestSaveFactsheet>;
using SaveMissionExecutionRPC = agrpc::ServerRPC<&Storage::RequestSaveMissionExecution>;
using DispatchAddReceiptRPC = agrpc::ServerRPC<&Storage::RequestDispatchAddReceipt>;
using ReserveHeaderIdsRPC     = agrpc::ServerRPC<&Storage::RequestReserveHeaderIds>;
using SaveRobotAvailabilityRPC = agrpc::ServerRPC<&Registry::RequestSaveRobotAvailability>;

using Control = dbv1::ControlStorage::AsyncService;

using OperatorCommandRPC = agrpc::ServerRPC<&Control::RequestOperatorCommand>;
using ReportActionRPC = agrpc::ServerRPC<&Storage::RequestReportOperatorAction>;
using PutControlCommandRPC = agrpc::ServerRPC<&Control::RequestPutControlCommand>;
using ListControlCommandsRPC = agrpc::ServerRPC<&Control::RequestListControlCommands>;
using OpenControlMissionsRPC = agrpc::ServerRPC<&Control::RequestListOpenControlMissions>;
using CloseMissionCommandsRPC = agrpc::ServerRPC<&Control::RequestCloseMissionCommands>;
using ResolveControlCommandRPC = agrpc::ServerRPC<&Control::RequestResolveControlCommand>;

using CreateMapRPC = agrpc::ServerRPC<&Control::RequestCreateMap>;
using UpdateMapRPC = agrpc::ServerRPC<&Control::RequestUpdateMap>;
using DeleteMapRPC = agrpc::ServerRPC<&Control::RequestDeleteMap>;
using GetMapRPC    = agrpc::ServerRPC<&Control::RequestGetMap>;
using ListMapsRPC  = agrpc::ServerRPC<&Control::RequestListMaps>;

using SaveMissionRPC        = agrpc::ServerRPC<&Control::RequestSaveMission>;
using GetMissionRPC         = agrpc::ServerRPC<&Control::RequestGetMission>;
using ListActiveMissionsRPC = agrpc::ServerRPC<&Control::RequestListActiveMissions>;

using AppendEventsRPC   = agrpc::ServerRPC<&Control::RequestAppendEvents>;
using SaveAlarmRPC      = agrpc::ServerRPC<&Control::RequestSaveAlarm>;
using ListOpenAlarmsRPC = agrpc::ServerRPC<&Control::RequestListOpenAlarms>;

const auto on_handler_done = [](std::exception_ptr error) {
    if (!error) return;
    try {
        std::rethrow_exception(error);
    } catch (const std::exception& e) {
        spdlog::error("[database_service] rpc handler failed: {}", e.what());
    }
};

grpc::Status database_error(const std::exception& e) {
    if (const auto* failure = dynamic_cast<const registry::Conflict*>(&e)) {
        const auto status = failure->code == "MAP_NOT_FOUND" ? grpc::StatusCode::NOT_FOUND :
                            failure->code == "INVALID_INPUT" ? grpc::StatusCode::INVALID_ARGUMENT :
                            grpc::StatusCode::FAILED_PRECONDITION;
        return {status, failure->what(), nlohmann::json{{"code", failure->code}, {"ids", failure->ids}}.dump()};
    }
    if (dynamic_cast<const pqxx::unique_violation*>(&e)) {
        return {grpc::StatusCode::ALREADY_EXISTS, "robot_id or manufacturer + serial_number already registered"};
    }

    if (dynamic_cast<const pqxx::foreign_key_violation*>(&e)) {
        return {grpc::StatusCode::NOT_FOUND, "robot not found"};
    }
    if (dynamic_cast<const pqxx::data_exception*>(&e)) {
        return {grpc::StatusCode::INVALID_ARGUMENT, e.what()};
    }

    if (dynamic_cast<const pqxx::broken_connection*>(&e)) {
        spdlog::error("[database_service] database connection lost: {}", e.what());
        return {grpc::StatusCode::UNAVAILABLE, "database unavailable, try again later"};
    }
    spdlog::error("[database_service] database error: {}", e.what());
    return {grpc::StatusCode::INTERNAL, "database error"};
}

// Событие миссии (c3): пусто — всё верно, иначе что не так. Ошибка здесь — ошибка в control
std::string event_error(const dbv1::MissionEvent& event) {
    static const std::set<std::string> types{
        "STATE", "STEP", "ACTION", "ASSIGNMENT_DECIDED", "WAIT_STARTED", "WAIT_CHANGED", "WAIT_ENDED",
        "ORDER_SENT", "ORDER_ACCEPTED", "ORDER_REJECTED", "ORDER_UNKNOWN"};
    if (!types.contains(event.type())) {
        return "unknown type '" + event.type() + "'";
    }
    if (!event.has_at()) {
        return "at is required";
    }
    // details склеиваются с полями строки (||) — должен быть объект, иначе получится массив
    if (!event.details_json().empty() && !nlohmann::json::parse(event.details_json(), nullptr, false).is_object()) {
        return "details_json must be a JSON object";
    }
    return "";
}

bool details_ok(const std::string& details_json) {
    // details склеиваются с полями строки (||) — должен быть объект, иначе получится массив
    return details_json.empty() || nlohmann::json::parse(details_json, nullptr, false).is_object();
}

// Событие журнала (M-5): пусто — верно. MISSION — только с миссией (SaveMission): там и её документ
std::string journal_event_error(const dbv1::Event& event) {
    if (event.source() != "ROBOT" && event.source() != "ALARM" && event.source() != "SYSTEM") {
        return "source must be ROBOT, ALARM or SYSTEM, not '" + event.source() + "'";
    }
    if (event.type().empty()) {
        return "type is required";
    }
    if (!event.has_at()) {
        return "at is required";
    }
    if (!details_ok(event.details_json())) {
        return "details_json must be a JSON object";
    }
    return "";
}

std::string alarm_error(const dbv1::AlarmRecord& alarm) {
    if (alarm.alarm_id().empty() || alarm.code().empty() || alarm.key().empty() || alarm.title().empty() ||
        !alarm.has_created_at()) {
        return "alarm_id, code, key, title and created_at are required";
        }
    if (alarm.active() && alarm.has_cleared_at()) {
        return "an active alarm has no cleared_at";
    }
    return "";   // severity и source проверяет CHECK таблицы
}

grpc::Status unimplemented(const char* name) {
    return {grpc::StatusCode::UNIMPLEMENTED, std::string(name) + ": not implemented yet"};
}

DatabaseService::DatabaseService(agrpc::GrpcContext& grpc_context, Database& database)
    : grpc_context_(grpc_context), database_(database) {}

void DatabaseService::start() {

    agrpc::register_awaitable_rpc_handler<CreateRobotRPC>(
        grpc_context_, registry_,
        [this](CreateRobotRPC& rpc, CreateRobotRPC::Request& request) -> asio::awaitable<void> {
            CreateRobotRPC::Response response;
            grpc::Status status = co_await create_robot(request, response);
            co_await rpc.finish(response, status);
        },
        on_handler_done);

    agrpc::register_awaitable_rpc_handler<UpdateRobotRPC>(
        grpc_context_, registry_,
        [this](UpdateRobotRPC& rpc, UpdateRobotRPC::Request& request) -> asio::awaitable<void> {
            UpdateRobotRPC::Response response;
            grpc::Status status = co_await update_robot(request, response);
            co_await rpc.finish(response, status);
        },
        on_handler_done);

    agrpc::register_awaitable_rpc_handler<SetRobotDeletingRPC>(
        grpc_context_, registry_,
        [this](SetRobotDeletingRPC& rpc, SetRobotDeletingRPC::Request& request) -> asio::awaitable<void> {
            SetRobotDeletingRPC::Response response;
            grpc::Status status = co_await set_robot_deleting(request, response);
            co_await rpc.finish(response, status);
        },
        on_handler_done);

    agrpc::register_awaitable_rpc_handler<DeleteRobotRPC>(
        grpc_context_, registry_,
        [this](DeleteRobotRPC& rpc, DeleteRobotRPC::Request& request) -> asio::awaitable<void> {
            DeleteRobotRPC::Response response;
            grpc::Status status = co_await delete_robot(request, response);
            co_await rpc.finish(response, status);
        },
        on_handler_done);

    agrpc::register_awaitable_rpc_handler<GetRobotRPC>(
        grpc_context_, registry_,
        [this](GetRobotRPC& rpc, GetRobotRPC::Request& request) -> asio::awaitable<void> {
            GetRobotRPC::Response response;
            grpc::Status status = co_await get_robot(request, response);
            co_await rpc.finish(response, status);
        },
        on_handler_done);

    agrpc::register_awaitable_rpc_handler<ListRobotsRPC>(
        grpc_context_, registry_,
        [this](ListRobotsRPC& rpc, ListRobotsRPC::Request& request) -> asio::awaitable<void> {
            ListRobotsRPC::Response response;
            grpc::Status status = co_await list_robots(request, response);
            co_await rpc.finish(response, status);
        },
        on_handler_done);

    agrpc::register_awaitable_rpc_handler<GetFactsheetRPC>(
        grpc_context_, registry_,
        [this](GetFactsheetRPC& rpc, GetFactsheetRPC::Request& request) -> asio::awaitable<void> {
            GetFactsheetRPC::Response response;
            grpc::Status status = co_await get_factsheet(request, response);
            co_await rpc.finish(response, status);
        },
        on_handler_done);

    // ---------------------------------------------------------------- DispatchStorage

    agrpc::register_awaitable_rpc_handler<GetExecutionCheckpointRPC>(
        grpc_context_, storage_,
        [this](GetExecutionCheckpointRPC& rpc, GetExecutionCheckpointRPC::Request& request)
            -> asio::awaitable<void> {
            GetExecutionCheckpointRPC::Response response;
            const auto status = co_await get_execution_checkpoint(request, response);
            co_await rpc.finish(response, status);
        }, on_handler_done);

    agrpc::register_awaitable_rpc_handler<LoadDispatchSnapshotRPC>(
        grpc_context_, storage_,
        [this](LoadDispatchSnapshotRPC& rpc, LoadDispatchSnapshotRPC::Request& request) -> asio::awaitable<void> {
            LoadDispatchSnapshotRPC::Response response;
            grpc::Status status = co_await load_dispatch_snapshot(request, response);
            co_await rpc.finish(response, status);
        },
        on_handler_done);

    agrpc::register_awaitable_rpc_handler<SaveRobotStatusRPC>(
        grpc_context_, storage_,
        [this](SaveRobotStatusRPC& rpc, SaveRobotStatusRPC::Request& request) -> asio::awaitable<void> {
            SaveRobotStatusRPC::Response response;
            grpc::Status status = co_await save_robot_status(request, response);
            co_await rpc.finish(response, status);
        },
        on_handler_done);

    agrpc::register_awaitable_rpc_handler<SaveFactsheetRPC>(
        grpc_context_, storage_,
        [this](SaveFactsheetRPC& rpc, SaveFactsheetRPC::Request& request) -> asio::awaitable<void> {
            SaveFactsheetRPC::Response response;
            grpc::Status status = co_await save_factsheet(request, response);
            co_await rpc.finish(response, status);
        },
        on_handler_done);

    agrpc::register_awaitable_rpc_handler<SaveMissionExecutionRPC>(
        grpc_context_, storage_,
        [this](SaveMissionExecutionRPC& rpc, SaveMissionExecutionRPC::Request& request) -> asio::awaitable<void> {
            SaveMissionExecutionRPC::Response response;
            grpc::Status status = co_await save_mission_execution(request, response);
            co_await rpc.finish(response, status);
        },
        on_handler_done);

    agrpc::register_awaitable_rpc_handler<DispatchAddReceiptRPC>(
        grpc_context_, storage_,
        [this](DispatchAddReceiptRPC &rpc, DispatchAddReceiptRPC::Request &request)
    -> asio::awaitable<void> {
            DispatchAddReceiptRPC::Response response;
            const auto status = co_await dispatch_add_receipt(request, response);
            co_await rpc.finish(response, status);
        },
        on_handler_done);

    agrpc::register_awaitable_rpc_handler<ReserveHeaderIdsRPC>(
        grpc_context_, storage_,
        [this](ReserveHeaderIdsRPC& rpc, ReserveHeaderIdsRPC::Request& request) -> asio::awaitable<void> {
            ReserveHeaderIdsRPC::Response response;
            grpc::Status status = co_await reserve_header_ids(request, response);
            co_await rpc.finish(response, status);
        },
        on_handler_done);

    agrpc::register_awaitable_rpc_handler<SaveRobotAvailabilityRPC>(
        grpc_context_, registry_,
        [this](SaveRobotAvailabilityRPC& rpc, SaveRobotAvailabilityRPC::Request& request) -> asio::awaitable<void> {
            SaveRobotAvailabilityRPC::Response response;
            grpc::Status status = co_await save_robot_availability(request, response);
            co_await rpc.finish(response, status);
        },
        on_handler_done);

    // ---------------------------------------------------------------- ControlStorage (M-1)

    agrpc::register_awaitable_rpc_handler<CreateMapRPC>(
        grpc_context_, control_,
        [this](CreateMapRPC& rpc, CreateMapRPC::Request& request) -> asio::awaitable<void> {
            CreateMapRPC::Response response;
            grpc::Status status = co_await create_map(request, response);
            co_await rpc.finish(response, status);
        },
        on_handler_done);

    agrpc::register_awaitable_rpc_handler<UpdateMapRPC>(
        grpc_context_, control_,
        [this](UpdateMapRPC& rpc, UpdateMapRPC::Request& request) -> asio::awaitable<void> {
            UpdateMapRPC::Response response;
            grpc::Status status = co_await update_map(request, response);
            co_await rpc.finish(response, status);
        },
        on_handler_done);

    agrpc::register_awaitable_rpc_handler<DeleteMapRPC>(
        grpc_context_, control_,
        [this](DeleteMapRPC& rpc, DeleteMapRPC::Request& request) -> asio::awaitable<void> {
            DeleteMapRPC::Response response;
            grpc::Status status = co_await delete_map(request, response);
            co_await rpc.finish(response, status);
        },
        on_handler_done);

    agrpc::register_awaitable_rpc_handler<GetMapRPC>(
        grpc_context_, control_,
        [this](GetMapRPC& rpc, GetMapRPC::Request& request) -> asio::awaitable<void> {
            GetMapRPC::Response response;
            grpc::Status status = co_await get_map(request, response);
            co_await rpc.finish(response, status);
        },
        on_handler_done);

    agrpc::register_awaitable_rpc_handler<ListMapsRPC>(
        grpc_context_, control_,
        [this](ListMapsRPC& rpc, ListMapsRPC::Request& request) -> asio::awaitable<void> {
            ListMapsRPC::Response response;
            grpc::Status status = co_await list_maps(request, response);
            co_await rpc.finish(response, status);
        },
        on_handler_done);

    // ---------------------------------------------------------------- ControlStorage (M-3)

    agrpc::register_awaitable_rpc_handler<SaveMissionRPC>(
        grpc_context_, control_,
        [this](SaveMissionRPC& rpc, SaveMissionRPC::Request& request) -> asio::awaitable<void> {
            SaveMissionRPC::Response response;
            grpc::Status status = co_await save_mission(request, response);
            co_await rpc.finish(response, status);
        },
        on_handler_done);

    agrpc::register_awaitable_rpc_handler<GetMissionRPC>(
        grpc_context_, control_,
        [this](GetMissionRPC& rpc, GetMissionRPC::Request& request) -> asio::awaitable<void> {
            GetMissionRPC::Response response;
            grpc::Status status = co_await get_mission(request, response);
            co_await rpc.finish(response, status);
        },
        on_handler_done);

    agrpc::register_awaitable_rpc_handler<ListActiveMissionsRPC>(
        grpc_context_, control_,
        [this](ListActiveMissionsRPC& rpc, ListActiveMissionsRPC::Request& request) -> asio::awaitable<void> {
            ListActiveMissionsRPC::Response response;
            grpc::Status status = co_await list_active_missions(request, response);
            co_await rpc.finish(response, status);
        },
        on_handler_done);

    // ---------------------------------------------------------------- ControlStorage (M-5)

    agrpc::register_awaitable_rpc_handler<AppendEventsRPC>(
        grpc_context_, control_,
        [this](AppendEventsRPC& rpc, AppendEventsRPC::Request& request) -> asio::awaitable<void> {
            AppendEventsRPC::Response response;
            grpc::Status status = co_await append_events(request, response);
            co_await rpc.finish(response, status);
        },
        on_handler_done);

    agrpc::register_awaitable_rpc_handler<SaveAlarmRPC>(
        grpc_context_, control_,
        [this](SaveAlarmRPC& rpc, SaveAlarmRPC::Request& request) -> asio::awaitable<void> {
            SaveAlarmRPC::Response response;
            grpc::Status status = co_await save_alarm(request, response);
            co_await rpc.finish(response, status);
        },
        on_handler_done);

    agrpc::register_awaitable_rpc_handler<ListOpenAlarmsRPC>(
        grpc_context_, control_,
        [this](ListOpenAlarmsRPC& rpc, ListOpenAlarmsRPC::Request& request) -> asio::awaitable<void> {
            ListOpenAlarmsRPC::Response response;
            grpc::Status status = co_await list_open_alarms(request, response);
            co_await rpc.finish(response, status);
        },
        on_handler_done);

    agrpc::register_awaitable_rpc_handler<OperatorCommandRPC>(
        grpc_context_, control_,
        [this](OperatorCommandRPC& rpc, OperatorCommandRPC::Request& request) -> asio::awaitable<void> {
            OperatorCommandRPC::Response response;
            const auto status = co_await operator_command(request, response);
            co_await rpc.finish(response, status);
        }, on_handler_done);

    agrpc::register_awaitable_rpc_handler<ReportActionRPC>(
        grpc_context_, storage_,
        [this](ReportActionRPC& rpc, ReportActionRPC::Request& report) -> asio::awaitable<void> {
            dbv1::OperatorCommandRequest request;
            *request.mutable_report() = report;
            ReportActionRPC::Response response;
            const auto status = co_await operator_command(request, response);
            co_await rpc.finish(response, status);
        }, on_handler_done);

    agrpc::register_awaitable_rpc_handler<PutControlCommandRPC>(
    grpc_context_, control_,
    [this](
        PutControlCommandRPC& rpc,
        PutControlCommandRPC::Request& request)
        -> asio::awaitable<void> {

        PutControlCommandRPC::Response response;
        const auto status =
            co_await put_control_command(request, response);

        co_await rpc.finish(response, status);
    },
    on_handler_done);

    agrpc::register_awaitable_rpc_handler<ListControlCommandsRPC>(
        grpc_context_, control_,
        [this](
            ListControlCommandsRPC& rpc,
            ListControlCommandsRPC::Request& request)
            -> asio::awaitable<void> {

            ListControlCommandsRPC::Response response;
            const auto status =
                co_await list_control_commands(request, response);

            co_await rpc.finish(response, status);
        },
        on_handler_done);

    agrpc::register_awaitable_rpc_handler<OpenControlMissionsRPC>(
        grpc_context_, control_,
        [this](OpenControlMissionsRPC& rpc, OpenControlMissionsRPC::Request& request) -> asio::awaitable<void> {
            OpenControlMissionsRPC::Response response;
            grpc::Status status;
            try {
                co_await database_.run([&](pqxx::work& tx) {
                    list_open_control_missions(tx, request.after_mission_id(), response);
                });
            } catch (const std::exception& error) {
                status = database_error(error);
            }
            co_await rpc.finish(response, status);
        }, on_handler_done);

    agrpc::register_awaitable_rpc_handler<CloseMissionCommandsRPC>(
        grpc_context_, control_,
        [this](CloseMissionCommandsRPC& rpc, CloseMissionCommandsRPC::Request& request)
            -> asio::awaitable<void> {
            CloseMissionCommandsRPC::Response response;
            grpc::Status status;
            if (request.mission_id().empty() || request.robot_id().empty() ||
                !request.dispatch_final_version() || request.command_ids().empty()) {
                status = {grpc::StatusCode::INVALID_ARGUMENT, "missing recovery identity"};
            } else {
                try {
                    co_await database_.run([&](pqxx::work& tx) { close_mission_commands(tx, request); });
                } catch (const ControlCommandConflict& error) {
                    status = {grpc::StatusCode::FAILED_PRECONDITION, error.what()};
                } catch (const std::exception& error) {
                    status = database_error(error);
                }
            }
            co_await rpc.finish(response, status);
        }, on_handler_done);

    agrpc::register_awaitable_rpc_handler<ResolveControlCommandRPC>(
        grpc_context_, control_,
        [this](
            ResolveControlCommandRPC& rpc,
            ResolveControlCommandRPC::Request& request)
            -> asio::awaitable<void> {

            ResolveControlCommandRPC::Response response;
            const auto status =
                co_await resolve_control_command(request, response);

            co_await rpc.finish(response, status);
        },
        on_handler_done);
}

// ==================================================================== RobotRegistry (DB-2)

asio::awaitable<grpc::Status> DatabaseService::create_robot(const dbv1::CreateRobotRequest& request, dbv1::CreateRobotResponse& response) {
    const auto& spec = request.spec();
    if (spec.robot_id().empty() || spec.manufacturer().empty() || spec.serial_number().empty()) {
        co_return grpc::Status{grpc::StatusCode::INVALID_ARGUMENT,
                               "robot_id, manufacturer and serial_number are required"};
    }
    try {
        dbv1::RobotSpec created;
        co_await database_.run([&](pqxx::work& tx) { created = insert_robot(tx, spec); });
        *response.mutable_spec() = created;
    } catch (const std::exception& e) {
        co_return database_error(e);
    }
    spdlog::info("[database_service] robot {} created", spec.robot_id());
    co_return grpc::Status::OK;
}

asio::awaitable<grpc::Status> DatabaseService::update_robot(const dbv1::UpdateRobotRequest& request,
                                                            dbv1::UpdateRobotResponse& response) {
    if (request.spec().robot_id().empty()) {
        co_return grpc::Status{grpc::StatusCode::INVALID_ARGUMENT, "robot_id is required"};
    }
    std::optional<dbv1::RobotSpec> updated;
    try {
        co_await database_.run([&](pqxx::work& tx) { updated = ::update_robot(tx, request); });
    } catch (const std::exception& e) {
        co_return database_error(e);
    }
    if (!updated) {
        co_return grpc::Status{grpc::StatusCode::NOT_FOUND, "robot " + request.spec().robot_id() + " not found"};
    }
    *response.mutable_spec() = *updated;
    co_return grpc::Status::OK;
}


asio::awaitable<grpc::Status> DatabaseService::set_robot_deleting(const dbv1::SetRobotDeletingRequest& request,
                                                                  dbv1::SetRobotDeletingResponse&) {
    bool found = false;
    try {
        co_await database_.run([&](pqxx::work& tx) {
            registry::check_removal(tx, request.robot_id(), request.registration_id());
            found = ::set_robot_deleting(tx, request.robot_id());
        });
    } catch (const std::exception& e) {
        co_return database_error(e);
    }
    if (!found) {
        co_return grpc::Status{grpc::StatusCode::NOT_FOUND, "robot " + request.robot_id() + " not found"};
    }
    spdlog::info("[database_service] robot {} is pending delete", request.robot_id());
    co_return grpc::Status::OK;
}

asio::awaitable<grpc::Status> DatabaseService::delete_robot(const dbv1::DeleteRobotRequest& request,
                                                            dbv1::DeleteRobotResponse&) {
    DeleteResult result{};
    try {
        co_await database_.run([&](pqxx::work& tx) {
            registry::check_removal(tx, request.robot_id(), request.registration_id());
            result = ::delete_robot(tx, request.robot_id());
        });
    } catch (const std::exception& e) {
        co_return database_error(e);
    }
    switch (result) {
    case DeleteResult::NotFound:
        co_return grpc::Status{grpc::StatusCode::NOT_FOUND, "robot " + request.robot_id() + " not found"};
    case DeleteResult::NotDeleting:
        co_return grpc::Status{grpc::StatusCode::FAILED_PRECONDITION,
                               "robot " + request.robot_id() + " must be marked with SetRobotDeleting first"};
    case DeleteResult::Deleted:
        break;
    }
    spdlog::info("[database_service] robot {} deleted", request.robot_id());
    co_return grpc::Status::OK;
}

asio::awaitable<grpc::Status> DatabaseService::get_robot(const dbv1::GetRobotRequest& request,
                                                         dbv1::GetRobotResponse& response) {
    std::optional<dbv1::RobotRecord> robot;
    try {
        co_await database_.run([&](pqxx::work& tx) { robot = select_robot(tx, request.robot_id()); });
    } catch (const std::exception& e) {
        co_return database_error(e);
    }
    if (!robot) {
        co_return grpc::Status{grpc::StatusCode::NOT_FOUND, "robot " + request.robot_id() + " not found"};
    }
    *response.mutable_robot() = std::move(*robot);
    co_return grpc::Status::OK;
}

asio::awaitable<grpc::Status> DatabaseService::list_robots(const dbv1::ListRobotsRequest& request,
                                                           dbv1::ListRobotsResponse& response) {
    std::vector<dbv1::RobotRecord> robots;
    try {
        co_await database_.run([&](pqxx::work& tx) { robots = select_robots(tx, request.include_deleting()); });
    } catch (const std::exception& e) {
        co_return database_error(e);
    }
    for (auto& robot : robots) {
        *response.add_robots() = std::move(robot);
    }
    co_return grpc::Status::OK;
}


asio::awaitable<grpc::Status> DatabaseService::get_factsheet(const dbv1::GetFactsheetRequest& request,
                                                             dbv1::GetFactsheetResponse& response)
{
    std::optional<dbv1::GetFactsheetResponse> factsheet;
    try {
        co_await database_.run([&](pqxx::work& tx) { factsheet = select_factsheet(tx, request.robot_id()); });
    } catch (const std::exception& e) {
        co_return database_error(e);
    }
    if (!factsheet) {
        co_return grpc::Status{grpc::StatusCode::NOT_FOUND, "no factsheet for robot " + request.robot_id()};
    }
    response = std::move(*factsheet);
    co_return grpc::Status::OK;
}
// ==================================================================== DispatchStorage (DB-3 и позже)

asio::awaitable<grpc::Status> DatabaseService::get_execution_checkpoint(
    const fms::v1::GetExecutionCheckpointRequest& request,
    fms::v1::GetExecutionCheckpointResponse& response) {
    if (request.mission_id().empty())
        co_return grpc::Status{grpc::StatusCode::INVALID_ARGUMENT, "mission_id is required"};

    bool found = false;
    try {
        co_await database_.run([&](pqxx::work& tx) {
            found = execution_head::lookup(tx, request, response);
        });
    } catch (const std::exception& e) {
        co_return database_error(e);
    }
    if (!found)
        co_return grpc::Status{grpc::StatusCode::NOT_FOUND, "dispatch execution not found"};
    co_return grpc::Status::OK;
}

asio::awaitable<grpc::Status> DatabaseService::load_dispatch_snapshot(
    const dbv1::LoadDispatchSnapshotRequest& request, dbv1::LoadDispatchSnapshotResponse& response) {
    try {
        co_await database_.run([&](pqxx::work& tx) {
            tx.exec("SET TRANSACTION ISOLATION LEVEL REPEATABLE READ, READ ONLY");
            if (request.recovery_only()) {
                execution_head::load_recovery(tx, *response.mutable_recovery());
            } else {
                execution_head::load(tx, *response.mutable_snapshot());
            }
        });
    } catch (const std::exception& error) {
        co_return database_error(error);
    }
    co_return grpc::Status::OK;
}

asio::awaitable<grpc::Status> DatabaseService::save_robot_status(const dbv1::SaveRobotStatusRequest& request, dbv1::SaveRobotStatusResponse&) {
    const auto& status = request.status();
    if (status.robot_id().empty()) {
        co_return grpc::Status{grpc::StatusCode::INVALID_ARGUMENT, "status.robot_id is required"};
    }
    try {
        co_await database_.run([&](pqxx::work& tx) { ::save_robot_status(tx, status); });
    } catch (const std::exception& e) {
        co_return database_error(e);
    }
    co_return grpc::Status::OK;   // без лога: dispatch пишет статус часто
}

asio::awaitable<grpc::Status> DatabaseService::save_factsheet(const dbv1::SaveFactsheetRequest& request, dbv1::SaveFactsheetResponse&) {
    if (request.robot_id().empty()) {
        co_return grpc::Status{grpc::StatusCode::INVALID_ARGUMENT, "robot_id is required"};
    }
    using google::protobuf::util::TimeUtil;
    const auto received_at = request.has_received_at() ? request.received_at() : TimeUtil::GetCurrentTime();
    try {
        co_await database_.run([&](pqxx::work& tx) {
            registry::require_registration(tx, request.robot_id(), request.registration_id());
            if (!::save_factsheet(tx, request.robot_id(), request.factsheet_json(),
                                  TimeUtil::TimestampToMilliseconds(received_at), request.revision()))
                throw std::domain_error("stale factsheet revision");
        });
    } catch (const std::exception& e) {
        co_return database_error(e);
    }
    spdlog::info("[database_service] factsheet of robot {} saved", request.robot_id());
    co_return grpc::Status::OK;
}

asio::awaitable<grpc::Status> DatabaseService::save_mission_execution(const dbv1::SaveMissionExecutionRequest& request, dbv1::SaveMissionExecutionResponse&) {
    const auto& e = request.execution();
    const auto& mission = e.mission();
    const auto& status = e.status();
    const auto& order = e.order();

    if (!e.has_order()) {
        const auto state = status.state();
        const bool closed = execution_head::terminal(state);

        if (!e.checkpoint_version() || e.checkpoint_version() > INT64_MAX ||
            !mission.nodes_size() || mission.mission_id().empty() || mission.robot_id().empty() ||
            status.mission_id() != mission.mission_id() || status.robot_id() != mission.robot_id() ||
            (!closed && state != fms::v1::MISSION_STATE_RUNNING &&
             state != fms::v1::MISSION_STATE_CANCELING && state != fms::v1::MISSION_STATE_PAUSED) ||
            (state == fms::v1::MISSION_STATE_CANCELING && e.cancel_action_id().empty()) ||
            (closed != status.current_node_id().empty())) {
            co_return grpc::Status{grpc::StatusCode::INVALID_ARGUMENT,
                                   "invalid dispatch checkpoint"};
            }

        const auto wire = e.SerializeAsString();
        std::string hex;
        boost::algorithm::hex(wire.begin(), wire.end(), std::back_inserter(hex));

        try {
            co_await database_.run([&](pqxx::work& tx) {
                execution_head::save(tx, e, hex);
            });
        } catch (const grpc::Status& error) {
            co_return error;
        } catch (const std::exception& error) {
            co_return database_error(error);
        }
        co_return grpc::Status::OK;
    }

    if (e.checkpoint_version() > INT64_MAX) {
        co_return grpc::Status{grpc::StatusCode::INVALID_ARGUMENT, "version overflow"};
    }

    if (!e.has_order() || mission.mission_id().empty() || mission.robot_id().empty() ||
        status.mission_id() != mission.mission_id() || status.robot_id() != mission.robot_id() ||
        order.mission_node_id().empty() || status.current_node_id() != order.mission_node_id() ||
        order.order_id().empty() || order.order_update_id() > UINT32_MAX ||
        order.confirmed() || order.has_sent_at()) {
        co_return grpc::Status{grpc::StatusCode::INVALID_ARGUMENT, "invalid execution order identity"};
    }

    auto step = std::find_if(mission.nodes().begin(), mission.nodes().end(),
        [&](const auto& n) { return n.id() == order.mission_node_id(); });
    if (step == mission.nodes().end() || (!step->has_move() && !step->has_action())) {
        co_return grpc::Status{grpc::StatusCode::INVALID_ARGUMENT, "unknown execution step"};
    }

    const auto released = step->has_move()
        ? (step->move().has_released_nodes() ? step->move().released_nodes()
                                             : static_cast<unsigned>(step->move().nodes_size()))
        : 1u;

    try {
        const auto doc = nlohmann::json::parse(order.sent_order_json());
        if (doc.at("orderId") != order.order_id() ||
            doc.at("orderUpdateId") != order.order_update_id() ||
            !execution_order::matches_route(doc, *step, released, order.order_update_id())) {
            co_return grpc::Status{grpc::StatusCode::INVALID_ARGUMENT, "inconsistent execution order"};
        }
        const auto index = static_cast<int>(step - mission.nodes().begin());
        if (index >= status.steps_size() || status.steps(index).node_id() != step->id() ||
            (step->has_move() &&
             (status.steps(index).move().released_nodes() != released ||
              status.steps(index).move().total_nodes() != static_cast<unsigned>(step->move().nodes_size())))) {
            co_return grpc::Status{grpc::StatusCode::INVALID_ARGUMENT, "inconsistent step progress"};
        }
    } catch (const nlohmann::json::exception& error) {
        co_return grpc::Status{grpc::StatusCode::INVALID_ARGUMENT, error.what()};
    }

    const auto bytes = e.SerializeAsString();
    std::string encoded;
    boost::algorithm::hex(bytes.begin(), bytes.end(), std::back_inserter(encoded));
    bool matches = false;

    try {
        co_await database_.run([&](pqxx::work& tx) {
            const auto key = static_cast<long long>(order.order_update_id());
            const auto inserted = tx.exec(
                "INSERT INTO dispatch_execution_orders "
                "(mission_id,step_id,order_id,update_id,robot_id,released_nodes,execution,order_json) "
                "VALUES ($1,$2,$3,$4,$5,$6,decode($7,'hex'),$8::jsonb) "
                "ON CONFLICT DO NOTHING RETURNING 1",
                pqxx::params{mission.mission_id(), order.mission_node_id(), order.order_id(), key,
                             mission.robot_id(), static_cast<long long>(released), encoded,
                             order.sent_order_json()});
            if (!inserted.empty()) {
                execution_head::save(tx, e, encoded);
                matches = true;
                return;
            }

            const auto rows = tx.exec(
                "SELECT encode(execution,'hex') FROM dispatch_execution_orders "
                "WHERE mission_id=$1 AND step_id=$2 AND order_id=$3 AND update_id=$4",
                pqxx::params{mission.mission_id(), order.mission_node_id(), order.order_id(), key});
            if (!rows.empty()) {
                const auto stored = rows[0][0].as<std::string>();
                std::string wire;
                boost::algorithm::unhex(stored.begin(), stored.end(), std::back_inserter(wire));
                dbv1::MissionExecution existing;
                matches = existing.ParseFromString(wire) &&
                    google::protobuf::util::MessageDifferencer::Equals(existing, e);
            }
        });
    } catch (const grpc::Status& error) {
        co_return error;
    } catch (const std::exception& error) {
        co_return database_error(error);
    }

    if (!matches) {
        co_return grpc::Status{grpc::StatusCode::ALREADY_EXISTS, "execution order conflict"};
    }
    co_return grpc::Status::OK;
}

asio::awaitable<grpc::Status> DatabaseService::reserve_header_ids(const dbv1::ReserveHeaderIdsRequest&,
                                                                  dbv1::ReserveHeaderIdsResponse&) {
    co_return unimplemented("ReserveHeaderIds");
}

asio::awaitable<grpc::Status> DatabaseService::save_robot_availability(const dbv1::SaveRobotAvailabilityRequest& request, dbv1::SaveRobotAvailabilityResponse&) {
    if (request.robot_id().empty() || request.availability().state() == dbv1::AVAILABILITY_STATE_UNSPECIFIED) {
        co_return grpc::Status{grpc::StatusCode::INVALID_ARGUMENT, "robot_id and availability.state are required"};
    }
    try {
        co_await database_.run([&](pqxx::work& tx) {
            registry::require_registration(tx, request.robot_id(), request.registration_id());
            if (tx.exec("SELECT 1 FROM robots WHERE robot_id = $1 AND config_revision = $2 FOR SHARE",
                        pqxx::params{request.robot_id(), request.config_revision()}).empty())
                throw registry::Conflict("REGISTRATION_CHANGED", "Robot configuration changed");
            ::save_robot_availability(tx, request.robot_id(), request.availability());
        });
    } catch (const std::exception& e) {
        co_return database_error(e);   // нет робота — foreign_key_violation → NOT_FOUND
    }
    co_return grpc::Status::OK;        // без лога: control пишет при каждом изменении
}

// ==================================================================== ControlStorage (M-1)

asio::awaitable<grpc::Status> DatabaseService::create_map(const dbv1::CreateMapRequest& request,
                                                          dbv1::CreateMapResponse& response) {
    const auto& map = request.map();
    if (map.map_id().empty() || map.body_json().empty()) {
        co_return grpc::Status{grpc::StatusCode::INVALID_ARGUMENT, "map_id and body_json are required"};
    }
    try {
        dbv1::MapRecord created;
        co_await database_.run([&](pqxx::work& tx) { created = insert_map(tx, map); });
        *response.mutable_map() = std::move(created);
    } catch (const pqxx::unique_violation&) {
        // database_error говорит про робота — у карты свой текст
        co_return grpc::Status{grpc::StatusCode::ALREADY_EXISTS, "map " + map.map_id() + " already exists"};
    } catch (const std::exception& e) {
        co_return database_error(e);   // body_json не JSON — data_exception → INVALID_ARGUMENT
    }
    spdlog::info("[database_service] map {} created", map.map_id());
    co_return grpc::Status::OK;
}

asio::awaitable<grpc::Status> DatabaseService::update_map(const dbv1::UpdateMapRequest& request,
                                                          dbv1::UpdateMapResponse& response) {
    const auto& map = request.map();
    if (map.map_id().empty() || map.body_json().empty()) {
        co_return grpc::Status{grpc::StatusCode::INVALID_ARGUMENT, "map_id and body_json are required"};
    }
    std::optional<std::string> new_image;
    if (request.has_new_image()) {
        new_image = request.new_image();
    }
    MapUpdateResult result{};
    try {
        co_await database_.run([&](pqxx::work& tx) {
            result = ::update_map(tx, map, request.expected_version(), new_image);
        });
    } catch (const std::exception& e) {
        co_return database_error(e);
    }
    switch (result.result) {
    case MapUpdateResult::NotFound:
        co_return grpc::Status{grpc::StatusCode::NOT_FOUND, "map " + map.map_id() + " not found"};
    case MapUpdateResult::VersionConflict:
        co_return grpc::Status{grpc::StatusCode::ABORTED,
                               "map " + map.map_id() + " was saved by someone else, expected version " +
                               std::to_string(request.expected_version())};
    case MapUpdateResult::Updated:
        break;
    }
    *response.mutable_map() = std::move(result.map);
    spdlog::info("[database_service] map {} saved, version {}", map.map_id(), response.map().version());
    co_return grpc::Status::OK;
}

asio::awaitable<grpc::Status> DatabaseService::delete_map(const dbv1::DeleteMapRequest& request,
                                                          dbv1::DeleteMapResponse&) {
    bool found = false;
    try {
        co_await database_.run([&](pqxx::work& tx) {
            registry::check_map_removal(tx, request.map_id(), request.map_instance_id(), request.expected_version());
            found = ::delete_map(tx, request.map_id());
        });
    } catch (const std::exception& e) {
        co_return database_error(e);
    }
    if (!found) {
        co_return grpc::Status{grpc::StatusCode::NOT_FOUND, "map " + request.map_id() + " not found"};
    }
    spdlog::info("[database_service] map {} deleted", request.map_id());
    co_return grpc::Status::OK;
}

asio::awaitable<grpc::Status> DatabaseService::get_map(const dbv1::GetMapRequest& request,
                                                       dbv1::GetMapResponse& response) {
    std::optional<dbv1::MapRecord> map;
    try {
        co_await database_.run([&](pqxx::work& tx) { map = select_map(tx, request.map_id()); });
    } catch (const std::exception& e) {
        co_return database_error(e);
    }
    if (!map) {
        co_return grpc::Status{grpc::StatusCode::NOT_FOUND, "map " + request.map_id() + " not found"};
    }
    *response.mutable_map() = std::move(*map);
    co_return grpc::Status::OK;
}

asio::awaitable<grpc::Status> DatabaseService::list_maps(const dbv1::ListMapsRequest&,
                                                         dbv1::ListMapsResponse& response) {
    std::vector<dbv1::MapRecord> maps;
    try {
        co_await database_.run([&](pqxx::work& tx) { maps = select_maps(tx); });
    } catch (const std::exception& e) {
        co_return database_error(e);
    }
    for (auto& map : maps) {
        *response.add_maps() = std::move(map);
    }
    co_return grpc::Status::OK;
}

// ==================================================================== ControlStorage (M-3)

asio::awaitable<grpc::Status> DatabaseService::save_mission(const dbv1::SaveMissionRequest& request,
                                                            dbv1::SaveMissionResponse&) {
    const auto& mission = request.mission();
    if (mission.mission_id().empty() || mission.map_id().empty() || mission.body_json().empty() ||
        !mission.has_created_at() || !mission.has_updated_at()) {
        co_return grpc::Status{grpc::StatusCode::INVALID_ARGUMENT,
                               "mission_id, map_id, body_json, created_at and updated_at are required"};
        }
    if (mission.dispatch_final_version() > INT64_MAX ||
        (mission.dispatch_final_version() && (mission.robot_id().empty() ||
         (mission.state() != "COMPLETED" && mission.state() != "CANCELED" && mission.state() != "FAILED")))) {
        co_return grpc::Status{grpc::StatusCode::INVALID_ARGUMENT, "invalid dispatch final"};
    }
    for (int i = 0; i < request.events_size(); ++i) {
        if (std::string error = event_error(request.events(i)); !error.empty()) {
            co_return grpc::Status{grpc::StatusCode::INVALID_ARGUMENT,
                                   "mission " + mission.mission_id() + ": event " + std::to_string(i) + ": " + error};
        }
    }
    try {
        // Одна транзакция: миссия, потом её события (внешний ключ). Ошибка — ни того, ни другого
        co_await database_.run([&](pqxx::work& tx) {
            if (request.create_once() && !::select_mission(tx, mission.mission_id()))
                registry::check_request(tx, mission.map_id(), mission.body_json(), request.expected_registration_id(),
                                        request.expected_map_instance_id(), request.expected_map_version());
            if (::save_mission(tx, mission, request.create_once())) {
                insert_mission_events(tx, mission.mission_id(), request.events());
            }
        });
    } catch (const std::domain_error& error) {
        co_return grpc::Status{grpc::StatusCode::FAILED_PRECONDITION, error.what()};
    } catch (const pqxx::check_violation&) {
        // CHECK в таблице: ошибка в control, а не в данных оператора
        co_return grpc::Status{grpc::StatusCode::INVALID_ARGUMENT,
                               "mission " + mission.mission_id() + ": invalid state '" + mission.state() +
                               "' or priority " + std::to_string(mission.priority())};
    } catch (const std::exception& e) {
        co_return database_error(e);   // body_json не JSON — data_exception → INVALID_ARGUMENT
    }
    co_return grpc::Status::OK;        // без лога: control пишет при каждом изменении миссии
}

asio::awaitable<grpc::Status> DatabaseService::get_mission(const dbv1::GetMissionRequest& request,
                                                           dbv1::GetMissionResponse& response) {
    std::optional<dbv1::MissionRecord> mission;
    try {
        co_await database_.run([&](pqxx::work& tx) { mission = select_mission(tx, request.mission_id()); });
    } catch (const std::exception& e) {
        co_return database_error(e);
    }
    if (!mission) {
        co_return grpc::Status{grpc::StatusCode::NOT_FOUND, "mission " + request.mission_id() + " not found"};
    }
    *response.mutable_mission() = std::move(*mission);
    co_return grpc::Status::OK;
}

asio::awaitable<grpc::Status> DatabaseService::list_active_missions(const dbv1::ListActiveMissionsRequest&,
                                                                    dbv1::ListActiveMissionsResponse& response) {
    std::vector<dbv1::MissionRecord> missions;
    std::vector<dbv1::MissionRecord> last_completed;
    try {
        co_await database_.run([&](pqxx::work& tx) {
            missions = select_active_missions(tx);
            last_completed = select_last_completed_missions(tx);
        });
    } catch (const std::exception& e) {
        co_return database_error(e);
    }
    for (auto& mission : missions) {
        *response.add_missions() = std::move(mission);
    }
    for (auto& mission : last_completed) *response.add_last_completed_by_robot() = std::move(mission);
    co_return grpc::Status::OK;
}

// ==================================================================== ControlStorage (M-5): журнал и тревоги

asio::awaitable<grpc::Status> DatabaseService::append_events(const dbv1::AppendEventsRequest& request,
                                                             dbv1::AppendEventsResponse&) {
    for (int i = 0; i < request.events_size(); ++i) {
        if (std::string error = journal_event_error(request.events(i)); !error.empty()) {
            co_return grpc::Status{grpc::StatusCode::INVALID_ARGUMENT, "event " + std::to_string(i) + ": " + error};
        }
    }
    try {
        co_await database_.run([&](pqxx::work& tx) { insert_events(tx, request.events()); });   // все или ни одного
    } catch (const pqxx::foreign_key_violation&) {
        co_return grpc::Status{grpc::StatusCode::NOT_FOUND, "an event refers to a mission that is not in the database"};
    } catch (const pqxx::check_violation& e) {
        co_return grpc::Status{grpc::StatusCode::INVALID_ARGUMENT, e.what()};
    } catch (const std::exception& e) {
        co_return database_error(e);
    }
    co_return grpc::Status::OK;   // без лога: control пишет при каждом событии
}

asio::awaitable<grpc::Status> DatabaseService::save_alarm(const dbv1::SaveAlarmRequest& request,
                                                          dbv1::SaveAlarmResponse&) {
    const auto& alarm = request.alarm();
    if (std::string error = alarm_error(alarm); !error.empty()) {
        co_return grpc::Status{grpc::StatusCode::INVALID_ARGUMENT, "alarm " + alarm.alarm_id() + ": " + error};
    }
    for (int i = 0; i < request.events_size(); ++i) {
        if (std::string error = journal_event_error(request.events(i)); !error.empty()) {
            co_return grpc::Status{grpc::StatusCode::INVALID_ARGUMENT,
                                   "alarm " + alarm.alarm_id() + ": event " + std::to_string(i) + ": " + error};
        }
    }
    try {
        // Одна транзакция: тревога и её события (RAISED / CLEARED / ACKED). Ошибка — ни того, ни другого
        co_await database_.run([&](pqxx::work& tx) {
            ::save_alarm(tx, alarm);
            insert_events(tx, request.events());
        });
    } catch (const pqxx::unique_violation&) {
        co_return grpc::Status{grpc::StatusCode::ALREADY_EXISTS,
                               "another active alarm with key '" + alarm.key() + "' exists"};
    } catch (const pqxx::check_violation&) {
        co_return grpc::Status{grpc::StatusCode::INVALID_ARGUMENT,
                               "alarm " + alarm.alarm_id() + ": invalid severity '" + alarm.severity() +
                               "' or source '" + alarm.source() + "'"};
    } catch (const pqxx::foreign_key_violation&) {
        co_return grpc::Status{grpc::StatusCode::NOT_FOUND, "an event refers to a mission that is not in the database"};
    } catch (const std::exception& e) {
        co_return database_error(e);
    }
    co_return grpc::Status::OK;
}

asio::awaitable<grpc::Status> DatabaseService::list_open_alarms(const dbv1::ListOpenAlarmsRequest&,
                                                                dbv1::ListOpenAlarmsResponse& response) {
    std::vector<dbv1::AlarmRecord> alarms;
    try {
        co_await database_.run([&](pqxx::work& tx) { alarms = select_open_alarms(tx); });
    } catch (const std::exception& e) {
        co_return database_error(e);
    }
    for (auto& alarm : alarms) {
        *response.add_alarms() = std::move(alarm);
    }
    co_return grpc::Status::OK;
}

asio::awaitable<grpc::Status> DatabaseService::operator_command(
    const dbv1::OperatorCommandRequest& request, dbv1::OperatorCommandReply& response) {
    try {
        co_await database_.run([&](pqxx::work& tx) { response = operator_commands::execute(tx, request); });
    } catch (const std::exception& error) {
        co_return database_error(error);
    }
    co_return grpc::Status::OK;
}

asio::awaitable<grpc::Status>
DatabaseService::put_control_command(
    const dbv1::PutControlCommandRequest& request,
    dbv1::PutControlCommandResponse& response) {

    if (const auto error =
            control_command_error(request.command());
        !error.empty()) {
        co_return grpc::Status{
            grpc::StatusCode::INVALID_ARGUMENT,
            error
        };
    }

    try {
        co_await database_.run([&](pqxx::work& tx) {
            response.set_resolved(
                ::put_control_command(tx, request.command()));
        });
    } catch (const ControlCommandConflict& error) {
        co_return grpc::Status{
            grpc::StatusCode::ALREADY_EXISTS,
            error.what()
        };
    } catch (const std::exception& error) {
        co_return database_error(error);
    }

    // Database::run уже выполнил COMMIT.
    co_return grpc::Status::OK;
}

asio::awaitable<grpc::Status>
DatabaseService::list_control_commands(
    const dbv1::ListControlCommandsRequest& request,
    dbv1::ListControlCommandsResponse& response) {

    std::vector<dbv1::StoredControlCommand> commands;

    try {
        co_await database_.run([&](pqxx::work& tx) {
            commands = ::list_control_commands(
                tx,
                request.robot_id(),
                request.include_resolved(), request.mission_id());
        });
    } catch (const std::exception& error) {
        co_return database_error(error);
    }

    for (auto& command : commands) {
        *response.add_commands() = std::move(command);
    }

    co_return grpc::Status::OK;
}

asio::awaitable<grpc::Status>
DatabaseService::resolve_control_command(
    const dbv1::ResolveControlCommandRequest& request,
    dbv1::ResolveControlCommandResponse& response) {

    if (request.has_unsent()) {
        const auto& row = request.unsent();
        if (!request.command_id().empty() || !row.command_id().starts_with("planning/2/") ||
            !control_command_error(row).empty()) {
            co_return grpc::Status{grpc::StatusCode::INVALID_ARGUMENT, "invalid unsent command"};
        }
        bool closed = false;
        try {
            co_await database_.run([&](pqxx::work& tx) { closed = cancel_unsent_command(tx, row); });
        } catch (const std::exception& error) {
            co_return database_error(error);
        }
        if (!closed) {
            co_return grpc::Status{grpc::StatusCode::FAILED_PRECONDITION, "unsent command mismatch"};
        }
        response.set_cancelled_before_send(true);
        co_return grpc::Status::OK;
    }

    if (request.command_id().empty()) {
        co_return grpc::Status{
            grpc::StatusCode::INVALID_ARGUMENT,
            "command_id is required"
        };
    }

    bool found = false;

    try {
        co_await database_.run([&](pqxx::work& tx) {
            found = ::resolve_control_command(
                tx, request.command_id());
        });
    } catch (const std::exception& error) {
        co_return database_error(error);
    }

    if (!found) {
        co_return grpc::Status{
            grpc::StatusCode::NOT_FOUND,
            "command not found"
        };
    }

    co_return grpc::Status::OK;
}

asio::awaitable<grpc::Status> DatabaseService::dispatch_add_receipt(const dbv1::DispatchAddReceiptRequest& request, dbv1::DispatchAddReceiptResponse& response) {
    using Request = dbv1::DispatchAddReceiptRequest;
    using Response = dbv1::DispatchAddReceiptResponse;

    const auto operation = request.operation();
    if ((operation != Request::LOOKUP && operation != Request::CLAIM &&
         operation != Request::SAVE_REPLY) ||
        request.mission_id().empty() || request.request_bytes().empty() ||
        ((operation == Request::SAVE_REPLY) != !request.reply_bytes().empty())) {
        co_return grpc::Status{grpc::StatusCode::INVALID_ARGUMENT,
                               "invalid dispatch receipt request"};
    }

    auto hex = [](const std::string& bytes) {
        std::string encoded;
        encoded.reserve(bytes.size() * 2);
        boost::algorithm::hex(bytes.begin(), bytes.end(), std::back_inserter(encoded));
        return encoded;
    };

    const auto request_hex = hex(request.request_bytes());
    const auto reply_hex = hex(request.reply_bytes());
    const auto attempt = static_cast<long long>(request.attempt());
    grpc::Status result;

    try {
        co_await database_.run([&](pqxx::work& tx) {
            if (operation == Request::CLAIM) {
                const auto inserted = tx.exec(
                    "INSERT INTO dispatch_add_receipts "
                    "(mission_id,attempt,request_bytes) VALUES ($1,$2,decode($3,'hex')) "
                    "ON CONFLICT (mission_id) DO NOTHING RETURNING mission_id",
                    pqxx::params{request.mission_id(), attempt, request_hex});

                if (!inserted.empty()) {
                    response.set_state(Response::CLAIMED_NOW);
                    return;
                }
            }

            const auto rows = tx.exec(
                "SELECT attempt=$2 AND request_bytes=decode($3,'hex'), "
                "encode(reply_bytes,'hex') FROM dispatch_add_receipts "
                "WHERE mission_id=$1 FOR UPDATE",
                pqxx::params{request.mission_id(), attempt, request_hex});

            if (rows.empty()) {
                if (operation == Request::SAVE_REPLY) {
                    result = grpc::Status{grpc::StatusCode::FAILED_PRECONDITION,
                                          "dispatch receipt does not exist"};
                } else {
                    response.set_state(Response::MISSING);
                }
                return;
            }

            if (!rows[0][0].as<bool>()) {
                result = grpc::Status{grpc::StatusCode::ALREADY_EXISTS,
                                      "mission was accepted with another attempt or payload"};
                return;
            }

            if (!rows[0][1].is_null()) {
                const auto encoded = rows[0][1].as<std::string>();
                std::string saved;
                boost::algorithm::unhex(encoded.begin(), encoded.end(),
                                        std::back_inserter(saved));
                if (operation == Request::SAVE_REPLY && saved != request.reply_bytes()) {
                    result = grpc::Status{grpc::StatusCode::ALREADY_EXISTS,
                                          "dispatch receipt already has a different reply"};
                    return;
                }
                response.set_state(Response::HAS_REPLY);
                response.set_reply_bytes(std::move(saved));
                return;
            }

            if (operation == Request::SAVE_REPLY) {
                tx.exec("UPDATE dispatch_add_receipts SET reply_bytes=decode($2,'hex') "
                        "WHERE mission_id=$1",
                        pqxx::params{request.mission_id(), reply_hex});
                response.set_state(Response::HAS_REPLY);
                response.set_reply_bytes(request.reply_bytes());
            } else {
                response.set_state(Response::PENDING);
            }
        });
    } catch (const std::exception& error) {
        co_return database_error(error);
    }
    co_return result;
}
