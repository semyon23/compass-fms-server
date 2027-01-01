#include "../include/DatabaseWriter.hpp"

#include <boost/asio/as_tuple.hpp>
#include <boost/asio/co_spawn.hpp>
#include <boost/asio/use_awaitable.hpp>

#include "spdlog/spdlog.h"

namespace dbv1 = fms::database::v1;

using SaveRobotStatusRPC = agrpc::ClientRPC<&dbv1::DispatchStorage::Stub::PrepareAsyncSaveRobotStatus>;
using SaveFactsheetRPC   = agrpc::ClientRPC<&dbv1::DispatchStorage::Stub::PrepareAsyncSaveFactsheet>;

constexpr auto kTimeout = std::chrono::seconds(3);      // один вызов базы
constexpr auto kRetryDelay = std::chrono::seconds(2);   // пауза, если база недоступна

bool is_unavailable(const grpc::Status& result) {
    return result.error_code() == grpc::StatusCode::UNAVAILABLE ||
           result.error_code() == grpc::StatusCode::DEADLINE_EXCEEDED;
}

static std::shared_ptr<grpc::Channel> storage_channel(const std::string& address) {
    grpc::ChannelArguments args;
    args.SetMaxReceiveMessageSize(32 * 1024 * 1024);
    return grpc::CreateCustomChannel(address, grpc::InsecureChannelCredentials(), args);
}


DatabaseWriter::DatabaseWriter(agrpc::GrpcContext& grpc_context, asio::io_context& io_context, const std::string& address)
    : grpc_context_(grpc_context),
      io_context_(io_context),
      //stub_(dbv1::DispatchStorage::NewStub(grpc::CreateChannel(address, grpc::InsecureChannelCredentials()))),
      stub_(dbv1::DispatchStorage::NewStub(storage_channel(address))),
      action_ready_(io_context, 1),
      action_retry_(io_context),
      wakeup_(io_context, 1),
      retry_timer_(io_context) {}

void DatabaseWriter::start() {
    const auto done = [](std::exception_ptr error) {
        if (!error) return;
        try {
            std::rethrow_exception(error);
        } catch (const std::exception& e) {
            spdlog::error("[database] writer failed: {}", e.what());
        }
    };
    asio::co_spawn(io_context_, run(), done);
    asio::co_spawn(io_context_, write_actions(), done);
}

void DatabaseWriter::stop() {
    action_ready_.close();
    action_retry_.cancel();
    stopped_ = true;
    wakeup_.close();
    retry_timer_.cancel();
}

// Unlike RobotStatus, transitions cannot be coalesced. Retry only the database write.
void DatabaseWriter::save_action(dbv1::OperatorActionReport action) {
    actions_.push_back(std::move(action));
    action_ready_.try_send(boost::system::error_code{});
}

asio::awaitable<void> DatabaseWriter::write_actions() {
    using RPC = agrpc::ClientRPC<&dbv1::DispatchStorage::Stub::PrepareAsyncReportOperatorAction>;
    while (!stopped_) {
        if (actions_.empty()) {
            auto [error] = co_await action_ready_.async_receive(asio::as_tuple(asio::use_awaitable));
            if (error) break;
            continue;
        }
        grpc::ClientContext context;
        context.set_deadline(std::chrono::system_clock::now() + kTimeout);
        dbv1::OperatorCommandReply response;
        auto status = co_await RPC::request(grpc_context_, *stub_, context, actions_.front(),
                                            response, asio::use_awaitable);
        if (stopped_) break;
        if (is_unavailable(status)) {
            action_retry_.expires_after(kRetryDelay);
            co_await action_retry_.async_wait(asio::as_tuple(asio::use_awaitable));
            continue;
        }
        if (!status.ok() || response.command_json().empty())
            spdlog::warn("[database] rejected action report {}", actions_.front().command_id());
        actions_.pop_front();
    }
}

void DatabaseWriter::save_status(const fms::v1::RobotStatus& status) {
    pending_[status.robot_id()] = status;
    wakeup_.try_send(boost::system::error_code{});
}

asio::awaitable<void> DatabaseWriter::run() {
    while (!stopped_) {
        if (pending_.empty()) {
            auto [ec] = co_await wakeup_.async_receive(asio::as_tuple(asio::use_awaitable));
            if (ec) {
                break;
            }
            continue;
        }

        auto batch = std::move(pending_);
        pending_.clear();
        bool retry = false;
        for (auto& [robot_id, status] : batch) {
            grpc::Status result = co_await send_status(status);
            report(robot_id, result);
            if (is_unavailable(result)) {
                pending_.try_emplace(robot_id, std::move(status));   // за это время мог прийти статус новее — он важнее
                retry = true;
            }
        }

        if (retry && !stopped_) {
            retry_timer_.expires_after(kRetryDelay);
            co_await retry_timer_.async_wait(asio::as_tuple(asio::use_awaitable));
        }
    }
}

asio::awaitable<grpc::Status> DatabaseWriter::send_status(const fms::v1::RobotStatus& status) {
    grpc::ClientContext context;
    context.set_deadline(std::chrono::system_clock::now() + kTimeout);
    dbv1::SaveRobotStatusRequest request;
    *request.mutable_status() = status;
    dbv1::SaveRobotStatusResponse response;
    co_return co_await SaveRobotStatusRPC::request(grpc_context_, *stub_, context, request, response,
                                                    asio::use_awaitable);
}

asio::awaitable<bool> DatabaseWriter::save_factsheet(const std::string& robot_id, const std::string& json,
                                                     const google::protobuf::Timestamp& received_at, const std::string& registration, std::int64_t revision) {
    grpc::ClientContext context;
    context.set_deadline(std::chrono::system_clock::now() + kTimeout);
    dbv1::SaveFactsheetRequest request;
    request.set_robot_id(robot_id);
    request.set_registration_id(registration);
    request.set_factsheet_json(json);
    request.set_revision(revision);
    *request.mutable_received_at() = received_at;
    dbv1::SaveFactsheetResponse response;
    grpc::Status result = co_await SaveFactsheetRPC::request(grpc_context_, *stub_, context, request, response,
                                                             asio::use_awaitable);
    report(robot_id, result);
    co_return result.ok();
}

// Лог без спама: о пропаже базы и о незарегистрированном роботе — один раз, пока не изменится
void DatabaseWriter::report(const std::string& robot_id, const grpc::Status& result) {
    if (result.ok()) {
        if (!available_) {
            spdlog::info("[database] fleet_database is available again");
            available_ = true;
        }
        not_registered_.erase(robot_id);
    } else if (is_unavailable(result)) {
        if (available_) {
            spdlog::warn("[database] fleet_database unavailable ({}), retrying every {} s",
                         result.error_message(), kRetryDelay.count());
            available_ = false;
        }
    } else if (result.error_code() == grpc::StatusCode::NOT_FOUND) {
        if (not_registered_.insert(robot_id).second) {
            spdlog::warn("[database] robot {} is not registered in fleet_database, its data is not saved", robot_id);
        }
    } else {
        spdlog::error("[database] save for robot {} failed: {} {}", robot_id,
                      static_cast<int>(result.error_code()), result.error_message());
    }
}

asio::awaitable<grpc::Status> DatabaseWriter::dispatch_add_receipt(
    const dbv1::DispatchAddReceiptRequest& request,
    dbv1::DispatchAddReceiptResponse& response) {
    using RPC = agrpc::ClientRPC<
        &dbv1::DispatchStorage::Stub::PrepareAsyncDispatchAddReceipt>;

    grpc::ClientContext context;
    context.set_deadline(std::chrono::system_clock::now() + kTimeout);
    co_return co_await RPC::request(grpc_context_, *stub_, context,
                                    request, response, asio::use_awaitable);
}

asio::awaitable<grpc::Status> DatabaseWriter::save_execution(
    const dbv1::SaveMissionExecutionRequest& request) {
    using RPC = agrpc::ClientRPC<&dbv1::DispatchStorage::Stub::PrepareAsyncSaveMissionExecution>;

    grpc::ClientContext context;
    context.set_deadline(std::chrono::system_clock::now() + kTimeout);
    dbv1::SaveMissionExecutionResponse response;
    co_return co_await RPC::request(grpc_context_, *stub_, context, request, response,
                                    asio::use_awaitable);
}

asio::awaitable<grpc::Status> DatabaseWriter::load_snapshot(dbv1::LoadDispatchSnapshotResponse& response, bool recovery_only) {
    using RPC = agrpc::ClientRPC<
        &dbv1::DispatchStorage::Stub::PrepareAsyncLoadDispatchSnapshot>;

    dbv1::LoadDispatchSnapshotRequest request;
    request.set_recovery_only(recovery_only);
    grpc::ClientContext context;
    context.set_deadline(std::chrono::system_clock::now() + kTimeout);

    co_return co_await RPC::request(grpc_context_, *stub_, context, request, response, asio::use_awaitable);
}

asio::awaitable<grpc::Status> DatabaseWriter::get_execution_checkpoint(
    const fms::v1::GetExecutionCheckpointRequest& request,
    fms::v1::GetExecutionCheckpointResponse& response) {
    using RPC = agrpc::ClientRPC<
        &dbv1::DispatchStorage::Stub::PrepareAsyncGetExecutionCheckpoint>;

    grpc::ClientContext context;
    context.set_deadline(std::chrono::system_clock::now() + kTimeout);
    co_return co_await RPC::request(grpc_context_, *stub_, context, request, response,
                                    asio::use_awaitable);
}
