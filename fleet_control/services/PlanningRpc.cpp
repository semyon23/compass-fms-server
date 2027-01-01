#include "services/PlanningRpc.hpp"

#include "fleet/DispatchMission.hpp"
#include "fleet/ExecutionRecovery.hpp"

#include <boost/asio/co_spawn.hpp>
#include <boost/asio/post.hpp>

#include <exception>
#include <type_traits>
#include <utility>

namespace fleet_control::planning::dispatch {
namespace {

namespace wire = fms::dispatch::v1;
namespace db = fms::database::v1;
using Dispatch = wire::FleetDispatch::Stub;
using Database = db::ControlStorage::Stub;

struct Client {
    Services& services;
    boost::asio::io_context& control;
};

// Все параметры живут в кадре корутины до завершения agrpc.
template<auto Method, class Response, class Stub, class Input>
asio::awaitable<std::pair<grpc::Status, Response>> call(Services& services, Stub& stub, Input input) {
    Response response;
    auto status = co_await services.call<Method>(stub, input, response);
    co_return std::make_pair(std::move(status), std::move(response));
}

template<auto Method, class Response, class Stub, class Input, class Finish>
void submit(Client client, Stub& stub, Input input, Finish finish) {
    asio::co_spawn(client.control, call<Method, Response>(client.services, stub, std::move(input)),
        [finish = std::move(finish)](std::exception_ptr error, std::pair<grpc::Status, Response> result) {
            auto& [status, response] = result;
            finish(error ? grpc::StatusCode::UNKNOWN : status.error_code(), std::move(response));
        });
}

void save(Client client, Transport::Record row, Reply<Storage> reply) {
    db::PutControlCommandRequest input;
    *input.mutable_command() = std::move(row);
    submit<&Database::PrepareAsyncPutControlCommand, db::PutControlCommandResponse>(
        client, *client.services.control, std::move(input),
        [reply](grpc::StatusCode code, db::PutControlCommandResponse response) {
            if (code == grpc::StatusCode::OK) {
                reply(response.resolved() ? Storage::Conflict : Storage::Open);
            } else if (code == grpc::StatusCode::ALREADY_EXISTS || code == grpc::StatusCode::INVALID_ARGUMENT ||
                       code == grpc::StatusCode::FAILED_PRECONDITION) {
                reply(Storage::Conflict);
            } else {
                reply(Storage::Uncertain);
            }
        });
}

void discard(Client client, Transport::Record row, Reply<bool> reply) {
    db::ResolveControlCommandRequest input;
    *input.mutable_unsent() = std::move(row);
    submit<&Database::PrepareAsyncResolveControlCommand, db::ResolveControlCommandResponse>(
        client, *client.services.control, std::move(input),
        [reply](grpc::StatusCode code, db::ResolveControlCommandResponse response) {
            reply(code == grpc::StatusCode::OK && response.cancelled_before_send());
        });
}

void transmit(Client client, Request request, std::optional<wire::MotionScope> scope, Reply<MotionResponse> reply) {
    auto finish = [reply](grpc::StatusCode code, auto result) {
        if (code == grpc::StatusCode::OK) reply(std::move(result));
        else reply(std::monostate{});
    };
    auto& stub = *client.services.dispatch;
    std::visit([&](auto command) {
        using CommandType = decltype(command);
        constexpr bool add = std::is_same_v<CommandType, wire::AddMissionRequest>;
        if (scope) {
            std::conditional_t<add, wire::RecoveryAddRequest, wire::RecoveryExtendRequest> envelope;
            *envelope.mutable_scope() = std::move(*scope);
            *envelope.mutable_command() = std::move(command);
            if constexpr (add)
                submit<&Dispatch::PrepareAsyncAddMissionDuringRecovery, wire::AddMissionResponse>(
                    client, stub, std::move(envelope), finish);
            else
                submit<&Dispatch::PrepareAsyncExtendMissionDuringRecovery, wire::ExtendMissionResponse>(
                    client, stub, std::move(envelope), finish);
        } else if constexpr (add) {
            submit<&Dispatch::PrepareAsyncAddMission, wire::AddMissionResponse>(client, stub, std::move(command), finish);
        } else {
            submit<&Dispatch::PrepareAsyncExtendMission, wire::ExtendMissionResponse>(
                client, stub, std::move(command), finish);
        }
    }, std::move(request));
}

asio::awaitable<Observation> read_execution(Services& services, wire::GetMissionRequest request) {
    // Адресный GetMission в Dispatch опирается на краткоживущий снимок активных попыток.
    // После Add даже неистёкший снимок может ещё не содержать новую миссию.
    wire::GetRecoveryInventoryRequest query;
    wire::GetRecoveryInventoryResponse inventory;
    auto& dispatch = *services.dispatch;
    auto status = co_await services.call<&Dispatch::PrepareAsyncGetRecoveryInventory>(dispatch, query, inventory);
    if (!status.ok() || inventory.instance_id() != request.expected_instance_id() ||
        !request.has_expected_add_attempt() ||
        !confirms_active(inventory, request.expected_robot_id(), request.mission_id(), request.expected_add_attempt()))
        co_return std::nullopt;

    wire::GetMissionResponse current;
    status = co_await services.call<&Dispatch::PrepareAsyncGetMission>(dispatch, request, current);
    if (!status.ok()) co_return std::nullopt;
    co_return current;
}

Preparation build(const Offers& offers, const StartInput& input, std::uint32_t attempt) {
    try {
        return prepare_start(offers, input.mission, input.profile, input.observation, attempt, input.search);
    } catch (const std::exception&) {
        return std::unexpected(Issue::InvalidStep);
    }
}

} // namespace

Transport planning_transport(Services& services, asio::io_context& control,
                              asio::any_io_executor worker, StartLookup lookup) {
    const Client client{services, control};
    return {
        .prepare = [worker, lookup = std::move(lookup), io = control.get_executor()]
                   (Offers offers, std::uint32_t attempt, Reply<Preparation> reply) {
            auto input = lookup(*offers.commands.begin()->second);
            if (!input) {
                reply(std::unexpected(Issue::WrongAssignment));
                return;
            }
            asio::post(worker, [input = std::move(*input), offers = std::move(offers), attempt, reply, io] {
                auto result = build(offers, input, attempt);
                asio::post(io, [reply, result = std::move(result)]() mutable { reply(std::move(result)); });
            });
        },
        .save = [client](Transport::Record row, Reply<Storage> reply) {
            save(client, std::move(row), std::move(reply));
        },
        .discard = [client](Transport::Record row, Reply<bool> reply) {
            discard(client, std::move(row), std::move(reply));
        },
        .send = [client](Request command, std::optional<wire::MotionScope> scope, Reply<MotionResponse> reply) {
            transmit(client, std::move(command), std::move(scope), std::move(reply));
        },
        .read = [client](wire::GetMissionRequest request, Reply<Observation> reply) {
            asio::co_spawn(client.control, read_execution(client.services, std::move(request)),
                [reply](std::exception_ptr error, Observation result) {
                    reply(error ? std::nullopt : std::move(result));
                });
        },
        .cancel = [client](wire::CancelMissionRequest request, Reply<bool> reply) {
            submit<&Dispatch::PrepareAsyncCancelMission, wire::CancelMissionResponse>(
                client, *client.services.dispatch, std::move(request),
                [reply](grpc::StatusCode code, wire::CancelMissionResponse) { reply(code == grpc::StatusCode::OK); });
        }
    };
}

CommandChannel map_channel(runtime::PlanningRuntime& runtime, std::string map_id,
                           runtime::Clock clock, AdmissionLookup access,
                           Reply<DeliveryEvent> report, Transport transport) {
    ChannelOwner owner{
        [&runtime, map_id](runtime::Update action) { return runtime.post(map_id, std::move(action)); },
        [clock = std::move(clock)] { return clock().elapsed; },
        [map_id, access = std::move(access)](const Destination& target) -> std::optional<Admission> {
            if (target.map != map_id) return {};
            return access(target);
        },
        std::move(report)
    };
    return CommandChannel{std::move(owner), std::move(transport)};
}

asio::awaitable<grpc::Status> watch_missions(Services& services, MissionStream& stream, MissionUpdate receive) {
    wire::StreamMissionStatusRequest request;
    wire::MissionStatusUpdate update;
    std::string instance;
    bool invalid = false;
    if (co_await stream.start(*services.dispatch, request, asio::use_awaitable)) {
        while (co_await stream.read(update, asio::use_awaitable)) {
            if (instance.empty() && update.has_snapshot()) instance = update.snapshot().instance_id();
            else if (update.has_snapshot()) invalid = true;
            if (instance.empty() || invalid) {
                invalid = true;
                stream.context().TryCancel();
                break;
            }
            receive(instance, update);
        }
    }
    auto status = co_await stream.finish(asio::use_awaitable);
    if (invalid) co_return grpc::Status{grpc::StatusCode::DATA_LOSS, "invalid mission snapshot"};
    co_return status;
}

} // namespace fleet_control::planning::dispatch
