#include "services/RecoveryRpc.hpp"

#include "assignment/PlanningAssignments.hpp"
#include "maps/MapStore.hpp"
#include "missions/DispatchStatus.hpp"
#include "missions/MissionLifecycle.hpp"
#include "missions/MissionRecords.hpp"

#include <boost/asio/co_spawn.hpp>

#include <exception>
#include <stdexcept>
#include <utility>

namespace fleet_control::planning::dispatch {
namespace {

namespace wire = fms::dispatch::v1;
namespace db = fms::database::v1;
using Dispatch = wire::FleetDispatch::Stub;
using Database = db::ControlStorage::Stub;

asio::awaitable<bool> inventory(Services& services, Inventory& view) {
    wire::GetRecoveryInventoryRequest request;
    auto status = co_await services.call<&Dispatch::PrepareAsyncGetRecoveryInventory>(
        *services.dispatch, request, view);
    co_return status.ok();
}

asio::awaitable<bool> journal_rows(Services& services, OpenJournal& rows) {
    db::ListControlCommandsRequest request;
    auto status = co_await services.call<&Database::PrepareAsyncListControlCommands>(*services.control, request, rows);
    co_return status.ok();
}

asio::awaitable<std::optional<db::MissionRecord>> document(Services& services, const std::string& id) {
    db::GetMissionRequest request;
    request.set_mission_id(id);
    db::GetMissionResponse reply;
    auto status = co_await services.call<&Database::PrepareAsyncGetMission>(*services.control, request, reply);
    if (!status.ok() || !reply.has_mission() || reply.mission().mission_id() != id) co_return std::nullopt;
    co_return reply.mission();
}

asio::awaitable<void> execution(Services& services, const std::string& instance, ExecutionRead& read) {
    const auto& id = read.commands.front().command().mission_id();
    auto stored = co_await document(services, id);
    if (!stored) {
        read.failure = RecoveryFault::MissingMission;
        co_return;
    }
    try {
        read.document = mission_records::decode(*stored);
    } catch (const std::invalid_argument&) {
        read.failure = RecoveryFault::ConflictingAssignment;
        co_return;
    }
    auto query = checkpoint_request(id);
    auto status = co_await services.call<&Dispatch::PrepareAsyncGetExecutionCheckpoint>(
        *services.dispatch, query, read.checkpoint);
    if (!status.ok()) {
        read.failure = RecoveryFault::DispatchUnavailable;
        co_return;
    }
    if (stored->dispatch_final_version() &&
        (stored->dispatch_final_version() != read.checkpoint.checkpoint_version() ||
         read.checkpoint.kind() != Checkpoint::CONFIRMED_TERMINAL)) {
        read.failure = RecoveryFault::ConflictingAssignment;
        co_return;
    }
    if (auto request = live_request(read.checkpoint, instance)) {
        status = co_await services.call<&Dispatch::PrepareAsyncGetMission>(
            *services.dispatch, *request, read.live.emplace());
        if (!status.ok()) read.failure = RecoveryFault::UnconfirmedExecution;
    }
}

asio::awaitable<bool> never_sent(Services& services, const std::string& id) {
    db::ListControlCommandsRequest list;
    list.set_mission_id(id);
    list.set_include_resolved(true);
    OpenJournal history;
    const auto stored = co_await services.call<&Database::PrepareAsyncListControlCommands>(
        *services.control, list, history);
    if (!stored.ok() || history.commands_size()) co_return false;
    auto query = checkpoint_request(id);
    Checkpoint checkpoint;
    const auto status = co_await services.call<&Dispatch::PrepareAsyncGetExecutionCheckpoint>(
        *services.dispatch, query, checkpoint);
    co_return status.error_code() == grpc::StatusCode::NOT_FOUND;
}

asio::awaitable<void> parked(Services& services, MissionStore& missions, const std::string& map,
                             const std::string& instance, const std::string& robot, ExecutionRead& read) {
    // История завершённого заказа даёт только направление, без права продолжать этот заказ.
    const auto* visit = missions.catalog().last_visit(robot);
    if (visit && visit->map == map && !instance.empty() && visit->map_instance == instance &&
        !visit->mission_id.empty() && !visit->registration.empty()) {
        PreviousVisit previous{*visit, {}};
        auto request = checkpoint_request(previous.visit.mission_id);
        const auto status = co_await services.call<&Dispatch::PrepareAsyncGetExecutionCheckpoint>(
            *services.dispatch, request, previous.final);
        if (status.ok()) read.previous = std::move(previous);
        else if (status.error_code() != grpc::StatusCode::NOT_FOUND) {
            read.failure = RecoveryFault::DispatchUnavailable;
            co_return;
        }
    }
    for (const auto* job : missions.active()) {
        if (job->robot_id != robot || job->map_id != map || job->state != "ASSIGNED" ||
            job->trace.map_instance != instance || job->service || !job->trace.command.is_null()) continue;
        const auto saved = *job;
        if (co_await never_sent(services, saved.id)) read.unissued = saved;
        co_return;
    }
}

asio::awaitable<SnapshotResult> load(Services& services, RecoveryQuery query, MissionStore& missions,
                                     const MapStore& maps) {
    if (!missions.loaded()) co_return std::unexpected(RecoveryFault::StorageUnavailable);
    Inventory before;
    OpenJournal rows;
    if (!co_await inventory(services, before)) co_return std::unexpected(RecoveryFault::DispatchUnavailable);
    if (!co_await journal_rows(services, rows)) co_return std::unexpected(RecoveryFault::StorageUnavailable);
    auto result = collect(query, before, rows);
    if (!result) co_return result;
    for (auto& [robot, read] : result->robots) {
        if (read.failure) continue;
        if (!read.commands.empty()) co_await execution(services, query.instance, read);
        else co_await parked(services, missions, query.map, maps.instance(query.map), robot, read);
    }

    // Между чтением контрольных точек могла смениться привязка миссии или появиться новая команда.
    OpenJournal after;
    Inventory current;
    if (!co_await journal_rows(services, after)) co_return std::unexpected(RecoveryFault::StorageUnavailable);
    if (!co_await inventory(services, current)) co_return std::unexpected(RecoveryFault::DispatchUnavailable);
    if (!consistent(query, *result, current, after))
        co_return std::unexpected(RecoveryFault::ChangedSnapshot);
    co_return result;
}

asio::awaitable<bool> close_commands(Services& services, Closure request, fms::v1::MissionStatus final) {
    auto record = co_await document(services, request.mission_id());
    if (!record || !request.dispatch_final_version() ||
        record->dispatch_final_version() != request.dispatch_final_version() ||
        !dispatch_status::matches_final(mission_records::decode(*record), final)) co_return false;

    // База сверяет все попытки миссии. Более ранние закрытые записи не входят в открытый журнал.
    db::ListControlCommandsRequest list;
    list.set_mission_id(request.mission_id());
    list.set_include_resolved(true);
    OpenJournal history;
    auto status = co_await services.call<&Database::PrepareAsyncListControlCommands>(*services.control, list, history);
    if (!status.ok()) co_return false;
    std::set<std::string> expected(request.command_ids().begin(), request.command_ids().end());
    for (const auto& entry : history.commands()) {
        const auto& row = entry.command();
        if (row.mission_id() != request.mission_id() || row.attempt() > request.attempt()) co_return false;
        if (entry.cancelled_before_send()) continue;
        if (expected.erase(row.command_id())) continue;
        if (!entry.resolved() || row.attempt() == request.attempt()) co_return false;
        request.add_command_ids(row.command_id());
    }
    if (!expected.empty()) co_return false;
    db::CloseMissionCommandsResponse reply;
    status = co_await services.call<&Database::PrepareAsyncCloseMissionCommands>(*services.control, request, reply);
    co_return status.ok();
}

bool same_job(const Mission& left, const Mission& right) {
    if (left.id != right.id || left.robot_id != right.robot_id || left.created_at_ms != right.created_at_ms ||
        left.queued_at() != right.queued_at() || left.trace.attempt_id != right.trace.attempt_id ||
        !same_request(left, right)) return false;
    for (std::size_t i = 0; i < left.steps.size(); ++i)
        if (left.steps[i].inferred_drop_mission_id != right.steps[i].inferred_drop_mission_id) return false;
    return true;
}

} // namespace

RecoveryTransport recovery_transport(Services& services, asio::io_context& control,
                                      MissionStore& missions, const MapStore& maps) {
    return {
        [&services, &control, &missions, &maps](RecoveryQuery query, Reply<SnapshotResult> reply) {
            asio::co_spawn(control, load(services, std::move(query), missions, maps),
                [reply](std::exception_ptr error, SnapshotResult result) {
                    if (error) reply(std::unexpected(RecoveryFault::StorageUnavailable));
                    else reply(std::move(result));
                });
        },
        [&services, &control](Closure request, fms::v1::MissionStatus final, Reply<bool> reply) {
            asio::co_spawn(control, close_commands(services, std::move(request), std::move(final)),
                [reply](std::exception_ptr error, bool ok) { reply(!error && ok); });
        }
    };
}

RecoveryOwner recovery_owner(runtime::PlanningRuntime& runtime, std::string map_id, PlanningMaps& maps,
                             MissionStore& missions, runtime::Clock clock, RecoverySettings settings,
                             std::function<void(const std::string&, RecoveryFault)> report) {
    return {
        [&runtime, map_id](runtime::Update action) { return runtime.post(map_id, std::move(action)); },
        std::move(clock), settings.state_timeout,
        [&missions](const std::string& robot) -> ExpectedAssignment {
            if (!missions.loaded()) return std::unexpected(RecoveryFault::StorageUnavailable);
            std::optional<std::string> result;
            for (const auto* job : missions.active()) {
                if (job->robot_id != robot || job->state == "QUEUED") continue;
                if (result) return std::unexpected(RecoveryFault::ConflictingAssignment);
                result = job->id;
            }
            return result;
        },
        [&missions, &maps, settings](const Mission& saved, const traffic_planning_core::PlanningEnvironment& env)
            -> std::optional<RecoveryInput> {
            const auto* stations = maps.stations(env.id);
            const auto* document = maps.document(env.id);
            const auto* current = missions.catalog().latest(saved.id);
            if (!stations || !document || (current && !same_job(saved, *current)) || (!current && !saved.finished()))
                return {};
            const auto& job = current ? *current : saved;
            try {
                auto request = assignment::mission_request(job, env.network(), *stations);
                RecoveryInput input{job, std::move(request), {}};
                auto layout = journal::legacy_layout(env.id, *document, settings.waiting_allowance);
                if (layout) input.legacy = std::make_shared<const journal::LegacyLayout>(std::move(*layout));
                return input;
            } catch (const std::invalid_argument&) {
                return {};
            }
        },
        [&missions](const fms::v1::MissionStatus& status, std::uint64_t version, const std::string& verified_command) {
            auto* current = missions.find(status.mission_id());
            // Финал уже мог уйти из каталога. Его версию и документ повторно проверяет close_commands.
            if (!current) return version != 0;
            auto projected = dispatch_status::project(*current, status, verified_command);
            if (!projected || projected->finished() != (version != 0) ||
                (!version && projected->state != "RUNNING")) return false;
            *current = std::move(*projected);
            missions.changed(*current, "recovery", version);
            return true;
        },
        std::move(report),
        [&missions](const Mission& saved) {
            auto* current = missions.find(saved.id);
            if (!current || !same_job(saved, *current) || !current->trace.command.is_null() ||
                current->trace.revision != saved.trace.revision ||
                !mission_lifecycle::return_unstarted(*current)) return false;
            missions.changed(*current, "recovery_before_send");
            return true;
        }
    };
}

} // namespace fleet_control::planning::dispatch
