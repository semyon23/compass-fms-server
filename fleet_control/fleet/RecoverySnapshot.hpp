#pragma once

#include "fleet/CommandChannel.hpp"
#include "fleet/ExecutionRecovery.hpp"
#include "fleet/LegacyJournal.hpp"

#include <map>
#include <set>
#include <vector>

namespace fleet_control::planning::dispatch {

enum class RecoveryFault {
    StorageUnavailable, DispatchUnavailable, IncompatibleDispatch, ChangedSnapshot, InvalidJournal,
    MissingMission, ConflictingAssignment, UnconfirmedExecution, StaleState, OwnerUnavailable, CloseFailed
};

struct RecoveryQuery {
    std::string map;
    std::string instance;
    std::set<std::string> robots;
    bool discover{};
};

using OpenJournal = fms::database::v1::ListControlCommandsResponse;
using Inventory = fms::dispatch::v1::GetRecoveryInventoryResponse;
using Checkpoint = fms::v1::GetExecutionCheckpointResponse;
using Closure = fms::database::v1::CloseMissionCommandsRequest;

struct PreviousVisit {
    MissionVisit visit;
    Checkpoint final;
};

struct ExecutionRead {
    std::vector<fms::database::v1::StoredControlCommand> commands;
    Checkpoint checkpoint;
    Observation live;
    std::optional<Mission> document;
    std::optional<RecoveryFault> failure;
    std::optional<PreviousVisit> previous{};
    // Назначение без единой команды в полном журнале и без выполнения в Dispatch.
    std::optional<Mission> unissued{};
};

struct RecoverySnapshot {
    Inventory inventory;
    std::map<std::string, ExecutionRead> robots;
};

using SnapshotResult = std::expected<RecoverySnapshot, RecoveryFault>;
[[nodiscard]] SnapshotResult collect(const RecoveryQuery& query, const Inventory& inventory, const OpenJournal& journal);
[[nodiscard]] bool consistent(const RecoveryQuery& query, const RecoverySnapshot& snapshot,
                              const Inventory& inventory, const OpenJournal& journal);
[[nodiscard]] std::optional<fms::dispatch::v1::GetMissionRequest>
live_request(const Checkpoint& checkpoint, const std::string& instance);

struct RecoveryInput {
    Mission document;
    mission_planning_core::MissionRequest request;
    std::shared_ptr<const journal::LegacyLayout> legacy;
};

struct Verified {
    recovery::Evidence evidence;
    std::optional<fms::v1::MissionStatus> status;
};

[[nodiscard]] std::expected<Verified, RecoveryFault>
verify_execution(const recovery::Ticket& ticket, const Inventory& inventory, const ExecutionRead& read,
                 snapshots::LiveState state, const traffic_planning_core::PlanningEnvironment& environment,
                 const RecoveryInput* input);

struct RecoveryTransport {
    std::function<void(RecoveryQuery, Reply<SnapshotResult>)> read;
    std::function<void(Closure, fms::v1::MissionStatus, Reply<bool>)> close;
};

} // namespace fleet_control::planning::dispatch
