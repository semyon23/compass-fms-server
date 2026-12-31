#pragma once

#include "fleet/DispatchCommands.hpp"

#include <span>

namespace fleet_control::planning::dispatch {

// Полный открытый журнал робота и единый снимок Dispatch. Запросы выполняет внешний сервис.
struct RecoveryRecords {
    const fms::dispatch::v1::GetRecoveryInventoryResponse& inventory;
    std::span<const fms::database::v1::StoredControlCommand> commands;
};

[[nodiscard]] fms::v1::GetExecutionCheckpointRequest checkpoint_request(const std::string& mission_id);

// После сохранения подтверждённого итога миссии в Control.
[[nodiscard]] std::expected<fms::database::v1::CloseMissionCommandsRequest, Issue>
closure_request(const MapPlanningContext& map, const std::string& robot);

[[nodiscard]] std::expected<recovery::Evidence, Issue>
recover_parked(const recovery::Ticket& ticket, const RecoveryRecords& records, snapshots::LiveState state);

[[nodiscard]] std::expected<recovery::Evidence, Issue>
recover_execution(const recovery::Ticket& ticket, const RecoveryRecords& records, snapshots::LiveState state,
                  const traffic_planning_core::PlanningEnvironment& environment,
                  const mission_planning_core::MissionRequest& job,
                  const fms::v1::GetExecutionCheckpointResponse& checkpoint,
                  const fms::dispatch::v1::GetMissionResponse* live);

} // namespace fleet_control::planning::dispatch
