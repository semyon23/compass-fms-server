#pragma once

#include "fleet/DispatchCommands.hpp"
#include "fleet/PlanningObservations.hpp"

#include <optional>
#include <set>
#include <span>

namespace fleet_control::planning::dispatch::journal {

struct Grant {
    std::string command_id;
    snapshots::IssuedMove issued;
    fms::v1::Mission effective;
    std::size_t confirmed_before{};
};

struct History {
    assignment::Binding binding;
    fms::dispatch::v1::AddMissionRequest accepted;
    Grant latest;
    std::optional<Grant> previous;
    std::set<std::string> command_ids;
    bool cancellation{};
};

// Только одна попытка назначения. Пропущенная ревизия делает границу выданного пути неизвестной.
[[nodiscard]] std::expected<History, Issue>
replay(const traffic_planning_core::PlanningEnvironment& environment, const mission_planning_core::MissionRequest& job,
       std::span<const fms::database::v1::StoredControlCommand> rows);

} // namespace fleet_control::planning::dispatch::journal
