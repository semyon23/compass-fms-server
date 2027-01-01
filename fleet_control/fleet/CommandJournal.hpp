#pragma once

#include "fleet/DispatchCommands.hpp"
#include "fleet/PlanningObservations.hpp"

#include <nlohmann/json_fwd.hpp>

#include <optional>
#include <set>
#include <span>
#include <vector>

namespace fleet_control::planning::dispatch::journal {

[[nodiscard]] nlohmann::json saved_tolerance(std::optional<double> tolerance);

struct Grant {
    std::string command_id;
    snapshots::IssuedMove issued;
    fms::v1::Mission effective;
    std::size_t confirmed_before{};
    std::size_t step_index{};
};

struct CompletedGrant {
    std::uint32_t revision{};
    std::uint32_t minimum_attempt{1};
};

struct History {
    assignment::Binding binding;
    fms::dispatch::v1::AddMissionRequest accepted;
    Grant latest;
    std::optional<Grant> previous;
    std::set<std::string> command_ids;
    bool cancellation{};
    std::vector<CompletedGrant> prefix;
};

// Dispatch начинает следующий шаг и повтор без нового AddMission.
[[nodiscard]] bool select_step(History& history, const traffic_planning_core::PlanningEnvironment& environment,
                               std::size_t index, std::uint32_t attempt);

// Только одна попытка назначения. Пропущенная ревизия делает границу выданного пути неизвестной.
[[nodiscard]] std::expected<History, Issue>
replay(const traffic_planning_core::PlanningEnvironment& environment, const mission_planning_core::MissionRequest& job,
       std::span<const fms::database::v1::StoredControlCommand> rows);

} // namespace fleet_control::planning::dispatch::journal
