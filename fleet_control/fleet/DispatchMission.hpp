#pragma once

#include "fleet/DispatchCommands.hpp"
#include "missions/Mission.hpp"

namespace fleet_control::planning::dispatch {

// Вызывается вне владельца карты на неизменяемых копиях входов. Отправки и записи в журнал здесь нет.
[[nodiscard]] std::expected<PreparedRequest, Issue>
prepare_start(const Offers& offers, const Mission& job, const robot::RobotProfile& profile,
              const robot::RobotObservation& observation, std::uint32_t add_attempt,
              traffic_planning_core::GroupSearchOptions options);

} // namespace fleet_control::planning::dispatch
