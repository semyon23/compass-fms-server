#pragma once

#include "fleet/RecoveryCycle.hpp"
#include "maps/PlanningMaps.hpp"
#include "missions/MissionStore.hpp"

class MapStore;

namespace fleet_control::planning::dispatch {

[[nodiscard]] RecoveryTransport recovery_transport(Services& services, boost::asio::io_context& control,
                                                   MissionStore& missions, const MapStore& maps);

struct RecoverySettings {
    snapshots::Milliseconds state_timeout;
    snapshots::Milliseconds waiting_allowance;
};

[[nodiscard]] RecoveryOwner recovery_owner(runtime::PlanningRuntime& runtime, std::string map_id,
                                           PlanningMaps& maps, MissionStore& missions, runtime::Clock clock,
                                           RecoverySettings settings,
                                           std::function<void(const std::string&, RecoveryFault)> report);

} // namespace fleet_control::planning::dispatch
