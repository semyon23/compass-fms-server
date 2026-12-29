#pragma once

#include "traffic_planning_core/model/PlanningIds.hpp"
#include "traffic_planning_core/model/Reservations.hpp"
#include "traffic_planning_core/model/Priority.hpp"
#include "traffic_planning_core/model/Flow.hpp"

#include <map>
#include <optional>

namespace traffic_planning_core {

struct PlanningState {
    std::optional<SnapshotId> last_applied;
    std::map<std::string, MotionObservation, std::less<>> observations{};
    ReservationTable reservations{};
    PassageQueue queue{};
    FlowMemory flow{};
    std::vector<RequiredExit> returns{}; // Сохраняются до сверки положения и прав.

    bool operator==(const PlanningState&) const = default;
};

} // namespace traffic_planning_core
