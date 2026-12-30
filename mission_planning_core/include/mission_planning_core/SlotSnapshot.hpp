#pragma once

#include "mission_planning_core/AssignmentSnapshot.hpp"

#include <cstddef>
#include <string>
#include <vector>

namespace mission_planning_core {

enum class SlotState { Unknown, Free, Reserved, Occupied };

// Один ID на одно физическое место, независимо от количества подъездов.
struct ServiceSlot {
    std::string slot_id;
    MissionType type{}; // Только Parking или Charging.
    SlotState state{SlotState::Unknown};
    std::vector<Arrival> arrivals;
    std::vector<ActionSignature> required_actions{};
};

struct SlotAccess {
    std::string slot_id;
    std::string arrival_node_id;
};

struct SlotRequest {
    std::string request_id;
    RobotSnapshot robot;
    MissionType type{};
    std::vector<SlotAccess> permitted; // Control подтвердил совместимость, возможность въезда и выезда.
    std::size_t charging_rank{}; // Меньшее значение раньше. При равном заряде ранги совпадают.
};

struct SlotSnapshot {
    SnapshotId id;
    std::vector<SlotRequest> requests; // Одна служебная потребность на робота.
    std::vector<ServiceSlot> slots;
};

} // namespace mission_planning_core
