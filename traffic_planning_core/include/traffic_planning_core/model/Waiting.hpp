#pragma once

#include "traffic_planning_core/model/Priority.hpp"

namespace traffic_planning_core {

enum class WaitReason { Occupied, Committed, Pending, RequiredExit, Section, Spacing };

struct WaitDependency {
    Passage waiting;
    std::string owner;
    std::size_t owner_visit;
    WaitReason reason;
    ReservationSpace required;
    bool operator==(const WaitDependency&) const = default;
};

enum class CycleAction {
    ContinueBase, Advance, Detour, Yield, AwaitConfirmation, InsufficientData, SearchLimitReached, NeedsControl
};

struct WaitCycle {
    std::vector<std::string> members;
    CycleAction action{CycleAction::NeedsControl};
    std::optional<std::string> robot_id{};
    // Только первый проверенный манёвр от конца base. Дальнейший ход требует нового State.
    std::vector<std::string> edges{};
    std::size_t attempts{};
    bool operator==(const WaitCycle&) const = default;
};

struct WaitReport {
    std::vector<WaitDependency> dependencies{};
    std::vector<WaitCycle> cycles{};
    std::vector<ClearPath> clearances{}; // Запросы к Control для подтверждённо стоящих без цели.
    std::vector<RequiredExit> returns{}; // Известный обратный ход из тупика в дополнение к данным Control.
};

} // namespace traffic_planning_core
