#pragma once

#include "traffic_planning_core/model/Reservations.hpp"

#include <compare>
#include <map>
#include <set>

namespace traffic_planning_core {

enum class MissionPriority { Low = 0, Normal = 1, High = 2, Critical = 3 };

struct Passage {
    std::string robot_id;
    std::size_t visit{};
    bool on_lane{};
    std::string element_id; // ID направленного ребра или узла.
    auto operator<=>(const Passage&) const = default;
};

struct PassageKey {
    std::string request_id;
    Passage passage;
    auto operator<=>(const PassageKey&) const = default;
};

struct QueueEntry {
    Milliseconds since{};
    std::optional<PassageKey> ahead{};
    std::set<PassageKey> passed{};
    std::map<PassageKey, std::string> admitted{}; // Прохождение и ID установленной команды.
    bool operator==(const QueueEntry&) const = default;
};

using PassageQueue = std::map<PassageKey, QueueEntry>;

enum class PassageOutcome { Admitted, Rejected, Used };

struct PassageReceipt {
    PassageKey passage;
    std::string command_id;
    PassageOutcome outcome;
    bool operator==(const PassageReceipt&) const = default;
};

enum class QueueReason { Protected, Inheritance, Mission, WaitingTime, GroupCost, FeasibleOrder, Extension };

struct QueueDecision {
    PassageKey first;
    PassageKey waiting;
    QueueReason reason;
    bool ready{};      // Ожидающий мог начать подход сейчас.
    bool countable{};  // Оба порядка проверены. Для зачёта ещё нужен факт проезда.
    bool operator==(const QueueDecision&) const = default;
};

enum class ClearanceStatus { NeedsGoal, AwaitingExit, NoExit };

struct ClearPath {
    PassageKey waiting;
    std::string blocker;
    ReservationSpace required; // Освободить всем габаритом. Перепроверить на новом снимке.
    ClearanceStatus status{ClearanceStatus::NeedsGoal};
    bool operator==(const ClearPath&) const = default;
};

struct PriorityTransfer {
    PassageKey source;
    Passage through; // Только до первого места, где освобождён требуемый участок.
    MissionPriority priority;
    bool operator==(const PriorityTransfer&) const = default;
};

} // namespace traffic_planning_core
