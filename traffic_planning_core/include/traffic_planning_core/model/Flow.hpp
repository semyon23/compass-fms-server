#pragma once

#include "traffic_planning_core/model/Motion.hpp"

#include <compare>
#include <map>

namespace traffic_planning_core {

enum class FlowPhase { Free, Forward, Reverse, Draining, Blocked };

struct CorridorEntry {
    std::string robot_id;
    std::string order_id;
    std::string step_id;
    std::size_t visit{};
    std::string edge;
    auto operator<=>(const CorridorEntry&) const = default;
};

struct FlowMemory {
    std::map<CorridorEntry, Milliseconds> waiting_since{};
    std::map<std::size_t, bool> next_direction{};
    // После смены заказа хвост может остаться на прежнем участке.
    std::map<std::size_t, std::map<std::string, bool>> occupied{};
    bool operator==(const FlowMemory&) const = default;
};

struct FollowingGap {
    std::string leader;
    std::string follower;
    double available_m{}; // Между уже расширенными контурами по ходу движения.
    std::optional<double> required_m{}; // Остаток общего или местного зазора за вычетом запасов профилей.
    bool operator==(const FollowingGap&) const = default;
};

struct SectionFlow {
    FlowPhase phase{FlowPhase::Free};
    std::optional<bool> forward{}; // Относительно порядка проездов участка.
    std::vector<std::string> holders{}; // Включая ранее выданные и неподтверждённые въезды.
    std::vector<std::string> entries{}; // Совместимые кандидаты текущего расчёта.
    std::vector<FollowingGap> gaps{};
    bool operator==(const SectionFlow&) const = default;
};

enum class FlowReason {
    EndOfRoute, NoStop, UnsafeBase, InsufficientData, PendingCommand, Occupied, Spacing,
    Opposing, Draining, Capacity, InconsistentFlow, RequiredExit, PlanChanged, ScheduledWait, WaitCycle,
    CommandLimit, PassageOrder, NoSchedule, BaseSufficient, TargetDistance, BeforeCrossing
};

struct FlowLimit {
    std::size_t base_end{};
    std::optional<std::size_t> through{}; // Совместимая остановка на текущем пути, без выдачи.
    FlowReason reason{FlowReason::EndOfRoute};
    std::optional<std::string> blocker{};
    bool operator==(const FlowLimit&) const = default;
};

using FlowLimits = std::map<std::string, FlowLimit, std::less<>>;

struct FlowReview {
    std::vector<SectionFlow> sections{}; // Индексы TransportNetwork::sections.
    FlowLimits limits{};
    FlowMemory memory{};
    bool operator==(const FlowReview&) const = default;
};

} // namespace traffic_planning_core
