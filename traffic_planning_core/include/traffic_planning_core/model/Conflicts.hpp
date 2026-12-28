#pragma once

#include "traffic_planning_core/model/Reservations.hpp"

namespace traffic_planning_core {

// Связь требует совместной оценки. Попутное движение само по себе не запрещено.
enum class ConflictKind { SharedResource, Opposing, Exclusive, Following, Geometry, RequiredExit, UnknownPosition };

struct ConflictVisit {
    Protection protection{};
    std::size_t visit{};
    bool on_lane{};
    bool operator==(const ConflictVisit&) const = default;
};

struct ConflictEvent {
    ConflictKind kind;
    std::optional<ConflictVisit> first{};
    std::optional<ConflictVisit> second{};
    std::optional<ResourceUse> resource{}; // Для участка направление со стороны первого участника.
    std::optional<TimeWindow> overlap{};   // Отсутствует при неизвестном времени или ожидании до входа.
    std::optional<Milliseconds> delayed_until{};
    bool operator==(const ConflictEvent&) const = default;
};

struct ConflictLink {
    std::string first;
    std::string second;
    std::vector<ConflictEvent> events{};
    bool operator==(const ConflictLink&) const = default;
};

struct ConflictGraph {
    std::vector<ConflictLink> links{};
    std::vector<std::vector<std::string>> groups{}; // Включая независимых участников по одному.
    bool operator==(const ConflictGraph&) const = default;
};

} // namespace traffic_planning_core
