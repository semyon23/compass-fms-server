#pragma once

#include "traffic_planning_core/model/Motion.hpp"

#include <map>
#include <span>
#include <variant>

namespace traffic_planning_core {

struct NodeUse {
    std::string id;
    bool operator==(const NodeUse&) const = default;
};

struct LaneUse {
    std::size_t index;
    bool operator==(const LaneUse&) const = default;
};

struct SectionUse {
    std::size_t index;
    bool forward;
    bool exclusive;
    bool operator==(const SectionUse&) const = default;
};

struct StationUse {
    std::string id;
    bool operator==(const StationUse&) const = default;
};

struct ConflictZoneUse {
    std::string id;
    bool operator==(const ConflictZoneUse&) const = default;
};

using ResourceUse = std::variant<NodeUse, LaneUse, SectionUse, StationUse, ConflictZoneUse>;

struct ReservationSpace {
    std::size_t visit{}; // Для проезда — индекс посещения в конце ребра.
    OccupiedArea area;
    std::vector<ResourceUse> resources{};
    double minimum_gap_m{}; // Большее из минимума снимка и требований задействованных участков.
    bool operator==(const ReservationSpace&) const = default;
};

struct TimeWindow {
    Milliseconds begin{};
    std::optional<Milliseconds> end{}; // [begin, end). Нет конца — срок выхода неизвестен.
    [[nodiscard]] bool valid() const;
    [[nodiscard]] bool overlaps(const TimeWindow& other) const;
    bool operator==(const TimeWindow&) const = default;
};

struct StationaryObservation {
    std::uint64_t sequence{};
    Milliseconds observed_at{};
    Milliseconds max_age{};
    Point position;
    std::optional<std::string> station_id{};
    bool operator==(const StationaryObservation&) const = default;
};

struct Occupancy {
    ReservationSpace space;
    Milliseconds observed_at{};
    bool confirmed{};
    std::optional<StationaryObservation> stationary{};
    bool operator==(const Occupancy&) const = default;
};

struct CommittedReservation {
    ReservationSpace space;
    std::optional<std::string> pending_command{};
    bool operator==(const CommittedReservation&) const = default;
};

struct PlannedReservation {
    ReservationSpace space;
    std::optional<TimeWindow> interval{}; // Нет интервала — неизвестен даже момент входа.
    bool delayed_entry{}; // Проход сдвинут ожиданием до доступного окна.
    bool operator==(const PlannedReservation&) const = default;
};

struct ProtectedRoute {
    ExecutionId execution;
    std::string origin;
    std::vector<std::string> edges; // Только выданная и потенциально выданная части.
    std::size_t base_end{};
    std::optional<PendingExtension> pending{};
    std::map<std::size_t, std::string> stations{};
    std::optional<std::string> rejected_command{};
    bool operator==(const ProtectedRoute&) const = default;
};

struct RobotReservations {
    std::optional<Occupancy> occupancy{};
    std::optional<ProtectedRoute> route{};
    std::vector<CommittedReservation> committed{};
    std::vector<PlannedReservation> planned{};
    bool unbounded{true}; // Невозможно доказать границу возможного положения.
    bool operator==(const RobotReservations&) const = default;
};

enum class Protection { Occupied, Committed, Pending, Forecast, Unknown, Requested, RequiredExit };

struct ReservationConflict {
    std::string owner;
    std::size_t owner_visit{};
    std::size_t requested_visit{};
    Protection protection{};
    bool spacing_only{}; // Контуры и ресурсы свободны, но не выдержан зазор.
    bool operator==(const ReservationConflict&) const = default;
};

struct SpaceRequest {
    std::string robot_id;
    ReservationSpace space;
};

struct ReservationTable {
    std::map<std::string, RobotReservations, std::less<>> robots;
    [[nodiscard]] std::optional<ReservationConflict> blocker(const std::string& robot_id,
                                                             const ReservationSpace& space) const;
    [[nodiscard]] std::vector<ReservationConflict> forecasts(const std::string& robot_id,
        const ReservationSpace& space, const TimeWindow& window) const;
    // Проверка всего набора без установки обязательств. Устанавливает их Control.
    [[nodiscard]] std::optional<ReservationConflict> check_batch(std::span<const SpaceRequest> requests) const;
    bool operator==(const ReservationTable&) const = default;
};

} // namespace traffic_planning_core
