#pragma once

#include "traffic_planning_core/model/Reservations.hpp"

namespace traffic_planning_core::reservations {

struct Availability {
    std::vector<TimeWindow> free;
    std::vector<ReservationConflict> dependencies;
};

std::vector<TimeWindow> complement(std::vector<TimeWindow> occupied, Milliseconds now);

// Ограничение конкретного посещения в одной ветви группового поиска.
struct PassageLimit {
    std::size_t visit;
    ResourceUse target;
    const PlannedReservation& leader;
    bool subsequent_visits{}; // Возврат на тот же вход до освобождения не даёт нового права.
};

// Действует только в текущем расчёте SIPP. Фактическая занятость остаётся в таблице.
struct ForecastExit {
    std::string owner;
    std::size_t visit;
    Milliseconds time;
};

// Окна пригодны для поиска. Действующие права сохраняются до фактического выхода.
class Calendar {
public:
    Calendar(const ReservationTable& table, std::string robot, Milliseconds now,
             std::span<const PassageLimit> limits = {}, std::span<const ForecastExit> exits = {})
        : table_(table), robot_(std::move(robot)), now_(now), limits_(limits), exits_(exits) {}
    [[nodiscard]] Availability availability(const ReservationSpace& space) const;
    [[nodiscard]] Milliseconds last_change() const;

private:
    const ReservationTable& table_;
    std::string robot_;
    Milliseconds now_;
    std::span<const PassageLimit> limits_;
    std::span<const ForecastExit> exits_;
    std::optional<Milliseconds> departure(const std::string& id, const RobotReservations& robot) const;
};

} // namespace traffic_planning_core::reservations
