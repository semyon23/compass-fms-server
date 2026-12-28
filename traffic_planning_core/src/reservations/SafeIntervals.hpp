#pragma once

#include "traffic_planning_core/model/Reservations.hpp"

namespace traffic_planning_core::reservations {

struct Availability {
    std::vector<TimeWindow> free;
    std::vector<ReservationConflict> dependencies;
};

std::vector<TimeWindow> complement(std::vector<TimeWindow> occupied, Milliseconds now);

// Окна пригодны для поиска. Действующие права сохраняются до фактического выхода.
class Calendar {
public:
    Calendar(const ReservationTable& table, std::string robot, Milliseconds now)
        : table_(table), robot_(std::move(robot)), now_(now) {}
    [[nodiscard]] Availability availability(const ReservationSpace& space) const;

private:
    const ReservationTable& table_;
    std::string robot_;
    Milliseconds now_;
};

} // namespace traffic_planning_core::reservations
