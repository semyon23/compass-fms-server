#pragma once

#include "alarms/TrafficWarning.hpp"
#include "planning/movement/Status.hpp"

#include <map>
#include <vector>

namespace fleet_control::alarms {

// AlarmEngine получает полный список по всем картам. Обновление одной карты не снимает чужую тревогу.
class MovementWarnings {
public:
    [[nodiscard]] std::vector<TrafficWarning> update(const planning::movement::Status& status);
    [[nodiscard]] std::vector<TrafficWarning> remove(const std::string& map);

private:
    struct Wait {
        planning::movement::Blockage cause;
        traffic_planning_core::Milliseconds since;
    };
    struct Floor {
        traffic_planning_core::SnapshotId source;
        traffic_planning_core::Milliseconds at{};
        std::map<std::string, Wait> waits;
    };
    std::map<std::string, Floor> floors_;
    [[nodiscard]] std::vector<TrafficWarning> current() const;
};

} // namespace fleet_control::alarms
