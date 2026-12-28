#pragma once

namespace traffic_planning_core {

struct Point {
    double x{};
    double y{};
    bool operator==(const Point&) const = default;
};

} // namespace traffic_planning_core
