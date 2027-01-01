#pragma once

#include <cmath>
#include <utility>

namespace fleet_control::planning::environment {

// В редакторе ось v направлена вниз. Угол origin задаёт поворот изображения в мире.
class MapCoordinates {
public:
    MapCoordinates(double height, double resolution, double x, double y, double yaw)
        : height_(height), resolution_(resolution), x_(x), y_(y), cosine_(std::cos(yaw)), sine_(std::sin(yaw)) {}

    [[nodiscard]] std::pair<double, double> world(double u, double v) const {
        const double x = u * resolution_;
        const double y = (height_ - v) * resolution_;
        return {x_ + (cosine_ * x - sine_ * y), y_ + (sine_ * x + cosine_ * y)};
    }

private:
    double height_;
    double resolution_;
    double x_;
    double y_;
    double cosine_;
    double sine_;
};

} // namespace fleet_control::planning::environment
