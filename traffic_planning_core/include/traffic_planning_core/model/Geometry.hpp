#pragma once

#include "traffic_planning_core/model/Point.hpp"

#include <expected>
#include <optional>
#include <string>
#include <vector>

namespace traffic_planning_core {

using Polygon = std::vector<Point>;

struct Pose {
    Point position;
    double heading_rad{};
    bool operator==(const Pose&) const = default;
};

struct LoadFootprint {
    Polygon contour;        // В локальной системе груза.
    Pose placement{};       // Положение начала этой системы относительно робота.
    std::optional<double> top_height_m{}; // Высота верхней точки над полом.
    bool operator==(const LoadFootprint&) const = default;
};

struct SafetyMargins {
    double position_m{};
    double heading_rad{};
    double deviation_m{};
    double clearance_m{};
};

struct GeometryProfile {
    std::string id;
    std::vector<Polygon> body; // Механические контуры относительно опорной точки.
    SafetyMargins margins{};
    std::optional<double> height_m{};
    std::vector<LoadFootprint> possible_loads{}; // Проверенная граница при неизвестной загрузке.
    bool can_rotate_in_place{};
};

struct GeometryState {
    std::string profile_id;
    std::optional<double> heading_rad{};
    std::optional<std::vector<LoadFootprint>> loads{}; // Отсутствие наблюдения отличается от пустого списка.
    std::vector<LoadFootprint> pending_loads{}; // Прежние и ожидаемые грузы до подтверждения операции.
    std::optional<double> device_height_m{};
    bool operator==(const GeometryState&) const = default;
};

struct Motion {
    Pose start;
    Point end;
    double turn_rad{}; // Знаковое приращение курса. Допускается полный оборот.
};

enum class GeometryError { InvalidProfile, UnknownLoad, InvalidLoad, InvalidPose, InvalidMotion };

class Footprint {
public:
    [[nodiscard]] const std::vector<Polygon>& physical() const { return physical_; }
    [[nodiscard]] double radius_m() const { return radius_; }
    [[nodiscard]] double padding_m() const { return padding_; }
    [[nodiscard]] double clearance_m() const { return clearance_; }
    [[nodiscard]] double deviation_m() const { return deviation_; }
    [[nodiscard]] bool can_rotate_in_place() const { return can_rotate_; }
    [[nodiscard]] std::optional<double> height_m() const { return height_; }

private:
    Footprint() = default;
    std::vector<Polygon> physical_;
    double radius_{};
    double padding_{};
    double clearance_{};
    double deviation_{};
    bool can_rotate_{};
    std::optional<double> height_{};
    friend std::expected<Footprint, GeometryError> make_footprint(const GeometryProfile&, const GeometryState&);
};

struct Projection {
    double minimum{};
    double maximum{};
};

class OccupiedArea {
public:
    [[nodiscard]] bool empty() const { return parts_.empty(); }
    [[nodiscard]] double additional_gap_m(const OccupiedArea& other, double minimum_m) const;
    [[nodiscard]] bool overlaps(const OccupiedArea& other, double minimum_gap_m = 0.) const;
    [[nodiscard]] bool touches(const Polygon& boundary) const;
    [[nodiscard]] Projection project(double axis_rad) const;
    [[nodiscard]] bool bounds_inside_square(Point center, double half_size_m) const;
    [[nodiscard]] OccupiedArea with_position_error(double radius_m) const &;
    [[nodiscard]] OccupiedArea with_position_error(double radius_m) &&;
    void append(OccupiedArea other);
    bool operator==(const OccupiedArea&) const = default;

    struct Part {
        Polygon polygon;
        Point center;
        double radius;
        double padding;
        bool operator==(const Part&) const = default;
    };
    [[nodiscard]] const std::vector<Part>& parts() const & { return parts_; }
    const std::vector<Part>& parts() const && = delete;

private:
    std::vector<Part> parts_;
    double clearance_{}; // Гарантированный зазор, уже включённый в каждую часть контура.
    friend std::expected<OccupiedArea, GeometryError> sweep(const Footprint&, Motion);
};

struct RouteGeometry {
    std::vector<OccupiedArea> edges; // В порядке исходных рёбер, включая манёвр входа.
    OccupiedArea at_goal;
    bool operator==(const RouteGeometry&) const = default;
};

[[nodiscard]] bool valid_profile(const GeometryProfile& profile);
[[nodiscard]] std::expected<Footprint, GeometryError> make_footprint(const GeometryProfile& profile,
                                                                    const GeometryState& state);
[[nodiscard]] std::expected<OccupiedArea, GeometryError> sweep(const Footprint& footprint, Motion motion);
[[nodiscard]] std::expected<OccupiedArea, GeometryError> occupy(const Footprint& footprint, Pose pose);

} // namespace traffic_planning_core
