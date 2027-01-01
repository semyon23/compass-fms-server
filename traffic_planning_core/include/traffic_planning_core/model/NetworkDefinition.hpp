#pragma once

#include "traffic_planning_core/model/Point.hpp"

#include <optional>
#include <string>
#include <vector>

namespace traffic_planning_core {

// Единицы входной модели — метры, радианы, секунды и м/с.
struct PositionTolerance {
    double a{};
    double b{};
    double angle{};
    [[nodiscard]] bool contains(Point center, Point position) const;
    bool operator==(const PositionTolerance&) const = default;
};

enum class NodeUsage { Automatic, Transit, Waypoint };
enum class Permission { Automatic, Allowed, Forbidden };

struct NodeRules {
    NodeUsage usage{NodeUsage::Automatic};
    Permission stop{Permission::Automatic};
    Permission destination{Permission::Automatic};
    Permission rotation{Permission::Automatic};
    bool through{true};
    Permission u_turn{Permission::Automatic}; // Возврат по тому же проезду. По умолчанию только в тупике.
    bool operator==(const NodeRules&) const = default;
};

struct Node {
    std::string id;
    Point position;
    NodeRules rules{};
    std::optional<double> heading{};
    std::optional<PositionTolerance> position_tolerance{};
    std::optional<double> heading_tolerance{};
    std::vector<std::string> actions{};
    [[nodiscard]] PositionTolerance start_tolerance(double radius_m) const;
    bool operator==(const Node&) const = default;
};

enum class HeadingReference { Global, Tangential };
enum class CorridorReference { Center, Contour };

struct EdgeCorridor {
    double left{};
    double right{};
    CorridorReference reference{CorridorReference::Center};
    bool operator==(const EdgeCorridor&) const = default;
};

struct Edge {
    std::string id;
    std::string from;
    std::string to;
    // Внутренние точки ломаной по ходу движения, без концов ребра.
    std::vector<Point> shape{};
    std::optional<double> max_speed{};  // 0 закрывает направление.
    double cost{};  // Штраф маршрутизации в секундах, без изменения времени движения.
    std::optional<std::string> passage_id{};
    std::optional<double> heading{};
    HeadingReference heading_reference{HeadingReference::Global};
    bool align_before_entry{};
    std::optional<double> max_rotation_speed{};
    std::optional<double> max_height{};
    std::optional<double> min_device_height{};
    std::optional<EdgeCorridor> corridor{};
    std::vector<std::string> actions{};
    bool operator==(const Edge&) const = default;
};

enum class StationKind { Parking, Waiting, Charging, Loading, Unloading, Custom };

struct Station {
    std::string id;
    StationKind kind{StationKind::Custom};
    Point position;
    std::vector<std::string> approaches{};
    bool operator==(const Station&) const = default;
};

enum class ZoneKind { Blocked, SpeedLimit };

struct Zone {
    std::string id;
    ZoneKind kind{ZoneKind::Blocked};
    std::vector<Point> vertices;
    std::optional<double> max_speed{};
};

enum class TrafficMode { Automatic, Exclusive, SameDirection };

struct SectionDefinition {
    std::string id;
    std::vector<std::string> edges;  // В порядке прохода по участку.
    TrafficMode mode{TrafficMode::Automatic};
    double minimum_gap_m{};
    std::optional<std::size_t> max_robots{};
};

struct NetworkDefinition {
    std::vector<Node> nodes{};
    std::vector<Edge> edges{};
    std::vector<Station> stations{};
    std::vector<Zone> zones{};
    std::vector<SectionDefinition> sections{};
};

} // namespace traffic_planning_core
