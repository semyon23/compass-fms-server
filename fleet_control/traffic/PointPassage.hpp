#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string_view>

struct Graph;

namespace traffic {
struct TrafficOccupant;
struct ProtectedRoute;

struct ProjectedStop {
    std::string_view robot;
    std::uint32_t node;
};

// Прогноз для очереди. Нулевой индекс означает независимые пути.
// Нет индекса, если корпус на конечной точке всё ещё мешает проезду.
struct DepartureGeometry {
    const Graph& graph;
    std::span<const TrafficOccupant> fleet;

    std::optional<std::size_t> clear_after(
        std::string_view leader, std::span<const std::uint32_t> first,
        std::string_view follower, std::span<const std::uint32_t> second) const;

    // Проверяем корпус и весь оставшийся резерв, даже до первого State об отъезде.
    bool independent(const ProtectedRoute& base, std::string_view other,
                     std::span<const std::uint32_t> path) const;
};

// Геометрия уже занятых точек и выданных проездов одной версии карты.
// В снимке только подтверждённые положения и жёсткие резервы.
class PointPassage {
public:
    PointPassage(const Graph& graph, std::span<const TrafficOccupant> occupants,
                 std::span<const ProtectedRoute* const> routes, std::optional<ProjectedStop> stop = {});
    ~PointPassage();
    PointPassage(PointPassage&&) noexcept;
    PointPassage& operator=(PointPassage&&) noexcept;

    std::optional<std::string_view> unknown_geometry() const;
    std::optional<std::string_view> edge_blocker(std::string_view robot, std::uint32_t edge) const;
    std::optional<std::string_view> node_blocker(std::string_view robot, std::uint32_t node) const;
    bool clear(std::string_view robot, std::uint32_t edge, std::uint32_t to) const;

    // Только для сравнения маршрутов. Оба ребра по-прежнему заняты.
    bool only_body_at_join(std::string_view robot, std::string_view peer,
                           std::uint32_t incoming, std::uint32_t outgoing) const;

private:
    struct Snapshot;
    std::unique_ptr<Snapshot> snapshot_;
};

} // namespace traffic
