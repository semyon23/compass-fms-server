#pragma once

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
