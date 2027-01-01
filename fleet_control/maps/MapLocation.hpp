#pragma once

#include <expected>
#include <optional>

struct MapPosition {
    double x{};
    double y{};
    std::optional<double> theta;
};

enum class LocationIssue { Loading, Reconciling, UnknownMap, UnknownNode };
using MapLocation = std::expected<MapPosition, LocationIssue>;
