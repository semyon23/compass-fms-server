#pragma once

#include "fms_types.pb.h"
#include "planning/movement/Status.hpp"

using RoutePart = fleet_control::planning::movement::Part;
using RouteParts = fleet_control::planning::movement::Parts;

[[nodiscard]] std::optional<RouteParts> split_route(std::span<const std::string> nodes,
                                                    std::span<const std::string> edges,
                                                    const fms::v1::MoveProgress& progress);
