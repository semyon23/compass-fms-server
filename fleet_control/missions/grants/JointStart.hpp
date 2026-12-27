#pragma once

#include "maps/Graph.hpp"
#include "fms_types.pb.h"

#include <cstddef>
#include <string>

namespace traffic {

// Это основание дождаться State, но не разрешение на смену маршрута.
[[nodiscard]] bool awaiting_joint_start(const Graph& graph, const std::string& mission, std::size_t step,
                                        const fms::v1::MoveProgress& progress,
                                        const fms::v1::RobotStatus& state);

} // namespace traffic
