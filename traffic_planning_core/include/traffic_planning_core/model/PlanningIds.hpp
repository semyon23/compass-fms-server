#pragma once

#include <cstdint>
#include <string>

namespace traffic_planning_core {

struct EnvironmentId {
    std::string map_id;
    std::uint64_t map_version{};
    std::uint64_t revision{};  // Меняется также при замене профилей и ограничений.

    bool operator==(const EnvironmentId&) const = default;
};

struct SnapshotId {
    EnvironmentId environment;
    std::uint64_t sequence{};  // Control нумерует снимки в пределах одной среды.

    bool operator==(const SnapshotId&) const = default;
};

} // namespace traffic_planning_core
