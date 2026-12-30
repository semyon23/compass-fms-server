#pragma once

#include <chrono>
#include <cstddef>

namespace mission_planning_core {

struct PlanningOptions {
    std::size_t protection_after_skips{2};
    std::chrono::milliseconds protection_after_wait{std::chrono::seconds{60}};
};

} // namespace mission_planning_core
