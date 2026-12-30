#pragma once

#include <chrono>
#include <cstddef>
#include <functional>

namespace mission_planning_core {

struct PlanningOptions {
    std::size_t protection_after_skips{2};
    std::chrono::milliseconds protection_after_wait{std::chrono::seconds{60}};
    // Control сверяет один срок для всего цикла на карте. Пустая функция снимает ограничение.
    std::function<bool()> time_limit_reached{};
};

} // namespace mission_planning_core
