#pragma once

#include "missions/Mission.hpp"

namespace yielding {

// Предложение ещё не имеет id. Оно не занимает робота и не резервирует путь.
struct Request {
    std::string map;
    std::uint32_t priority;
    std::string robot;
    std::string from;
    std::string to;
    std::optional<TransitYieldContext> transit;
};

[[nodiscard]] Mission make_mission(Request request, std::int64_t now_ms);

} // namespace yielding
