#pragma once

#include <cstddef>
#include <optional>
#include <span>
#include <string>

namespace traffic_planning_core { struct TransportNetwork; }

struct StopIssue {
    enum class Reason { Unavailable, UnknownMap, UnknownNode, InvalidStop, Disconnected };
    Reason reason;
    std::size_t step{};
};

// Только статическая связность. Здесь нет выбора пути, робота, времени или резерва.
[[nodiscard]] std::optional<StopIssue> check_stops(const traffic_planning_core::TransportNetwork& network,
                                                   std::span<const std::string> stops);
