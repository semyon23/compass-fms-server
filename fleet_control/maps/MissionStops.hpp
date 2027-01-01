#pragma once

#include <cstddef>
#include <expected>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace traffic_planning_core { struct TransportNetwork; }

struct StopIssue {
    enum class Reason { Unavailable, UnknownMap, UnknownNode, InvalidStop, Disconnected };
    Reason reason;
    std::size_t step{};
};

using StopArrivals = std::vector<std::vector<std::string>>;

// Оставляет подъезды, через которые можно пройти всю последовательность остановок.
[[nodiscard]] std::expected<StopArrivals, StopIssue>
mission_arrivals(const traffic_planning_core::TransportNetwork& network, std::span<const std::string> stops);

// Только статическая связность. Здесь нет выбора пути, робота, времени или резерва.
[[nodiscard]] std::optional<StopIssue> check_stops(const traffic_planning_core::TransportNetwork& network,
                                                   std::span<const std::string> stops);
