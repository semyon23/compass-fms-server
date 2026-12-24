#pragma once

#include "traffic/GroupPassage.hpp"

namespace traffic {

// Индексы совпадают с участниками исходного снимка. Ноль означает ожидание.
// Время указано в миллисекундах от снимка до проверенных выездов.
struct DepartureEstimate {
    std::vector<std::size_t> order;
    std::vector<std::size_t> initial_edges;
    DepartureSchedule::Times wait{};
    Time last_exit{};
    Time total_wait{};
};

struct DepartureComparison {
    DepartureEstimate current;
    std::optional<DepartureEstimate> shorter;
    std::vector<DepartureEstimate> other_first;
    // Ноль отличает отсутствие остановки от отказа в совместном подъезде.
    std::size_t usable_stops{};
    std::size_t joint_refusals{};
};

// Проверка новой остановки и совместная проверка всех предложенных base.
// Обе функции работают с одним снимком и не устанавливают резерв.
struct DepartureChecks {
    std::function<bool(std::size_t member, std::size_t edges)> can_hold;
    std::function<bool(std::span<const std::size_t> lengths)> together;
};

// Только для журнала. Неполную очередь или выезд без подтверждения не оцениваем.
[[nodiscard]] std::optional<DepartureComparison> compare_departures(
    const GrantWindow& window, const DepartureGeometry& scene,
    std::span<const PassageTiming> bids, std::span<const StoppedPassage> stopped,
    const PassageExit& first, std::span<const std::size_t> order, const DepartureChecks& checks);

} // namespace traffic
