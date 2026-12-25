#pragma once

#include "routing/Router.hpp"

#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace traffic {
class GrantWindow;
struct TransitSnapshot;
struct TrafficOccupant;

// Подъезд начинается на границе уже выданной base. После точки учитываем
// только следующую известную цель этого же робота.
struct ServiceVisit {
    std::string_view robot;
    std::uint32_t approach;
    std::optional<std::uint32_t> next;
};

struct ParkingCost {
    enum class Action { Clear, Detour, MoveAgain, NoExit };
    Action action = Action::Clear;
    double service_seconds = 0;
    double extra_seconds = 0;
    double total_seconds() const { return service_seconds + extra_seconds; }
};

// В оценке будущего пути остаются стоянки и конечные резервы.
// Реальный выезд всегда проверяется по полному снимку.
std::vector<TrafficOccupant> parking_fleet(const Graph& graph, const TransitSnapshot& snapshot,
                                           std::span<const TrafficOccupant> fleet);
bool preserves_passages_at_stop(const Graph& graph, const TransitSnapshot& snapshot,
                                const std::string& robot, std::uint32_t stop);

// Сравнение на копии. Возвращаем только первый переезд.
// Повторный отвод не выдаём и не бронируем по этому прогнозу.
struct ServiceParkingChoice {
    routing::Route route;
    ParkingCost nearest;
    ParkingCost selected;
};

ServiceParkingChoice choose_service_parking(const Graph& graph, routing::Router& router, const GrantWindow& window,
    const TransitSnapshot& snapshot, const std::string& robot, const ServiceVisit& visit, routing::Route nearest);

} // namespace traffic
