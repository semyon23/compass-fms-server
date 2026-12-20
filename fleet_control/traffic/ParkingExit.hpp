#pragma once

#include "routing/Router.hpp"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <string_view>

namespace traffic {

struct ProtectedRoute;
struct TrafficOccupant;
class GrantWindow;

struct ParkingContinuation {
    std::uint32_t from;  // Узел, откуда робот продолжит текущую миссию.
    std::uint32_t goal;  // Физическая цель следующего движения в текущем плане.
    bool waits_for_goal = false;  // Робот уже стоит в очереди на эту конечную точку.
    std::string_view robot{}; // Габариты владельца при проверке соседнего проезда.
};

bool parking_exit_available(routing::Router& router, const ParkingContinuation& step,
                            std::span<const std::uint32_t> parked);

// departure — следующий уже построенный маршрут на этой версии карты.
// После действия этот маршрут должен освободить точку и её единственный подъезд.
bool service_departure_clear(const Graph& graph, std::uint32_t stop, std::uint32_t access,
                             std::span<const std::string> departure, std::span<const std::uint32_t> occupied);

struct ServiceDepartureLimits {
    const GrantWindow& window;
    std::span<const std::uint32_t> parked;
    std::span<const ParkingContinuation> continuations;
    std::function<bool(std::uint32_t)> can_wait;
};

// Прогноз первой выдачи. Не меняет резервы и не выбирает другую ветку.
std::optional<routing::Route> preview_departure(
    const Graph& graph, routing::Router& router, const ProtectedRoute& path,
    std::span<const TrafficOccupant> fleet, std::span<const ProtectedRoute> bases,
    const ServiceDepartureLimits& limits, std::size_t clear_nodes);

// Направление следующего шага. Привязка к заказу не даёт разрешения ехать.
struct ServiceTurn {
    std::string key;
    std::uint32_t edge;
};

// До въезда используем снимок после прибытия. При выезде — текущие base.
// В обоих случаях остальная часть пути остаётся в horizon.
std::optional<routing::Approach> service_turn(
    const Graph& graph, routing::Router& router, const ProtectedRoute& path,
    std::span<const TrafficOccupant> fleet, std::span<const ProtectedRoute> bases,
    const ServiceDepartureLimits& limits, const ServiceTurn* saved = nullptr);

// Проверка выезда на снимке, где сам робот уже прибыл в общую точку.
// При заданных limits результатом может быть префикс до безопасной остановки.
std::optional<routing::Route> service_departure_route(
    const Graph& graph, routing::Router& router, const ProtectedRoute& planned,
    std::optional<std::uint32_t> access, std::span<const TrafficOccupant> occupants,
    const std::map<std::string, ProtectedRoute>& held, bool allow_detour,
    const ServiceDepartureLimits* limits = nullptr);

// Возвращает индекс первой миссии, которой предполагаемая стоянка закрывает
// последний путь. Сравниваем два снимка: текущие стоянки и те же стоянки + parking.
// Номера узлов принадлежат графу router. parked содержит подтверждённые или
// уже разрешённые конечные стоянки других роботов. continuations — движения
// других роботов; из обоих списков вызывающий исключает самого кандидата.
// Временную занятость движения и жёсткие разрешения проверяет допуск выдачи.
std::optional<std::size_t> parking_blocks_exit(
    routing::Router& router, std::uint32_t parking,
    std::span<const std::uint32_t> parked,
    std::span<const ParkingContinuation> continuations);

} // namespace traffic
