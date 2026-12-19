#pragma once

#include "traffic/JointBase.hpp"
#include "traffic/RouteAlternatives.hpp"

namespace traffic {

// Порядок задаёт очередь 7в. Сменить путь может только один участник.
struct RouteMember {
    const ProtectedRoute& plan;
    std::optional<Time> to_boundary; // До конца выданной base. Нет прогноза — сохраняем план.
};

struct RouteScene {
    const Graph& graph;
    routing::Router& router;
    const GrantWindow& window;
    std::span<const TrafficOccupant> fleet;
    const std::map<std::string, ProtectedRoute>& held;
    std::span<const RequiredDeparture> exits;
    // Полный вариант до цели и абсолютный индекс предлагаемой остановки.
    // Для соседей заменяем только старый невыданный хвост этого робота.
    std::function<bool(const ProtectedRoute&, std::size_t, std::string_view)> can_stop;
};

struct RouteScore {
    Time finish{}, wait{}, penalty{}; // мс. Штраф карты не влияет на время освобождения.
    Time drive{}; // Оставшийся путь участника, для которого ищем объезд.
    std::vector<Time> waits;
    std::vector<ProtectedRoute> preview; // Проверка совместимости, без выдачи команд.
    bool usable = false;
    bool pays_off(const RouteScore& direct) const;
};

struct RouteChoice {
    std::size_t selected = 0; // 0 — прежний путь, 1 и 2 — варианты из 8а.
    std::vector<std::optional<RouteScore>> scores;
};

RouteChoice compare_routes(const RouteScene&, std::span<const RouteMember> order,
                           std::size_t subject, const AlternativeBatch::Result& alternatives);

} // namespace traffic
