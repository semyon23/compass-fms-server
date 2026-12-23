#pragma once

#include "missions/ExtensionCommand.hpp"
#include "traffic/FixedRouteGate.hpp"

namespace traffic {

// Одинаковая геометрия для начального заказа и замены horizon.
fms::v1::RouteNode route_node(const Graph&, std::uint32_t index, bool goal);
fms::v1::RouteEdge route_edge(const GraphEdge&);

// Условия повторной проверки из расчёта очередности.
struct BaseLimits {
    GrantWindow::PassageEdges shared{};
    std::size_t before_conflict{};
    bool rolling_junction{};
    bool checked_exit_after_lookahead{};
    bool allow_shorter{};
    std::optional<std::uint32_t> approach_to;
};

// До резервирования меняем только это предложение. Маршрут содержит base.
// При объезде запрос дополнительно содержит весь новый horizon до цели.
struct BaseGrant {
    using Progress = fms::v1::MoveProgress;
    fms::dispatch::v1::ExtendMissionRequest request;
    ProtectedRoute route;
    std::optional<MergeGuard> merge_guard;

    static BaseGrant extend(const std::string& mission, std::size_t step, const Progress& previous,
                            ProtectedRoute route);
    static std::optional<BaseGrant> detour(const std::string& mission, std::size_t step,
        const Progress& previous, const Graph& graph, ProtectedRoute base,
        const routing::Route& path, std::size_t edges);

    // Обновляем обе границы сразу. Полный путь в replace_tail сохраняется.
    void limit(std::size_t nodes);
};

} // namespace traffic
