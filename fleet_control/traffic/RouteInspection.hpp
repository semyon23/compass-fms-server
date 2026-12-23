#pragma once

#include "traffic/RouteContinuation.hpp"
#include "traffic/RouteTail.hpp"

namespace traffic::inspection {

// Только на время расчёта. Все ветви читают одну и ту же выданную base.
struct Review {
    const RouteScene& scene;
    const ContinuationRequest& request;
    const ProtectedRoute& base;
    std::span<const ProtectedRoute> held;
};

struct Option {
    std::size_t clear{}; // Физически свободные рёбра после конца base.
    std::size_t stop{};  // Из них доступны до проверенной остановки.
    std::optional<std::size_t> following_from;
    std::optional<Time> release; // Прогноз в мс. Никогда не снимает резерв.
    std::string blocker;
};

bool valid_request(const Review&);
Option inspect(const Review&, const ProtectedRoute&);
std::size_t safe_prefix(const Review&, const ProtectedRoute&, std::size_t clear,
                        std::optional<std::size_t> following_from,
                        std::span<const ProtectedRoute> fixed = {});
std::optional<RouteScore> score(const Review&, const TailCost&, const Option&,
                                std::span<const std::uint32_t> edges, std::size_t approach);
bool return_pays_off(const Review&, const routing::Route&, const RouteScore& old,
                     const RouteScore& next);

} // namespace traffic::inspection
