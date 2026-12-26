#pragma once

#include "traffic/FixedRouteGate.hpp"
#include "traffic/TrafficPassages.hpp"

namespace traffic {

// Оцениваем остановку только на уже подтверждённой границе base.
// Результат не даёт разрешения на движение и не снимает чужой резерв.
struct HorizonWait {
    const Graph& graph;
    const GrantWindow& window;
    const TrafficPassages& claims;
    std::span<const TrafficOccupant> fleet;
    std::span<const ProtectedRoute> held;
    const ProtectedRoute& here;

    enum class Result { Clear, Claim, Unconfirmed, LastApproach, NoExit };
    [[nodiscard]] static std::string_view reason(Result value);
    [[nodiscard]] std::string_view claimant() const;
    [[nodiscard]] Result check(const ProtectedRoute& path, const DetourObservation& motion,
                               const routing::Route& via, std::size_t exit_edges) const;
};

} // namespace traffic
