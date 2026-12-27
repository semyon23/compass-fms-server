#pragma once

#include "traffic/FixedRouteGate.hpp"
#include "traffic/TrafficPassages.hpp"

namespace traffic {

// Проверяем именно выданный выезд. Старая подсказка о порядке не нужна.
enum class ExitStatus { Unknown, AwaitingState, Confirmed };

struct ExitApproach {
    routing::Approach approach;
    std::string peer;
    ExitStatus status;

    using ReadExit = std::function<ExitStatus(const ProtectedRoute&)>;
    static std::optional<ExitApproach> find(
        const Graph&, routing::Router&, const GrantWindow&, const TrafficPassages&,
        std::span<const TrafficOccupant>, std::span<const ProtectedRoute>,
        const ProtectedRoute& base, const ProtectedRoute& wanted,
        std::string_view blocker, const ReadExit&);
};

} // namespace traffic
