#pragma once

#include "missions/ExitConfirmation.hpp"
#include "missions/MissionRunner.hpp"
#include "missions/PassReservations.hpp"

// Читает действующие планы. Результат живёт до конца текущего прохода.
struct MissionRunner::PassageCheck {
    MissionRunner& runner;
    const traffic::TrafficSnapshot& snapshot;
    const traffic::PassReservations& reservations;
    std::span<const GrantCandidate> ordered;
    const OpposingRequests& opposing;
    const std::map<std::string, traffic::ExitConfirmation>& confirmations;
    std::int64_t now_ms;

    struct Members {
        const GrantCandidate* first;
        std::vector<const GrantCandidate*> waiting;
    };

    [[nodiscard]] std::optional<Members> validate(
        const GrantCandidate& owner, const traffic::GroupTurn& turn, const Graph& graph,
        const traffic::TrafficPassages& passages) const;

private:
    bool available(const Mission& job) const;
    bool valid_path(const GrantCandidate& entry, const traffic::ProtectedRoute& path,
                    const Graph& graph, const traffic::TrafficPassages& passages) const;
    bool same_group(const GrantCandidate& owner, const traffic::GroupTurn& turn,
                    const Members& members, const Graph& graph,
                    const traffic::TrafficPassages& passages) const;
};
