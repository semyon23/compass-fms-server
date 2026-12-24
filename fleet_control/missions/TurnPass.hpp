#pragma once

#include "missions/PassageCheck.hpp"
#include "missions/PassHistory.hpp"

// Кандидат и его первый блокирующий робот живут до конца одного прохода.
struct MissionRunner::BlockedGrant {
    const GrantCandidate& candidate;
    const traffic::TrafficOccupant& owner;
    std::uint32_t goal;
    std::string reason;
    bool can_replace_tail;
    bool opposing_stop = false;
};

// Данные для исполнения очереди. Ничего из прохода не сохраняем между State.
struct MissionRunner::TurnPass {
    const PassageCheck& check;
    const traffic::TurnSearch& search;
    const traffic::TurnRoutes::Entries& entries;
    std::span<Mission* const> active;
    std::optional<traffic::TrafficPassages>& passages;
    traffic::PassHistory& history;
    std::map<std::string_view, std::vector<traffic::TurnRoutes::Preview>>& previews;
    using Evaluate = std::function<bool(const traffic::RouteScene&)>;
    std::function<bool(const Graph&, const traffic::GrantWindow&, const std::string&, const Evaluate&)> with_scene;

    [[nodiscard]] traffic::BaseResult extend(const GrantCandidate&, traffic::ProtectedRoute,
        traffic::GrantDecision, const traffic::BaseLimits& = {}) const;
    [[nodiscard]] traffic::BaseResult detour(const GrantCandidate&, const Graph&, const traffic::ProtectedRoute&,
        const routing::Route&, std::size_t edges, traffic::GrantDecision,
        const traffic::GrantWindow::PassageEdges& = {}, std::optional<traffic::MergeGuard> guard = {}) const;

    std::optional<traffic::MoveRevision> revision_of(const GrantCandidate&) const;
    bool follow_stop(const GrantCandidate&, const Graph&, std::uint32_t from,
                     std::uint32_t at, std::uint32_t to) const;

private:
    traffic::BaseResult apply(const GrantCandidate&, traffic::BaseGrant,
                              traffic::GrantDecision, const traffic::BaseLimits&) const;
};
