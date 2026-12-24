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
    std::function<void(const GrantCandidate&)> record;
    using Evaluate = std::function<bool(const traffic::RouteScene&)>;
    std::function<bool(const Graph&, const traffic::GrantWindow&, const std::string&, const Evaluate&)> with_scene;

    std::optional<traffic::MoveRevision> revision_of(const GrantCandidate&) const;
    bool follow_stop(const GrantCandidate&, const Graph&, std::uint32_t from,
                     std::uint32_t at, std::uint32_t to) const;
};
