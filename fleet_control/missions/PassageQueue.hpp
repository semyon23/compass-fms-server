#pragma once

#include "missions/PassageRanking.hpp"
#include "missions/TurnPass.hpp"
#include "traffic/GrantQueue.hpp"

// Обрабатывает предложения одного прохода. Все проверки читают рабочие резервы.
struct MissionRunner::PassageQueue {
    struct FollowingGrant {
        const GrantCandidate* candidate;
        traffic::ProtectedRoute route;
        std::size_t anchor;
        std::uint32_t after_stop;
        traffic::GrantDecision decision;
        std::optional<traffic::MoveRevision> review;
        std::size_t grants_when_checked;

        traffic::grant_queue::Follower bid() const;
    };

    PassageQueue(const TurnPass& pass, const PassageRanking& ranking, traffic::GrantTime tick)
        : pass(pass), ranking(ranking), tick(tick), runner(ranking.runner) {}

    void run(std::span<FollowingGrant> following);

private:
    const TurnPass& pass;
    const PassageRanking& ranking;
    traffic::GrantTime tick;
    MissionRunner& runner;

    struct Intent {
        std::size_t bids = 0;
        Mission* owner = nullptr;
        std::size_t step = 0;
        traffic::Time eta = 0;
    };
    using Origin = std::pair<std::string_view, std::uint32_t>;
    std::map<Origin, Intent> intents;

    void index_intents();
    void add_intent(Mission& mission);
    std::optional<traffic::Time> arrival(const Mission&, const Plan&, std::size_t next,
                                         const Graph&, const traffic::TimedDetourPlanner&) const;
    bool wait_for_step(std::size_t i, const Graph& graph) const;
    bool wait_at_fork(const PendingGrant&, const Graph&) const;

    bool can_wait(const Mission&, const Graph&, std::uint32_t node) const;
    bool current(const PendingGrant&, const Graph&, bool changed) const;
    bool clear(std::size_t i, const Graph&, traffic::grant_queue::Check) const;
    traffic::BaseResult submit(std::size_t i, const Graph&) const;
    void remember(PendingGrant&, const Graph&, const traffic::AppliedBase&) const;
    void report(std::size_t i, const Graph&, const traffic::ProtectedRoute&, std::size_t proposed) const;

    void try_ranked(std::size_t i) const;
    void try_following(std::span<FollowingGrant> remaining) const;
};
