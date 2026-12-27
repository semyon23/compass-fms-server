#pragma once

#include "missions/DecisionCapture.hpp"
#include "missions/PassageQueue.hpp"

// Данные живут ровно один синхронный проход. Снимок неизменен.
// Фактические выдачи меняют только рабочие резервы этого прохода.
struct MissionRunner::TrafficRound {
    using Routes = traffic::TurnRoutes;
    using Turn = traffic::GroupTurn;
    using Previous = std::map<std::string, traffic::JointApproach>;
    using Previews = std::vector<Routes::Preview>;

    MissionRunner& runner;
    const TrafficPass& prepared;
    std::span<Mission* const> active;
    std::int64_t now;
    traffic::PassHistory& history;
    Previous& previous;
    traffic::replay::DecisionCapture& capture;

    void resume();
    void restore_approaches();
    void index_candidates();
    bool full() const { return reservations.full(); }
    void link();
    void plan(std::size_t index);
    void rank();
    void resolve();

    const traffic::TrafficSnapshot& snapshot = prepared.snapshot;
    traffic::PassReservations reservations{snapshot};
    const std::vector<GrantCandidate>& ordered = prepared.ordered;
    const OpposingRequests& opposing = prepared.opposing;
    const traffic::GrantTime tick = prepared.tick;
    const traffic::BranchGuard branches = runner.passage_order_.view();
    std::optional<traffic::TrafficPassages> passages;
    std::map<std::string_view, Previews> previews;
    std::vector<PassageQueue::FollowingGrant> following;
    std::vector<PendingGrant> pending;
    std::vector<traffic::JunctionBid> bids;
    std::vector<BlockedGrant> blocked;
    std::map<std::string_view, const GrantCandidate*> candidates;
    const PassageCheck passage_check{runner, snapshot, reservations, ordered, opposing,
                                     history.confirmations, now, candidates};
    const traffic::TurnSearch search = start_search();
    std::size_t exit_budget = search.remaining();
    Routes::Entries entries;
    const TurnPass turn_pass{passage_check, search, entries, active, passages, history,
        previews, [this](const Graph& graph, const traffic::GrantWindow& window,
                         const std::string& robot, const TurnPass::Evaluate& evaluate) {
            return with_scene(graph, window, robot, evaluate);
        }};
    const traffic::PassageOrder::Review follow_turn = [this](const std::string& id, Turn& turn) {
        index_candidates();
        return runner.review_turn(turn_pass, id, turn);
    };

    std::map<std::string_view, const traffic::TrafficOccupant*> inventory;
    bool searched_transit_yield = false;
    traffic::LinkedTurns linked;
    std::size_t linked_at = 0;
    std::map<std::string, std::vector<traffic::ProtectedRoute>> earlier_by_map;

    const Previews& preview(const Graph&);
    bool with_scene(const Graph&, const traffic::GrantWindow&, const std::string&, const TurnPass::Evaluate&);
    std::optional<Turn> select_pair(const GrantCandidate&, const Graph&, const traffic::ProtectedRoute&,
                                    const traffic::GateResult&, const traffic::DetourTiming&);
private:
    traffic::TurnSearch start_search();
    void link_map(const std::string& map, const std::vector<traffic::LinkedReady>& ready);
};
