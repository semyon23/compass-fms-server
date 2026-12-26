#pragma once

#include "missions/GrantRoute.hpp"
#include "traffic/BaseBoundary.hpp"

// Рабочее окно одного кандидата. Все spans смотрят в wanted или allowed.detour.
// При замене пути обновляем оба spans до следующей проверки.
struct MissionRunner::GrantWindowCheck {
    using Routes = traffic::TurnRoutes;
    using Indices = std::span<const std::uint32_t>;

    explicit GrantWindowCheck(GrantRoute& route) : reviewed(route) {}
    GrantWindowCheck(const GrantWindowCheck&) = delete;
    GrantWindowCheck& operator=(const GrantWindowCheck&) = delete;

    GrantRoute& reviewed;
    GrantRequest& job = reviewed.job;
    TrafficRound& pass = job.pass;
    MissionRunner& runner = pass.runner;
    const std::optional<routing::Route>& detour = reviewed.allowed.detour;
    const Indices direct_nodes = Indices(job.wanted.nodes).subspan(job.old_size - 1);
    const Indices direct_edges = Indices(job.wanted.edges).subspan(job.old_size - 1);
    Indices next_nodes = reviewed.movement.replace_tail ? Indices(detour->nodes) : direct_nodes;
    Indices next_edges = reviewed.movement.replace_tail ? Indices(detour->edges) : direct_edges;
    const traffic::GrantWindow& window = job.timed->grant_window;
    const Indices issued = Indices(job.current.nodes).subspan(job.current.reached);

    bool ordinary_entry = false;
    std::optional<GroupPassage> group;
    bool group_exit = false;
    bool at_entry = false;
    std::size_t clear = 0;
    const GrantCandidate* distant_opponent = nullptr;
    const traffic::BoundaryTest opposing_edge = [this](auto i) { return opposite(i).shared; };
    const traffic::BoundaryTest can_stop = [this](auto i) { return stop_allowed(i); };

    std::size_t grant_edges = 0;
    traffic::GrantWindow::PassageEdges shared{};
    std::size_t before_conflict = 0;
    bool rolling_junction = false;
    std::optional<std::size_t> first_denied_stop;
    bool following_allowed = false;
    bool leader_renewal = false;
    bool common_approach = false;
    bool hold_branch = false;
    bool hold_for_review = false;
    std::optional<Routes::Exit> early;
    std::string_view approach_after;
    bool linked_approach = false;

    void run();

private:
    bool wait_for_pair();
    void choose_group_entry();
    traffic::BoundaryOrder order_limit(bool clears_future) const;
    OpposingLane opposite(std::size_t edge) const;
    const GrantCandidate* distant() const;
    bool parking(std::size_t i) const;
    bool stop_allowed(std::size_t i);
    traffic::BaseBoundary choose_boundary();
    void use_boundary(const traffic::BaseBoundary& boundary);
    void try_common_approach();
    void check_fork(const traffic::BaseBoundary&);
    bool wait_for_group();
    void record_group_wait(const traffic::GroupTurn& turn, bool following);
    bool try_joint_exit();
    bool admitted_exit(const routing::Route& path, std::size_t end) const;
    void find_early_exit();
    bool deferred();
    bool apply_order();
    void report_no_stop();
    bool defer_detour();
    bool check_renewal();
    bool limit_approach();
    bool crossing_clear(bool linked_direct);
    void submit(bool ready);
    void enqueue(bool ready, bool agreed, bool selected_exit);
    void keep_direct(bool ready, bool selected_exit);
};
