#pragma once

#include "missions/TrafficRound.hpp"
#include "missions/following/FollowingQueue.hpp"

// Входные данные одного робота. current остаётся прежней до выдачи.
// wanted можно менять только после последнего разрешённого узла.
struct MissionRunner::GrantRequest {
    GrantRequest(TrafficRound& round, std::size_t index, const Graph& map,
                 const traffic::TimedDetourPlanner& planner, traffic::GrantTime started,
                 const traffic::ProtectedRoute& base, traffic::Time left, bool uncontested)
        : pass(round), candidate(round.ordered[index]), candidate_index(index), graph(&map),
          timed(&planner), planning_started(started), current(base), remaining(left),
          needs_uncontested_path(uncontested) {}

    // Обработчики в прогнозе ссылаются на эту заявку.
    GrantRequest(const GrantRequest&) = delete;
    GrantRequest& operator=(const GrantRequest&) = delete;

    TrafficRound& pass;
    const GrantCandidate& candidate;
    std::size_t candidate_index;
    const Graph* graph;
    const traffic::TimedDetourPlanner* timed;
    traffic::GrantTime planning_started;
    const traffic::ProtectedRoute& current;
    traffic::Time remaining;
    bool needs_uncontested_path;

    MissionRunner& runner = pass.runner;
    Mission* mission = candidate.mission;
    Plan& plan = *candidate.plan;
    const std::size_t step = candidate.step;
    const fms::v1::MoveProgress& progress = plan.progress[step];
    const std::size_t old_size = current.nodes.size();
    traffic::ProtectedRoute wanted = requested_path(*graph, candidate, current);
    const traffic::LinkedTurn* turn = linked_turn();
    const bool at_boundary = runner.at_tail_boundary(*mission, plan, step, *graph);
    const nlohmann::json& actions = mission->steps.at(step).actions;
    const bool stage_first_base = current.edges.empty();
    bool allow_following_approach = false;
    bool recheck_departure = false;
    bool local_departure = false;
    bool wait_for_step_confirmation = false;
    traffic::GrantTime decision_tick{};
    const std::function<bool(std::uint32_t)> can_wait = [this](std::uint32_t node) {
        return stop_available(node);
    };

    void run();
    bool same_direction(std::span<const std::uint32_t> path, std::size_t index) const;
    traffic::DetourTiming forecast() const;
    const std::vector<traffic::FollowingQueue::Link>& following() const;

private:
    const traffic::LinkedTurn* linked_turn() const;
    void submit_transit();
    void begin_capture() const;
    // Один снимок на расчёт заявки. Журнал и выбор пути видят одну очередь.
    mutable std::optional<std::vector<traffic::FollowingQueue::Link>> following_;
    bool stop_available(std::uint32_t node) const;
    bool waiting_for_exit();
    std::optional<traffic::OpposingQueue> opposing_queue() const;
};
