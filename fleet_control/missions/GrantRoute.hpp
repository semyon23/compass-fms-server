#pragma once

#include "missions/GrantRequest.hpp"
#include "missions/FirstGrant.hpp"
#include "traffic/TrafficDecision.hpp"
#include "traffic/QueueRoute.hpp"
#include <memory>

namespace traffic { enum class ExitStatus; }

// Преобразует данные заявки для ContinuationPlanner.
// Здесь нет отправки команды. Решение проходит проверку границы и очереди.
struct MissionRunner::GrantRoute {
    using Planner = traffic::ContinuationPlanner;
    using Action = traffic::TrafficDecision::Action;
    using Tail = Planner::Tail;

    explicit GrantRoute(GrantRequest& request) : job(request) {}
    GrantRoute(const GrantRoute&) = delete;
    GrantRoute& operator=(const GrantRoute&) = delete;

    GrantRequest& job;
    TrafficRound& pass = job.pass;
    MissionRunner& runner = pass.runner;
    routing::Router* detour_router = job.at_boundary ? runner.maps_.router(job.mission->map_id) : nullptr;
    bool recheck_clear_tail = job.recheck_departure ||
        (job.at_boundary && (!job.stage_first_base || job.step == 0) && job.plan.traffic_detours[job.step]);
    bool recheck_cyclic_approach = recheck_clear_tail && job.local_departure;
    traffic::DetourTiming timing = job.forecast();
    std::optional<traffic::MoveRevision> checked;
    const bool independent = job.candidate.step_attempt == 1 && !job.stage_first_base && !job.turn && !job.plan.detour_review &&
        !timing.transit_clearance && !timing.waiting && !runner.passage_order_.held(job.mission->id) &&
        pass.branches.allows(*job.mission, job.step, job.wanted, job.plan.service_turn);
    Planner continuation{Planner::Input{job.current, job.wanted, runner.traffic_routes_, timing, independent, job.at_boundary,
                          job.plan.traffic_detours[job.step], job.local_departure}};
    std::size_t grants_when_checked = 0;
    const FirstGrant first_grant{pass.turn_pass, *job.graph, *job.timed, job.candidate, job.current,
        {pass.branches.orders, runner.traffic_routes_, runner.mission_stream_epoch_}, job.planning_started};
    traffic::GateResult allowed{};
    std::size_t following_edges{}; // Проверенный участок за лидером в этом проходе.
    std::unique_ptr<traffic::QueueArrival> queue_arrival;
    std::optional<GroupPassage> detour_group;
    std::optional<GroupPassage> entry_group;
    traffic::TrafficDecision movement{};
    const traffic::JointBoundary here{job.current.key, job.current.version, job.progress.revision()};

    void run();
    bool hold_queue(std::size_t exit_edges);
    bool wait_for_yield();
    // До расчёта границы возможен только подъезд. После расчёта — только ожидание.
    bool review_following(std::size_t detour_edges, const std::optional<GroupPassage>& group);
    std::optional<traffic::GrantTime> following_group(const traffic::ProtectedRoute& leader) const;
    bool wait_in_order(const traffic::DepartureOrder& order, const traffic::ProtectedRoute& leader,
                       std::span<const traffic::ReadyPassage> opposing, std::size_t grant);

private:
    traffic::RouteContinuation evaluate(Tail mode, const routing::Route* detour);
    bool choose_route();
    void configure_branches();
    traffic::GateResult check_route() const;
    void check_with_history();
    void validate_shorter_tail();
    void check_entry();
    bool stop_for_review();
    void check_previous_approach();
    traffic::ExitStatus read_exit(const traffic::ProtectedRoute& exit) const;
    bool recheck_exit_approach();
    void propose_approach(routing::Approach approach);
    void check_service_turn();
    // Предложение действует только до проверки окна объезда в этом проходе.
    struct QueueOffer {
        traffic::GrantTime until;
        std::vector<std::string> bypasses;
    };
    std::optional<QueueOffer> queue_offer;
    bool check_horizon = false; // Только до проверки фактической границы объезда.
    void review_queue();
    struct QueueDecision;
    std::optional<traffic::DepartureOrder> prediction; // Только для сравнения в этом проходе.
    std::optional<traffic::DepartureOrder> arrival_queue(const traffic::FollowingQueue::Link& head);
    std::optional<traffic::DepartureOrder> predict_queue(const traffic::FollowingQueue::Link& head) const;
    std::optional<traffic::QueueWait::Request> queue_request();
    std::optional<traffic::ReadyPassage> waiting_member(const traffic::DepartureOrder& order,
        const traffic::DepartureOrder::Entry& entry) const;
    std::optional<traffic::ReadyPassage> stopped_member(const traffic::DepartureOrder& order,
        const traffic::DepartureOrder::Entry& entry) const;
    bool can_review_following(const traffic::DepartureOrder* reviewing = nullptr,
        traffic::BranchGuard::Review mode = traffic::BranchGuard::Review::Choice) const;
    std::optional<traffic::GrantTime> following_deadline(
        const traffic::QueueWait::Review& queue = {}) const;
    bool following_stop(std::size_t offset) const;
    bool apply_following(const traffic::FollowingReview::Choice& choice, traffic::GateResult&& prefix);
    traffic::RouteRequest::Check before_turn(const traffic::FollowingQueue::Link& link, bool contested) const;
    traffic::GateResult following_prefix(const traffic::FollowingQueue::Link& leader);
    bool request_yield();
    bool try_side_exit();
    bool try_junction();
    void record_reason();
    std::size_t following_on_wait();
    void enqueue_follower();
    void record_wait();
};
