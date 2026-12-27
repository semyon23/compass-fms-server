#include "missions/GrantRoute.hpp"
#include "missions/following/FollowingOrder.hpp"
#include "missions/following/FollowingRelease.hpp"

namespace {
using Review = traffic::FollowingReview;
using Action = Review::Action;

std::string_view decision_name(Action action) {
    switch (action) {
        case Action::NotApplicable: return "not_applicable";
        case Action::OutOfSync:     return "out_of_sync";
        case Action::Unconfirmed:   return "unconfirmed";
        case Action::Expired:       return "expired";
        case Action::Detour:        return "detour";
        case Action::Wait:          return "wait";
        case Action::Sync:          return "sync";
        case Action::Approach:      return "approach";
    }
    return "unknown";
}

std::string_view request_name(traffic::RouteRequest::Reason reason) {
    using enum traffic::RouteRequest::Reason;
    switch (reason) {
        case BoundarySync: return "boundary_sync";
        case Release:      return "release";
        case CrossingSync: return "crossing_sync";
        case Crossing:     return "crossing";
        case None:         return "none";
    }
    return "unknown";
}

void record_order(nlohmann::json& row, const traffic::DepartureOrder& order,
                  const traffic::FollowingOrder::Decision& result, Review::Tick now) {
    using Best = traffic::FollowingOrder::Decision::Best;
    const auto cost = [](const traffic::GroupTurn::Cost& value) {
        if (value.finish == traffic::kForever) return nlohmann::json(nullptr);
        return nlohmann::json{{"finish_ms", value.finish}, {"wait_ms", value.wait}};
    };
    for (const auto& e : order.sequence) row["sequence"].push_back(e.key);
    row["queue"] = cost(result.queued);
    row["follow"] = cost(result.following);
    row["detour"] = cost(result.detour);
    row["best"] = result.best == Best::Queued ? "queue" : result.best == Best::Following ? "follow" : "detour";
    row["action"] = decision_name(result.choice.action);
    if (result.choice.action == Action::Wait)
        row["left_ms"] = std::chrono::ceil<std::chrono::milliseconds>(result.choice.until - now).count();
}
} // namespace

bool MissionRunner::GrantRoute::can_review_following(const traffic::DepartureOrder* reviewing,
                                                       traffic::BranchGuard::Review mode) const {
    // На первом узле тоже нужен подтверждённый State с границей текущего заказа.
    if (!job.at_boundary || job.candidate.step_attempt != 1 ||
        !job.progress.waiting_for_release() || job.current.reached + 1 != job.old_size ||
        !allowed.granted || !allowed.detour || allowed.shorter_tail || allowed.first_approach ||
        allowed.review_at_fork || allowed.wait || job.turn ||
        timing.transit_clearance || pass.previous.contains(job.mission->id)) return false;

    if (timing.waiting && (timing.waiting->parallel_exit || timing.waiting->queue)) return false;
    return !runner.passage_order_.held(job.mission->id) &&
        pass.branches.allows(*job.mission, job.step, job.wanted, job.plan.service_turn, reviewing, mode);
}

bool MissionRunner::GrantRoute::following_stop(std::size_t offset) const {
    const auto at = job.current.reached;
    const auto node = job.wanted.nodes[at + offset];
    if (job.timed->grant_window.is_junction(node)) return false;
    for (std::size_t i = at; i < at + offset; ++i) {
        if (runner.opposing_lane(pass.opposing, job.graph->map_id,
            job.graph->nodes[job.wanted.nodes[i]].id, job.graph->nodes[job.wanted.nodes[i + 1]].id,
            job.mission->robot_id).shared) return false;
    }
    return job.can_wait(node) && runner.stop_admitted(*job.mission, job.plan, job.step, node, false, false);
}

std::optional<traffic::GrantTime> MissionRunner::GrantRoute::following_deadline(
    const traffic::QueueWait::Review& queue) const {
    auto until = job.plan.route_review.deadline_for(job.current);
    const auto cap = [&](traffic::GrantTime end) {
        if (!until || end < *until) until = end;
    };
    if (const auto end = job.plan.following_review.deadline(job.current)) cap(*end);
    if (const auto it = pass.branches.turns.find(job.mission->id); it != pass.branches.turns.end() &&
        it->second.route.key == job.current.key && it->second.route.reached == job.current.reached)
        cap(it->second.until);
    if (const auto* wait = timing.waiting; wait && wait->route_key == job.current.key) {
        if (!queue.supersedes(*wait)) cap(wait->until);
        if (wait->continuation_deadline) cap(*wait->continuation_deadline);
        if (wait->review) cap(wait->review->until);
    }
    if (const auto& r = job.plan.detour_review; r && r->route == job.current.key &&
        r->reached == job.current.reached) cap(r->until);
    return until;
}

std::optional<traffic::GrantTime> MissionRunner::GrantRoute::following_group(
    const traffic::ProtectedRoute& leader) const {
    if (!can_review_following()) return {};
    const auto& chain = job.following();
    if (chain.empty() || chain.front().key != leader.key) return {};
    return job.plan.following_review.group_deadline({*job.graph, job.timed->grant_window, job.wanted,
        *allowed.detour, chain, job.decision_tick, following_deadline(), following_stop(0), false}, leader);
}

std::optional<traffic::ReadyPassage> MissionRunner::GrantRoute::stopped_member(
    const traffic::DepartureOrder& order, const traffic::DepartureOrder::Entry& entry) const {
    if (!pass.snapshot.healthy(entry.robot)) return {};
    return waiting_member(order, entry);
}

// Отдельно проверяем принадлежность к очереди. Запоздалый State
// разрешает только сверку прежнего решения, без нового сравнения.
std::optional<traffic::ReadyPassage> MissionRunner::GrantRoute::waiting_member(
    const traffic::DepartureOrder& order, const traffic::DepartureOrder::Entry& entry) const {
    const auto it = pass.candidates.find(entry.robot);
    if (it == pass.candidates.end()) return {};
    const auto& c = *it->second;
    const auto& m = *c.mission;
    const auto& base = pass.reservations.base(entry.robot);
    if (base.key != entry.key || base.reached != entry.anchor || base.edges.size() != entry.anchor ||
        c.step_attempt != 1 || runner.extensions_.contains(m.id) ||
        pass.history.confirmations.contains(m.id) || runner.passage_order_.postponed(m.id) ||
        !pass.branches.allows(m, c.step, base, c.plan->service_turn, &order) ||
        !runner.confirmed_boundary(m, *c.plan, c.step, *job.graph)) return {};
    return traffic::ReadyPassage{requested_path(*job.graph, c, base), c.rank, c.plan->grant_wait.credit(m.priority)};
}

bool MissionRunner::GrantRoute::wait_in_order(const traffic::DepartureOrder& order,
    const traffic::ProtectedRoute& leader, std::span<const traffic::ReadyPassage> opposing, std::size_t grant) {
    if (order.epoch != pass.branches.epoch || !order.checked_exits || !order.issued(leader) ||
        !can_review_following(&order) || pass.branches.in_group(leader, &order)) return false;

    // Учитываем и дальних участников. Новый встречный требует обычного пересчёта.
    const auto rest = std::span(order.sequence).subspan(1);
    for (const auto& peer : opposing)
        if (std::ranges::none_of(rest, [&](const auto& e) { return e.matches(peer.path); })) return false;

    std::vector<traffic::ReadyPassage> waiting;
    for (const auto& entry : rest) {
        auto member = stopped_member(order, entry);
        if (!member) return false;
        waiting.push_back(std::move(*member));
    }

    const auto motion = timing.observe(leader);
    const traffic::FollowingOrder group{order, leader, motion, pass.snapshot.occupants(), waiting};
    const auto result = group.compare(job.plan.following_review,
        {*job.graph, job.timed->grant_window, job.wanted, *allowed.detour, job.following(),
         job.decision_tick, following_deadline(), following_stop(0), false}, grant);
    if (!result) return false;

    const auto& choice = result->choice;
    pass.capture.observe([&](nlohmann::json& f) {
        record_order(f["following_order"], order, *result, job.decision_tick);
    });
    if (choice.action != Review::Action::Wait) return false;

    // Откладываем только объезд. Очередь и выданные разрешения сохраняются.
    runner.passage_order_.postpone(job.mission->id, traffic::PassageOrder::Wait::Group);
    job.plan.base_wait.note("queue", leader.robot);
    job.plan.grant_block.denied(traffic::GrantClock::now());
    for (const auto& entry : order.sequence)
        if (entry.robot != job.current.robot) runner.traffic_wakeup_.watch(entry.robot, choice.until);
    return true;
}

traffic::GateResult MissionRunner::GrantRoute::following_prefix(const traffic::FollowingQueue::Link& leader) {
    const auto& path = job.wanted;
    const auto& graph = *job.graph;
    const traffic::FollowingRelease release{graph, job.timed->grant_window,
        pass.snapshot.occupants(), pass.reservations.held(), path, leader};
    const auto prefix = release.propose(
        [&](auto i) { return job.same_direction(path.nodes, i); },
        [&](auto i) {
            return runner.opposing_lane(pass.opposing, graph.map_id,
                graph.nodes[path.nodes[i]].id, graph.nodes[path.nodes[i + 1]].id, path.robot).shared;
        });
    if (prefix.granted) {
        checked = pass.turn_pass.revision_of(job.candidate);
        if (!checked) return {};
        following_edges = prefix.released_nodes - job.old_size;
        return prefix;
    }

    // До освобождения пути допустимо только общее ребро до развилки.
    if (allowed.detour && leader.free_edges && !allowed.detour->edges.empty() &&
        path.edges[path.reached] == allowed.detour->edges.front() && following_stop(1))
        return Review::approach(graph, release.fleet, release.held, path);
    return {};
}

std::size_t MissionRunner::GrantRoute::following_on_wait() {
    // Если планировщик уже сравнил пути, его отказ остаётся в силе.
    if (checked) return continuation.following_edges(allowed);
    if (allowed.granted || allowed.wait || allowed.detour || job.turn || allowed.blocking_robot.empty())
        return 0;
    const auto& chain = job.following();
    if (chain.empty() || chain.front().robot != allowed.blocking_robot) return 0;

    // Без объезда сохраняем прежний предел подъезда. Границу внутри
    // перекрёстка и продвижение по неподтверждённому State отклоняем.
    const auto limit = traffic::FixedRouteGate::following_approach(allowed, job.wanted, job.current,
        pass.reservations.held(), job.timed->grant_window,
        [&](auto i) { return job.same_direction(job.wanted.nodes, i); });
    if (!limit || !following_prefix(chain.front()).granted) return 0;
    return following_edges <= limit ? following_edges : 0;
}

traffic::RouteRequest::Check MissionRunner::GrantRoute::before_turn(
    const traffic::FollowingQueue::Link& link, bool contested) const {
    const auto& path = job.wanted;
    const auto& via = *allowed.detour;
    if (!path.reached || via.nodes.size() < 2 || via.nodes[1] != path.nodes[path.reached - 1] ||
        (!link.final_update && !link.extending && !link.boundary_update &&
         link.direction != traffic::FollowingQueue::Direction::Other)) return {};

    const auto& held = pass.reservations.held();
    std::vector<traffic::ReadyPassage> peers;
    if (contested && !runner.has_ready_opposing(*job.graph, *job.mission, pass.opposing,
        std::span(path.nodes).subspan(path.reached), pass.now, &peers)) return {};

    const traffic::RouteRequest turn{*job.graph, pass.snapshot.occupants(), held, path, via};
    const auto request = turn.before_turn(link, timing, peers);
    if (request.reason != traffic::RouteRequest::Reason::None) {
        pass.capture.observe([&](nlohmann::json& f) {
            auto& row = f["route_request"];
            row["reason"] = request_name(request.reason);
            row["owner"] = link.key;
            row["clearance_ms"] = request.clearance_ms;
            row["clear_after_exit"] = request.clear_after_exit;
            for (const auto& peer : peers) row["opposing"].push_back(peer.path);
        });
    }
    return request;
}

bool MissionRunner::GrantRoute::review_following(std::size_t detour_edges,
                                                  const std::optional<GroupPassage>& group) {
    if (!Review::allows_review(group, detour_edges) || !can_review_following()) return false;
    const auto& chain = job.following();
    const auto direct = std::span(job.wanted.nodes).subspan(job.current.reached);
    if (chain.empty() || direct.size() < 2) return false;
    const bool contested = timing.ready_opposing(direct);

    // Сверка двух сообщений может только отложить уже выбранный объезд.
    if (continuation.applied() && !traffic::FollowingRelease::can_sync(
        continuation.choice(), *allowed.detour, chain.front())) return false;
    // Замена пути после выбора границы сделала бы недействительными ссылки на объезд.
    const bool available = detour_edges != 0;
    // Встречная заявка запрещает продвижение. Допустимо лишь остаться в стороне,
    // если проверены направление и выезд всех встречных участников.
    const auto request = available && chain.size() == 1 && !continuation.applied()
        ? before_turn(chain.front(), contested) : traffic::RouteRequest::Check{};
    const bool crossing = request.passage.has_value();
    if (contested && !crossing) return false;
    auto deadline = following_deadline();
    if (crossing) {
        constexpr auto budget = traffic::DetourTiming::max_exit_wait;
        const auto spent = std::min<std::uint64_t>(budget, job.candidate.rank.wait_ms);
        const auto end = job.decision_tick + std::chrono::milliseconds(budget - spent);
        if (!deadline || end < *deadline) deadline = end;
    }
    auto prefix = available || continuation.applied() ? traffic::GateResult{} : following_prefix(chain.front());
    if (!available && !prefix.granted) return false;
    const auto choice = job.plan.following_review.choose({*job.graph, job.timed->grant_window, job.wanted,
        *allowed.detour, chain, job.decision_tick, deadline, available && following_stop(0),
        prefix.granted, following_edges, available, request});
    if (choice.action != Review::Action::Approach) following_edges = 0;
    pass.capture.observe([&](nlohmann::json& f) {
        const auto left = choice.until > job.decision_tick ?
            std::chrono::ceil<std::chrono::milliseconds>(choice.until - job.decision_tick).count() : 0;
        f["following_choice"] = {{"action", decision_name(choice.action)}, {"peer", choice.peer},
            {"advance_edges", following_edges}, {"detour_edges", detour_edges},
            {"direct_ms", choice.direct_ms}, {"detour_ms", choice.detour_ms}, {"left_ms", left}};
    });
    return apply_following(choice, std::move(prefix));
}

bool MissionRunner::GrantRoute::apply_following(const Review::Choice& choice, traffic::GateResult&& prefix) {
    using enum Review::Action;
    switch (choice.action) {
        case NotApplicable:
        case OutOfSync:
        case Expired:
        case Detour:
            // Сохраняем прежний вариант. Это ещё не разрешение на проезд.
            return false;
        case Approach:
            // Окно, очередь и BaseAdmission проверят предложенный подъезд.
            allowed = std::move(prefix);
            detour_group.reset();
            return false;
        case Unconfirmed:
            // Срок истёк. Не ставим просроченный таймер на следующий проход.
            job.plan.base_wait.note("peer_state_timeout", choice.peer);
            job.plan.grant_block.denied(traffic::GrantClock::now());
            return true;
        case Wait:
        case Sync:
            job.plan.base_wait.note(choice.action == Sync ? "peer_state" : "following", choice.peer);
            job.plan.grant_block.denied(traffic::GrantClock::now());
            for (const auto& link : job.following()) runner.traffic_wakeup_.watch(link.robot, choice.until);
            return true;
    }
    return false;
}
