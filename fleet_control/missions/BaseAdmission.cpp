#include "missions/MissionRunner.hpp"
#include "missions/BaseLog.hpp"
#include "missions/grants/ProposalReview.hpp"
#include "traffic/JunctionApproach.hpp"

#include <algorithm>
#include <format>
#include <ranges>
#include <spdlog/spdlog.h>

using traffic::replay::BaseCheck;

// Проверка одного предложения. Все ссылки действуют до установки резерва.
// Повторно читаем выданные соседям участки, даже если ранее путь был свободен.
struct MissionRunner::BaseAdmission {
    MissionRunner& runner;
    Mission& mission;
    Plan& plan;
    std::size_t step;
    const Graph& graph;
    const traffic::GrantWindow& window;
    const traffic::ProtectedRoute& base;
    traffic::BaseGrant& grant;
    const traffic::BaseLimits& limits;
    traffic::GrantKind kind;
    std::optional<traffic::TrafficPassages> claims;

    bool recovery() const { return kind == traffic::GrantKind::Recovery; }
    bool transit() const { return mission.transit_yield && base.edges.empty(); }
    bool terminal() const { return reaches_step_end(plan, step, grant.route, &grant.request); }
    bool parking() const { return terminal() && next_moving_step(plan, step) == plan.routes.size(); }

    bool can_hold(std::uint32_t node, bool final);
    bool check_start();
    bool fit_exits(std::vector<std::string>& guards);
    bool check_window();
    bool check_stop();
    std::optional<std::vector<std::string>> check(BaseCheck& refusal);
};

bool MissionRunner::BaseAdmission::can_hold(std::uint32_t node, bool final) {
    if (!final && !claims) {
        auto active = runner.missions_.active();
        std::erase_if(active, [&](auto* peer) { return peer->map_id != mission.map_id; });
        for (const auto* peer : active)
            if (peer->state != "QUEUED" && !runner.is_next(peer->id) && !runner.plans_.contains(peer->id))
                return false;
        claims.emplace(runner.traffic_passages(active));
    }
    const auto& route = grant.route;
    if (limits.approach_to) {
        // Для безопасного подъезда разрешено одно ребро от подтверждённой границы.
        if (final || kind != traffic::GrantKind::Extension || grant.request.has_replace_tail() ||
            limits.before_conflict != 1 || route.nodes.size() != base.nodes.size() + 1 ||
            node != route.nodes.back() || base.reached + 1 != base.nodes.size()) return false;
        if (!traffic::junction_access_clear(graph, window, *claims, runner.traffic_availability_->traffic_occupants(),
                std::views::values(runner.traffic_routes_), base, node, *limits.approach_to)) return false;
    } else if (!final && !claims->can_wait(graph.map_id, graph.nodes[node].id, mission.robot_id)) {
        return false;
    }
    return runner.stop_admitted(mission, plan, step, node, final, false);
}

bool MissionRunner::BaseAdmission::check_start() {
    const auto& route = grant.route;
    if (transit()) {
        // Служебный выезд резервируем до стоянки. Промежуточная остановка закроет проезд.
        if (recovery() || grant.request.has_replace_tail() || !terminal() ||
            !runner.ready_to_cross(mission, plan, step, graph, base)) return false;
        const auto path = runner.transit_yield_route(mission, graph, mission.robot_id, base.nodes.front());
        return path && path->nodes == route.nodes && path->edges == route.edges;
    }
    if (!base.edges.empty() || limits.before_conflict || limits.shared[0] || limits.shared[1]) return true;
    const auto end = window.approach_end(route.nodes);
    if (!end) return true;
    // Выезд за перекрёсток нельзя засчитать по короткому подъезду к нему.
    if (kind == traffic::GrantKind::Extension) return false;
    const auto stop = traffic::GrantWindow::last_usable_stop(*end,
        [&](auto i) { return can_hold(route.nodes[i], false); });
    if (!stop) return false;
    grant.limit(stop + 1);
    return true;
}

bool MissionRunner::BaseAdmission::fit_exits(std::vector<std::string>& guards) {
    auto& route = grant.route;
    const auto proposed = route.nodes.size();
    const auto stop = [&](std::size_t i) {
        return !recovery() && limits.allow_shorter && !window.is_junction(route.nodes[i]) &&
               can_hold(route.nodes[i], false);
    };
    route.terminal_parking = parking();
    if (!runner.with_joint_exits(graph, mission.robot_id, [&](auto& router, auto fleet, auto exits) {
            return traffic::fit_joint_grant(graph, router, fleet, runner.traffic_routes_, exits, route, stop, guards);
        })) {
        const auto& node = graph.nodes[route.nodes.back()].id;
        const auto reason = std::format("joint base waits before {} to preserve a departure", node);
        if (plan.stop_wait_reason != reason) {
            spdlog::info("[traffic] mission {}: {}", mission.id, reason);
            plan.stop_wait_reason = reason;
        }
        plan.base_wait.note("exit", {}, node);
        plan.grant_block.denied(traffic::GrantClock::now());
        return false;
    }
    if (route.nodes.size() != proposed) {
        grant.limit(route.nodes.size());
        spdlog::info("[traffic] joint base: {} limited to {} to preserve a departure",
                     mission.id, graph.nodes[route.nodes.back()].id);
    }
    return true;
}

bool MissionRunner::BaseAdmission::check_window() {
    const auto tail = std::span(grant.route.nodes).subspan(base.nodes.size() - 1);
    const auto issued = std::span(base.nodes).subspan(base.reached);
    const bool final = terminal();
    const auto& shared = limits.shared;
    const bool rolling = limits.rolling_junction;
    if (rolling && (recovery() || issued.size() < 2)) return false;
    std::optional<std::size_t> limit;
    if (limits.checked_exit_after_lookahead) {
        // Остановка в середине встречной полосы недопустима.
        if (recovery() || rolling || limits.before_conflict || transit() || grant.request.has_replace_tail() ||
            !traffic::matches_opposing_exit_after_lookahead(window, issued, tail, shared)) return false;
        limit = tail.size() - 1;
    } else if (rolling && tail.size() == 2) {
        if (final || !window.is_junction(tail.back()) || !can_hold(tail.back(), false)) return false;
        limit = 1;
    } else if (!transit()) {
        // Для продления на ходу считаем окно от конца уже выданной base.
        limit = window.junction_end(rolling ? issued.last(1) : issued, tail, tail.size() - 1, final,
            [&](auto i) {
                if (!recovery()) return i + 1 == tail.size();
                return can_hold(tail[i], final && i + 1 == tail.size());
            }, shared);
    }
    if (rolling && !limit) return false;
    if (limits.before_conflict) {
        const auto stop = tail.size() - 1;
        if (window.stage_before_group(issued, tail, stop, limits.before_conflict,
                [&](auto i) { return i == stop && can_hold(tail[i], false); }) != stop) return false;
        limit = stop;
    }
    if (!limit) return true;
    if (!*limit || (!recovery() && *limit + 1 != tail.size())) return false;
    if (recovery()) {
        grant.limit(base.nodes.size() + *limit);
        return true;
    }
    const bool crossing = limits.checked_exit_after_lookahead || window.is_junction(tail[1]) ||
                          shared[0] || shared[1];
    return !crossing || runner.ready_to_cross(mission, plan, step, graph, base);
}

bool MissionRunner::BaseAdmission::check_stop() {
    // Проверяем только добавленные рёбра после окончательного выбора границы.
    if (!recovery() && !runner.joint_cycle_.empty()) {
        const auto tail = std::span(grant.route.nodes).subspan(base.nodes.size() - 1);
        if (const auto* peer = runner.joint_cycle_.blocker(
                {graph, runner.traffic_availability_->traffic_occupants()}, mission.robot_id, tail)) {
            plan.base_wait.note("peer_state", *peer);
            return false;
        }
    }
    const bool rolling = limits.rolling_junction && kind == traffic::GrantKind::Extension &&
                         !grant.request.has_replace_tail();
    if (!runner.stop_admitted(mission, plan, step, grant.route.nodes.back(), terminal(), true, nullptr,
                              rolling ? PointCheck::Rolling : PointCheck::Normal)) return false;
    grant.route.terminal_parking = parking();
    return true;
}

std::optional<std::vector<std::string>> MissionRunner::BaseAdmission::check(BaseCheck& refusal) {
    // Указываем текущую проверку. Повторный расчёт мог бы увидеть уже другой резерв.
    refusal = BaseCheck::PassageOrder;
    if (!recovery() && runner.passage_order_.held(mission.id)) return {};
    refusal = BaseCheck::Start;
    if (!check_start()) return {};
    // При восстановлении сначала ограничиваем окно. Правило общее для всех выдач.
    auto guards = traffic::admit_joint_grant(kind,
        [&](auto& arrivals) { refusal = BaseCheck::Departure; return fit_exits(arrivals); },
        [&] { refusal = BaseCheck::Window; return check_window(); });
    if (!guards) return {};
    refusal = BaseCheck::Stop;
    if (!check_stop()) return {};
    refusal = BaseCheck::Reservation;
    return guards;
}

traffic::BaseResult MissionRunner::queue_base(traffic::BaseGrant grant, traffic::GrantDecision decision,
        const traffic::BaseLimits& limits, traffic::PassReservations* pass) {
    return pass_trace_.attempt(grant, base_manager_, [&](auto& refusal) {
        return try_queue_base(grant, decision, limits, pass, refusal);
    });
}

traffic::BaseResult MissionRunner::try_queue_base(traffic::BaseGrant& grant, traffic::GrantDecision decision,
        const traffic::BaseLimits& limits, traffic::PassReservations* pass, BaseCheck& refusal) {
    const auto& request = grant.request;
    auto* job = missions_.find(request.mission_id());
    refusal = BaseCheck::Mission;
    if (!job || job->state != "RUNNING") return {};
    refusal = BaseCheck::CommandPending;
    if (sending_.contains(job->id) || extensions_.contains(job->id)) return {};
    refusal = BaseCheck::Step;
    if (!job->current_step || *job->current_step < 0 ||
        request.move_node_id() != "s" + std::to_string(*job->current_step)) return {};
    const auto step = static_cast<std::size_t>(*job->current_step);
    const auto found = plans_.find(job->id);
    const auto held = traffic_routes_.find(job->robot_id);
    refusal = BaseCheck::MissingPlanOrBase;
    if (found == plans_.end() || held == traffic_routes_.end()) return {};
    auto& plan = found->second;
    const auto& route = grant.route;
    const auto& base = held->second;
    const auto* graph = maps_.find(job->map_id);
    const auto* planner = maps_.timed_detour(job->map_id);
    refusal = BaseCheck::Route;
    if (!graph || !planner || step >= plan.progress.size() || route.robot != job->robot_id ||
        route.map != job->map_id || route.version != plan.traffic_version || graph->version != route.version ||
        base.reached >= base.nodes.size() || route.nodes.size() <= base.nodes.size()) return {};

    BaseAdmission admission{*this, *job, plan, step, *graph, planner->grant_window, base, grant, limits, decision.kind, {}};
    const traffic::BaseApplication application{base_manager_, pass};
    refusal = BaseCheck::ReservationContext;
    const auto result = application.apply(grant, plan.progress[step], journal_attempt(job->id),
        decision, [&] {
            auto guards = admission.check(refusal);
            if (guards && pass) ProposalReview::before_reserve(*this, *pass, grant);
            return guards;
        });
    if (!result) return {};
    extension_timer_.cancel();
    plan.stop_wait_reason.clear();
    plan.grant_block.reset();
    plan.base_wait.note("queued");
    plan.base_wait.publish(traffic::GrantClock::now(), traffic::wait_log(job->id, job->robot_id));
    return result;
}

// Восстановление проходит тот же допуск. Дополнительные ограничения сохраняем.
bool MissionRunner::queue_recovery_extension(const Mission& mission) {
    if (!traffic_availability_ || !traffic_availability_->robot_epoch() ||
        !recovery_move(mission) || mission.state != "RUNNING" || extensions_.contains(mission.id) ||
        !mission.current_step || *mission.current_step != 0) return false;
    const auto started = traffic::GrantClock::now();
    auto permit = assess_route(mission.id, mission.robot_id);
    if (!permit.route.granted) return false;
    auto planned = plans_.find(mission.id);
    if (planned == plans_.end() || planned->second.progress.empty()) return false;
    const auto& previous = planned->second.progress.front();
    if (previous.last_node_index() + 1 < previous.released_nodes()) {
        const auto* timed = maps_.timed_detour(mission.map_id);
        if (!timed) return false;
        const auto end = timed->grant_window.approach_end(permit.proposed.nodes);
        // При адресной сверке не выдаём сразу второй командой весь оставшийся путь.
        if (end && previous.released_nodes() <= *end + 1) return false;
    }
    auto grant = traffic::BaseGrant::extend(mission.id, 0, previous, std::move(permit.proposed));
    const auto& attempts = planned->second.step_attempts;
    return queue_base(std::move(grant), traffic::grant_decision(traffic::GrantKind::Recovery,
        started, 0, attempts.empty() ? 0 : attempts.front()), {}, nullptr).has_value();
}

traffic::DispatchCheck MissionRunner::check_detour(
    const Mission& mission, const Plan& plan, const fms::dispatch::v1::ExtendMissionRequest& request) const {
    if (!mission.current_step || *mission.current_step < 0 ||
        request.move_node_id() != "s" + std::to_string(*mission.current_step)) return {"step_changed"};

    const auto step = static_cast<std::size_t>(*mission.current_step);
    const auto* graph = maps_.find(mission.map_id);
    const auto found = traffic_routes_.find(mission.robot_id);
    if (!graph || found == traffic_routes_.end() || !at_tail_boundary(mission, plan, step, *graph))
        return {"tail_boundary"};

    const auto& progress = plan.progress[step];
    const auto& base = found->second;
    const auto& tail = request.replace_tail();
    const auto anchor = progress.last_node_index();
    if (request.revision() != progress.revision() + 1 || tail.from_index() != anchor ||
        base.key != mission.id + "/" + std::to_string(journal_attempt(mission.id)) + "/" + request.move_node_id() ||
        base.version != graph->version || base.map != graph->map_id || base.reached != anchor ||
        base.nodes.size() != request.released_nodes() || base.edges.size() + 1 != base.nodes.size() ||
        tail.nodes_size() != tail.edges_size() || base.edges.size() <= anchor) return {"tail_context"};

    const auto tail_size = static_cast<std::size_t>(tail.edges_size());
    const auto released = base.edges.size() - anchor;
    if (released > tail_size) return {"tail_size"};

    try {
        // С командой сверяется именно защищённый префикс полной геометрии.
        for (std::size_t i = 0; i < released; ++i) {
            const auto at = anchor + i;
            if (graph->nodes.at(base.nodes[at + 1]).id != tail.nodes(static_cast<int>(i)).node_id() ||
                graph->edges.at(base.edges[at]).id != tail.edges(static_cast<int>(i)).edge_id()) return {"tail_geometry"};
        }
        if (auto route = check_reserved_route(*graph, base); !route.ready()) return route;
        if (released == tail_size) return {};

        // За время записи журнала путь соседа мог измениться.
        const auto active = missions_.active();
        const auto claims = traffic_passages(active);
        const auto& stop = graph->nodes.at(base.nodes.back()).id;
        if (claims.can_wait(mission.map_id, stop, mission.robot_id)) return {};
        const auto denied = [&](std::string reason) {
            return traffic::DispatchCheck::passage(std::move(reason), claims, mission.map_id, stop, mission.robot_id);
        };
        // До и после записи журнала заново сверяем встречный маршрут.
        const auto& guard = extensions_.at(mission.id).merge_guard;
        if (!guard) return denied("tail_stop");
        if (extensions_.contains(guard->mission)) return denied("merge_pending");
        const auto* other = missions_.find(guard->mission);
        if (!other || other->state != "RUNNING" || !other->current_step || other->robot_id != guard->robot)
            return denied("merge_mission");
        const auto& peer = plans_.at(other->id);
        const auto& route = traffic_routes_.at(guard->robot);
        const auto& path = peer.routes.at(*other->current_step);
        const auto& move = peer.progress.at(*other->current_step);
        if (peer.status_instance != mission_stream_instance_ || peer.traffic_version != graph->version ||
            route.nodes.empty() || move.revision() != move.confirmed_revision() || !move.update_rejected().empty() ||
            move.released_nodes() != route.nodes.size() || route.edges.size() >= path.size() ||
            graph->nodes.at(route.nodes.back()).id != path[route.edges.size()])
            return denied("merge_progress");
        if (!guard->permits(claims, base, route, std::span(path).subspan(route.edges.size()), stop))
            return denied("merge_guard");
        return {};
    } catch (const std::logic_error&) {
        return {"tail_snapshot"};
    }
}

traffic::DispatchCheck MissionRunner::check_reserved_route(const Graph& graph, const traffic::ProtectedRoute& base) const {
    // Сверяем тот же зарезервированный участок с текущими роботами и проездами.
    try {
        std::vector<traffic::ProtectedRoute> held;
        held.reserve(traffic_routes_.size());
        for (const auto& [robot, route] : traffic_routes_) held.push_back(route);
        auto gate = traffic_gate_.check(graph, traffic_availability_->traffic_occupants(), held, base);
        if (gate.granted) return {};
        return {"reserved_route", {}, std::move(gate.blocking_robot), std::move(gate.reason)};
    } catch (const std::logic_error&) {
        return {"reserved_snapshot"};
    }
}
