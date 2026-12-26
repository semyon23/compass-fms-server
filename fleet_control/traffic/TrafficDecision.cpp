#include "traffic/TrafficDecision.hpp"
#include "traffic/TransitYield.hpp"

namespace traffic {
namespace {
using Action = TrafficDecision::Action;
using Reason = TrafficDecision::Reason;
using Choice = RouteContinuation::Action;
using Tick = RouteReview::Clock::time_point;

std::optional<Tick> watch_until(const DetourWait& wait, const ContinuationPlanner::Routes& routes, Tick now) {
    if (wait.review && wait.review->until > now) return wait.review->until;
    if (!wait.confirmed_exit || !wait.blocker_order || wait.until <= now) return {};
    // На последнем ребре итоговый State может прийти до очередного запуска планировщика.
    const auto peer = routes.find(wait.blocker);
    if (peer == routes.end() || peer->second.key != wait.blocker_key ||
        peer->second.reached + 2 != peer->second.nodes.size()) return {};
    return wait.until;
}
} // namespace

bool ContinuationPlanner::changed_path() const {
    // Выезд с рабочей точки имеет собственную проверку циклического маршрута.
    return input_.independent && input_.on_detour && !input_.local_departure;
}

ContinuationPlanner::Check ContinuationPlanner::prepare(const Evaluate& evaluate) {
    if (!changed_path()) return Check::Physical;
    if (input_.at_boundary) return Check::Compare;
    checked_ = true;
    choice_ = evaluate(Tail::Review, nullptr);
    if (choice_.action == Choice::Recheck) return Check::Recheck;
    // При неизвестной цене пути сохраняем проверку подъезда к последней развилке.
    return choice_.shortcut || choice_.scores[0] ? Check::Compare : Check::Physical;
}

std::optional<ContinuationPlanner::Tail> ContinuationPlanner::review_mode(
    const GateResult& gate, bool grouped) const {
    if (!input_.independent) return {};
    const auto issued = input_.base.nodes.size();
    if (input_.at_boundary && !input_.local_departure && !grouped &&
        can_review_passage(gate, issued, changed_path())) return Tail::Confirmed;

    // На прежнем пути можно проверить попутный подъезд к действующей base лидера.
    if (!changed_path() && !gate.wait && !gate.detour && gate.free_nodes > issued &&
        input_.routes.contains(gate.blocking_robot)) return Tail::Locked;
    return {};
}

bool ContinuationPlanner::review(GateResult& gate, bool grouped, const Evaluate& evaluate) {
    if (const auto mode = review_mode(gate, grouped)) {
        checked_ = true;
        choice_ = evaluate(*mode, gate.detour ? &*gate.detour : nullptr);
        // Объяснение сравнения группы остаётся в журнале даже при отсутствии победителя.
        if (choice_.action == Choice::Recheck)
            return *mode == Tail::Confirmed && choice_.passage.has_value();
    }
    if (!checked_) return true;
    if (choice_.shortcut) {
        const auto& opposing = input_.timing.ready_opposing;
        const auto direct = std::span(input_.wanted.nodes).subspan(input_.base.edges.size());
        const bool on_current = opposing && opposing(direct);
        // Если встречный ждёт только за развилкой на старом пути, сохраняем
        // возможность свернуть. На ходу можно лишь сократить новое предложение
        // до уже проверенной общей части. Порядок группы не пересматриваем.
        const bool approach = on_current && !grouped && !input_.at_boundary &&
            input_.base.reached < input_.base.edges.size() && changed_path() &&
            choice_.action == Choice::Approach && choice_.edges && choice_.waiting_for.empty() &&
            gate.granted && !gate.detour && gate.released_nodes > input_.base.nodes.size() + choice_.edges;
        contested_ = !opposing || (on_current && !approach) || opposing(choice_.shortcut->nodes);
    }
    if (!gate.wait) original_ = gate;
    applied_ = !contested_ && apply_continuation(choice_, input_.base, input_.wanted, gate);
    return true;
}

void ContinuationPlanner::keep_group_route(GateResult& gate) {
    // Выбранный поворот затронул встречную очередь. Возвращаем первоначальный допуск.
    gate = original_;
    applied_ = false;
}

std::optional<TrafficDecision> ContinuationPlanner::stop(std::optional<Tick> deadline) const {
    if (choice_.passage && choice_.action == Choice::Recheck)
        return TrafficDecision{Action::Recheck, Reason::ChangedInput};
    if (!applied_ || choice_.edges) return {};
    const bool boundary = choice_.action == Choice::WaitForBoundary;
    if (choice_.waiting_for.empty() || !deadline || *deadline <= input_.timing.tick) deadline.reset();
    return TrafficDecision{Action::Wait, boundary ? Reason::Boundary : Reason::PeerExit,
                           0, false, choice_.waiting_for, deadline};
}

bool ContinuationPlanner::request_yield(const GateResult& gate, std::optional<std::size_t> window_edges) const {
    if (!input_.at_boundary || !TransitYield::should_check(gate, input_.base.nodes.size(), window_edges))
        return false;
    // При нулевой выдаче проверяем владельца до поиска стоянки по всему парку.
    return !window_edges || !input_.routes.contains(gate.blocking_robot);
}

TrafficDecision ContinuationPlanner::decide(const GateResult& gate) const {
    if (gate.wait)
        return {Action::Wait, Reason::PeerExit, 0, false, gate.wait->blocker,
                watch_until(*gate.wait, input_.routes, input_.timing.tick)};
    if (request_yield(gate)) return {Action::RequestYield, Reason::Obstacle, 0, false, gate.blocking_robot};
    return travel(gate);
}

TrafficDecision ContinuationPlanner::travel(const GateResult& gate) const {
    const auto issued = input_.base.nodes.size();
    if (!gate.granted || gate.released_nodes <= issued)
        return {Action::Wait, Reason::Obstacle, 0, false, gate.blocking_robot};
    const auto edges = gate.released_nodes - issued;
    if (applied_ && choice_.action == Choice::Follow)
        return {Action::Approach, Reason::Following, edges, false, gate.blocking_robot};
    if (applied_ && (choice_.action == Choice::Approach || choice_.action == Choice::TurnToStop))
        return {Action::Approach, Reason::ShorterPath, edges, gate.detour.has_value(), choice_.waiting_for};
    if (gate.first_approach) return {Action::Approach, Reason::Junction, edges, gate.detour.has_value()};
    if (gate.detour)
        return {Action::Detour, gate.shorter_tail ? Reason::ShorterPath : Reason::Obstacle, edges, true};
    return {Action::Extend, Reason::ClearPath, edges};
}

std::size_t ContinuationPlanner::following_edges(const GateResult& gate) const {
    if (choice_.action != Choice::Follow || gate.wait || gate.detour || contested_) return 0;
    return choice_.edges;
}
} // namespace traffic
