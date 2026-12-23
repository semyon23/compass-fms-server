#include "traffic/RouteReview.hpp"

#include <algorithm>

namespace traffic {
namespace {
using Action = RouteContinuation::Action;
using Path = std::span<const std::uint32_t>;

std::size_t common_edges(Path a, Path b) {
    return std::ranges::mismatch(a, b).in1 - a.begin();
}
} // namespace

std::string_view action_name(RouteContinuation::Action action) {
    switch (action) {
    case Action::Continue: return "continue";
    case Action::Approach: return "approach";
    case Action::Follow: return "follow";
    case Action::WaitForExit: return "wait_exit";
    case Action::WaitForBoundary: return "wait_boundary";
    case Action::ReplaceTail: return "replace_tail";
    case Action::TurnToStop: return "turn_to_stop";
    case Action::Recheck: return "recheck";
    }
    return "recheck";
}

bool can_review_passage(const GateResult& gate, std::size_t issued_nodes, bool on_detour) {
    if (gate.wait || gate.review_at_fork || gate.first_approach || gate.shorter_tail) return false;
    if (!gate.detour) return on_detour;
    return gate.granted && !gate.detour->edges.empty() &&
        gate.detour->nodes.size() == gate.detour->edges.size() + 1 &&
        gate.released_nodes == issued_nodes + gate.detour->edges.size();
}

RouteContinuation RouteReview::evaluate(
    const RouteScene& scene, ContinuationRequest request, Clock::time_point now) {
    using namespace std::chrono;
    const auto& path = request.plan;
    const auto it = scene.held.find(path.robot);
    if (it == scene.held.end()) return {};
    const auto at = it->second.edges.size();
    if (wait_ && (wait_->key != path.key || wait_->version != path.version || at > wait_->fork))
        wait_.reset();
    request.wait_left = std::min(request.wait_left, DetourTiming::max_exit_wait);
    if (wait_) {
        // Отсчитываем срок от первого решения, включая время общего подъезда.
        const auto left = ceil<milliseconds>(wait_->until - now).count();
        request.wait_left = std::min(request.wait_left, std::max<Time>(0, left));
    }
    auto result = review_continuation(scene, request, &search_);
    if (!result.waiting_for.empty() && result.shortcut) {
        // После поворота на подъезд сохраняем исходный срок до его конца.
        const auto fork = at + std::max(result.edges,
            common_edges(Path(path.edges).subspan(at), result.shortcut->edges));
        const auto limit = now + milliseconds(request.wait_left);
        wait_ = Wait{path.key, path.version, fork, wait_ ? std::min(limit, wait_->until) : limit};
    }
    return result;
}

bool apply_continuation(const RouteContinuation& choice, const ProtectedRoute& base,
                        const ProtectedRoute& plan, GateResult& gate) {
    // Учитываем только тот свободный объезд, который проверили на этом снимке.
    // Чужое решение, согласованное ожидание и первый подъезд не меняем.
    if (gate.wait || gate.first_approach || gate.review_at_fork ||
        gate.detour.has_value() != !choice.offered_edges.empty() ||
        (gate.detour && (!can_review_passage(gate, base.nodes.size(), false) ||
            gate.detour->edges != choice.offered_edges ||
            base.reached != base.edges.size())) ||
        base.nodes.empty() || base.nodes.size() != base.edges.size() + 1 ||
        base.key != plan.key || base.robot != plan.robot || base.map != plan.map ||
        base.version != plan.version || base.reached != plan.reached ||
        plan.edges.size() <= base.edges.size() || plan.nodes.size() != plan.edges.size() + 1 ||
        !std::equal(base.nodes.begin(), base.nodes.end(), plan.nodes.begin()) ||
        !std::equal(base.edges.begin(), base.edges.end(), plan.edges.begin()))
        return false;

    const auto issued = base.nodes.size();
    const auto count = choice.edges;
    const auto tail = Path(plan.edges).subspan(base.edges.size());
    const auto& via = choice.shortcut;
    if (via && (via->edges.empty() || via->nodes.size() != via->edges.size() + 1 ||
        via->nodes.front() != base.nodes.back() || via->nodes.back() != plan.nodes.back())) return false;

    switch (choice.action) {
    case Action::TurnToStop:
    case Action::ReplaceTail:
        if (!via || !count || count > via->edges.size() ||
            (choice.action == Action::ReplaceTail && !choice.waiting_for.empty()) ||
            (choice.action == Action::TurnToStop && (choice.waiting_for.empty() || count == via->edges.size())) ||
            (!gate.granted && !gate.free_nodes) || base.reached != base.edges.size() ||
            count <= common_edges(tail, via->edges)) return false;
        if (gate.detour && gate.detour->edges == via->edges) {
            // Сохраняем сведения о препятствии для проверки встречной очереди.
            if (gate.detour->nodes != via->nodes) return false;
            gate.released_nodes = issued + count;
            return true;
        }
        gate = {.granted = true, .reason = choice.action == Action::TurnToStop
                    ? "approach before occupied passage" : "shorter continuation after confirmed stop",
                .released_nodes = issued + count, .detour = via, .shorter_tail = true, .branch_change = true};
        return true;
    case Action::Approach:
    case Action::Follow:
        if (choice.action == Action::Approach && (!via || count > common_edges(tail, via->edges))) return false;
        if (!count || count > tail.size()) return false;
        if (gate.detour) {
            // Число рёбер предложенного объезда не ограничивает длину
            // независимо проверенного подъезда на прежнем пути.
            if (choice.action != Action::Approach) return false;
            gate = {.granted = true, .reason = "keep checked approach before detour",
                    .released_nodes = issued + count};
            return true;
        }
        if (count == tail.size() || issued + count > std::max(gate.free_nodes, gate.released_nodes))
            return false;
        // Для отказа на попутном пути остаётся отдельная очередь подъездов.
        if (choice.action == Action::Follow && !gate.granted) return false;
        gate.granted = true;
        gate.released_nodes = issued + count;
        // Свободный выход за развилкой не должен снова расширить выбранную base.
        gate.free_nodes = std::min(gate.free_nodes, gate.released_nodes);
        return true;
    case Action::WaitForBoundary:
    case Action::WaitForExit:
        // Обычное отсутствие свободного префикса разбирает очередь конфликтов.
        if (!via || count) return false;
        gate = {.reason = choice.waiting_for.empty() ? "review at base end" : "waiting for shorter branch",
                .released_nodes = issued, .blocking_robot = choice.waiting_for};
        return true;
    default:
        return false;
    }
}

bool usable_turn(const GrantWindow& window, const ProtectedRoute& base, const routing::Route& path,
                 std::size_t clear, Time remaining, const FixedRouteGate::CanWait& can_wait,
                 const std::function<bool(std::size_t)>& opposing, const std::function<bool(std::size_t)>& admitted) {
    if (!clear || clear > path.edges.size() || path.nodes.size() != path.edges.size() + 1 ||
        base.reached >= base.nodes.size() || base.nodes.back() != path.nodes.front()) return false;
    const auto can_stop = [&](std::size_t i) {
        return GrantWindow::opposing_stop_allowed(i, path.edges.size(), false, opposing) && admitted(i);
    };
    const auto safe = [&](std::size_t i) {
        return (i == path.edges.size() || can_wait(path.nodes[i])) && can_stop(i);
    };
    const auto end = window.junction_end(Path(base.nodes).subspan(base.reached), path.nodes, clear, true, safe);
    if (end) return *end != 0;
    return window.limit(Path(path.nodes).first(clear + 1), Path(path.edges).first(clear),
                        remaining, can_wait, can_stop) != 0;
}
} // namespace traffic
