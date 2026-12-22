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
    case Action::Recheck: return "recheck";
    }
    return "recheck";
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
        const auto fork = at + common_edges(Path(path.edges).subspan(at), result.shortcut->edges);
        const auto limit = now + milliseconds(request.wait_left);
        wait_ = Wait{path.key, path.version, fork, wait_ ? std::min(limit, wait_->until) : limit};
    }
    return result;
}

bool apply_continuation(const RouteContinuation& choice, const ProtectedRoute& base,
                        const ProtectedRoute& plan, GateResult& gate) {
    // Не подменяем согласованное ожидание, первый подъезд и объезд препятствия.
    if (gate.wait || gate.first_approach || gate.detour || gate.review_at_fork ||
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
    case Action::ReplaceTail:
        if (!via || !count || !choice.waiting_for.empty() || count > via->edges.size() ||
            (!gate.granted && !gate.free_nodes) || base.reached != base.edges.size() ||
            count <= common_edges(tail, via->edges)) return false;
        gate = {.granted = true, .reason = "shorter continuation after confirmed stop",
                .released_nodes = issued + count, .detour = via, .shorter_tail = true, .branch_change = true};
        return true;
    case Action::Approach:
    case Action::Follow:
        if (choice.action == Action::Approach && (!via || count > common_edges(tail, via->edges))) return false;
        if (!count || count >= tail.size() || issued + count > std::max(gate.free_nodes, gate.released_nodes))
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
