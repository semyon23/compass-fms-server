#include "traffic/RouteContinuation.hpp"

#include <algorithm>

namespace traffic {
namespace {
using Action = RouteContinuation::Action;
using Result = PassageOption::Result;
using Path = std::span<const std::uint32_t>;

// Индекс 0 оставляем текущему пути. Другой выезд ищем только перед выбором объезда.
// Кэш поиска хранит геометрию. Состояние проезда проверяем заново даже при том же State.
std::vector<routing::Route> alternatives(const RouteScene& s, const ContinuationRequest& q,
                                          ShortcutSearch& search, std::size_t at) {
    const auto from = q.plan.nodes[at], goal = q.plan.nodes.back();
    const auto current = Path(q.plan.edges).subspan(at);
    std::vector<routing::Route> paths;
    const auto add = [&](const routing::Route& path) {
        if (!path.edges.empty() && !std::ranges::equal(current, path.edges) &&
            !std::ranges::contains(paths, path.edges, &routing::Route::edges))
            paths.push_back(path);
    };
    if (const auto& shortest = search.find(s.router, from, goal)) add(*shortest);
    if (q.detour) {
        if (const auto& other = search.other_exit(s.graph, s.router, from, goal)) add(*other);
        add(*q.detour);
    }
    return paths;
}

void select_branch(RouteContinuation& out, const ContinuationRequest& q, std::size_t at,
                   std::vector<routing::Route>& paths) {
    const auto& choice = *out.passage;
    const auto index = *choice.selected;
    const auto& option = choice.options[index];
    out.edges = option.edges;
    if (!index && !q.detour && q.earlier.empty() && option.result == Result::Drive) {
        out.action = Action::Continue;
        return;
    }

    // Если победил прежний путь, оставляем его horizon. Сравнение может
    // ограничить выдачу до остановки или отклонить предложенный объезд.
    const auto tail = Path(q.plan.edges).subspan(at);
    if (index) {
        out.shortcut = std::move(paths[index - 1]);
        out.scores[1] = option.score;
    } else {
        const auto nodes = Path(q.plan.nodes).subspan(at);
        out.shortcut = routing::Route{{nodes.begin(), nodes.end()}, {tail.begin(), tail.end()},
                                      option.score->drive / 1000.};
    }
    const auto common = std::ranges::mismatch(tail, out.shortcut->edges).in1 - tail.begin();
    if (option.result != Result::Drive) out.waiting_for = option.blocker;
    if (!option.edges) out.action = Action::WaitForExit;
    else if (option.edges <= static_cast<std::size_t>(common)) out.action = Action::Approach;
    else out.action = option.result == Result::Approach ? Action::TurnToStop : Action::ReplaceTail;
}
} // namespace

RouteContinuation review_passage(const RouteScene& scene, const ContinuationRequest& q, ShortcutSearch& search) {
    RouteContinuation out;
    const auto owner = scene.held.find(q.plan.robot);
    if (q.tail != ContinuationRequest::Tail::Confirmed || owner == scene.held.end() ||
        q.plan.nodes.size() != q.plan.edges.size() + 1 || q.routes.empty()) return out;
    const auto at = owner->second.edges.size();
    if (at >= q.plan.edges.size() || q.plan.nodes[at] >= scene.graph.nodes.size() ||
        q.plan.nodes.back() >= scene.graph.nodes.size()) return out;

    auto paths = alternatives(scene, q, search, at);
    out.passage = compare_passage_routes(scene, q, q.routes, paths, q.earlier);
    const auto& choice = *out.passage;
    if (choice.options.empty() || choice.options.front().result == Result::Invalid) return out;
    out.scores[0] = choice.options.front().score;
    if (choice.options.size() > 1) out.scores[1] = choice.options[1].score;
    if (q.detour) out.offered_edges = q.detour->edges;
    if (choice.selected) {
        select_branch(out, q, at, paths);
    } else if (!q.detour && choice.options.front().result != Result::PriorGrant) {
        // Без прогноза остаются штатные проверки свободного префикса,
        // попутного движения и разрешения тупиков. Поворота здесь нет.
        out.action = Action::Continue;
    }
    return out;
}
} // namespace traffic
