#include "traffic/PassageChoice.hpp"
#include "traffic/RouteInspection.hpp"

#include <algorithm>
#include <utility>

namespace traffic {
namespace {
using Result = PassageOption::Result;
using Path = std::span<const std::uint32_t>;
using inspection::Review;

// Ветка может возвращаться по пройденной дороге. Петля внутри нового хвоста не нужна.
std::optional<ProtectedRoute> replace_tail(const Review& r, const routing::Route& via) {
    if (via.edges.empty() || via.nodes.size() != via.edges.size() + 1 ||
        via.nodes.front() != r.base.nodes.back() || via.nodes.back() != r.request.plan.nodes.back() ||
        std::set(via.nodes.begin(), via.nodes.end()).size() != via.nodes.size()) return {};
    auto path = r.base;
    path.terminal_parking = r.request.plan.terminal_parking;
    path.edges.insert(path.edges.end(), via.edges.begin(), via.edges.end());
    path.nodes.insert(path.nodes.end(), via.nodes.begin() + 1, via.nodes.end());
    return path;
}

// Меняем только один horizon. Данные и порядок остальных участников сохраняем.
std::optional<PassageSnapshot> on_branch(const RouteScene& s, std::span<const PassageRoute> routes,
                                         const ProtectedRoute& path) {
    std::vector<PassageRoute> trial;
    trial.reserve(routes.size());
    for (const auto& r : routes)
        trial.push_back({r.base, r.base.robot == path.robot ? path : r.plan, r.next_edges});
    return linked_passages(s.graph, trial);
}

void describe_group(PassageOption& out, const PassageSnapshot& snapshot, const ProtectedRoute& path) {
    for (auto& group : passage_groups(snapshot)) {
        if (group.members.contains(path.robot)) {
            out.group = std::move(group);
            break;
        }
    }
    const auto& view = snapshot.at(path.robot);
    out.neighbors = view.neighbors_from(path.reached);
    for (const auto& section : view.sections)
        for (const auto& contact : section.contacts)
            if (contact.at == path.reached + out.edges) out.at_stop.insert(contact.peer);
}

Result classify(const Review& r, const ProtectedRoute& path, const PassageOption& out) {
    const auto at = r.base.edges.size();
    if (out.clear == path.edges.size() - at)
        return out.edges ? Result::Drive : Result::NoStop;
    // Отсутствие безопасного подъезда не разрешает остановку на перекрёстке.
    if (!out.edges && (r.scene.window.is_junction(path.nodes[at]) || !r.scene.can_stop(path, at, {})))
        return Result::NoStop;
    if (!out.release) return Result::UnknownExit;
    // Пока робот едет, срок ожидания тоже идёт. Вычитаем поездку только из простоя.
    if (*out.release > std::min(r.request.wait_left, DetourTiming::max_exit_wait))
        return Result::Deadline;
    return out.edges ? Result::Approach : Result::Wait;
}

PassageOption evaluate(const Review& r, const ProtectedRoute& path, const PassageSnapshot& snapshot) {
    const auto at = r.base.edges.size();
    const auto edges = Path(path.edges).subspan(at);
    const auto cost = tail_cost(r.scene.graph, r.scene.window, Path(path.nodes).subspan(at), edges);
    if (!cost) return {};
    const auto checked = inspection::inspect(r, path);
    PassageOption out;
    out.metres = cost->metres;
    out.clear = checked.clear;
    out.edges = checked.stop;
    out.blocker = checked.blocker;
    out.release = checked.release;
    describe_group(out, snapshot, path);
    out.result = classify(r, path, out);
    out.score = inspection::score(r, *cost, checked, edges, out.edges);
    if (out.score)
        out.score->usable = out.result == Result::Drive || out.result == Result::Wait ||
                            out.result == Result::Approach;
    return out;
}

// Сравниваем только реально доступные выезды. Один horizon без State не задаёт приоритет.
void check_neighbors(const Review& r, std::span<const PassageRoute> routes,
                     const ProtectedRoute& offer, PassageOption& out) {
    if (!r.request.observe) return;
    for (const auto& peer : routes) {
        const auto& base = peer.base;
        if (base.robot == offer.robot || !out.group.members.contains(base.robot) ||
            base.reached != base.edges.size() || base.terminal_parking ||
            peer.plan.edges.size() <= base.edges.size() || !r.request.observe(base).boundary_state_ms)
            continue;
        const ContinuationRequest waiting{peer.plan, ContinuationRequest::Tail::Confirmed, 0, 0};
        const Review neighbor{r.scene, waiting, base, r.held};
        const auto before = inspection::inspect(neighbor, peer.plan);
        if (!before.stop) continue;
        // Короткое безопасное продление тоже сохраняет возможность выезда.
        if (!inspection::safe_prefix(neighbor, peer.plan, before.clear, before.following_from,
                                     std::span(&offer, 1)))
            out.delayed.insert(base.robot);
    }
}

void check_order(const Review& r, const ProtectedRoute& path, PassageOption& out,
                 std::span<const PassageRoute> routes, std::span<const ProtectedRoute> earlier) {
    if (!out.edges || !out.score || !out.score->usable) return;
    auto offer = path;
    const auto end = r.base.edges.size() + out.edges;
    offer.terminal_parking &= end == path.edges.size();
    offer.nodes.resize(end + 1);
    offer.edges.resize(end);
    // Защита уже выбранных выдач обязательна и для соседей с другой геометрией пути.
    if (!earlier.empty()) {
        std::vector<ProtectedRoute> grants(earlier.begin(), earlier.end());
        grants.push_back(offer);
        const auto& s = r.scene;
        if (joint_base_issue(s.graph, s.router, s.fleet, s.held, grants, s.exits)) {
            out.score->usable = false;
            out.result = Result::PriorGrant;
            return;
        }
    }
    check_neighbors(r, routes, offer, out);
}

void compare_with_current(const Review& r, const PassageOption& current, const routing::Route& via,
                          PassageOption& next) {
    if (!next.score || !next.score->usable || !current.score || !current.score->usable) return;
    // Добровольная смена пути не должна отнять выезд у ещё одного готового робота.
    if (!std::ranges::includes(current.delayed, next.delayed)) {
        next.result = Result::LostExit;
    } else if (!next.score->pays_off(*current.score) ||
               !inspection::return_pays_off(r, via, *current.score, *next.score)) {
        next.result = Result::NoGain;
    } else return;
    next.score->usable = false;
}

} // namespace

std::string_view passage_result_name(PassageOption::Result result) {
    switch (result) {
    case Result::Invalid: return "invalid";
    case Result::Wait: return "wait";
    case Result::Approach: return "approach";
    case Result::Drive: return "drive";
    case Result::NoStop: return "no_stop";
    case Result::UnknownExit: return "unknown_exit";
    case Result::Deadline: return "deadline";
    case Result::PriorGrant: return "prior_grant";
    case Result::LostExit: return "lost_exit";
    case Result::NoGain: return "no_gain";
    }
    return "invalid";
}

PassageChoice compare_passage_routes(
    const RouteScene& s, const ContinuationRequest& q, std::span<const PassageRoute> routes,
    std::span<const routing::Route> alternatives, std::span<const ProtectedRoute> earlier) {
    if (q.tail != ContinuationRequest::Tail::Confirmed) return {};
    const auto self = std::ranges::find_if(routes, [&](const auto& item) { return item.plan.robot == q.plan.robot; });
    if (self == routes.end() || self->plan != q.plan) return {};
    const auto initial = checked_passages(s, routes);
    if (!initial) return {};
    std::vector<ProtectedRoute> held;
    for (const auto& route : routes) held.push_back(route.base);
    const Review r{s, q, self->base, held};
    if (!inspection::valid_request(r) ||
        std::ranges::any_of(earlier, [&](const auto& p) { return p.robot == q.plan.robot; }) ||
        (!earlier.empty() && joint_base_issue(s.graph, s.router, s.fleet, s.held, earlier, s.exits))) return {};

    PassageChoice out;
    out.options.reserve(1 + alternatives.size());
    auto& current = out.options.emplace_back(evaluate(r, q.plan, *initial));
    check_order(r, q.plan, current, routes, earlier);
    for (const auto& via : alternatives) {
        auto& next = out.options.emplace_back();
        const auto path = replace_tail(r, via);
        if (!path) continue;
        const auto snapshot = on_branch(s, routes, *path);
        if (!snapshot) continue;
        next = evaluate(r, *path, *snapshot);
        check_order(r, *path, next, routes, earlier);
        compare_with_current(r, current, via, next);
    }
    std::vector<std::optional<RouteScore>> scores;
    for (const auto& option : out.options) scores.push_back(option.score);
    out.selected = select_route_score(scores);
    return out;
}
} // namespace traffic
