#include "traffic/RouteContinuation.hpp"
#include "traffic/ClearBeforeDetour.hpp"
#include "traffic/RouteInspection.hpp"

#include <algorithm>
#include <set>
#include <span>

namespace traffic {
namespace {
using Path = std::span<const std::uint32_t>;
using Tail = ContinuationRequest::Tail;
using Action = RouteContinuation::Action;
} // namespace

namespace inspection {

bool valid_request(const Review& r) {
    const auto& [s, q, base, held] = r;
    const auto& plan = q.plan;
    if (!s.can_stop || q.to_boundary < 0 || q.to_boundary == kForever || q.wait_left < 0 ||
        plan.map != s.graph.map_id || plan.version != s.graph.version ||
        base.map != plan.map || base.version != plan.version || base.terminal_parking ||
        base.key != plan.key || base.reached != plan.reached || plan.edges.size() <= base.edges.size() ||
        plan.nodes.size() != plan.edges.size() + 1 ||
        base.nodes.size() != base.edges.size() + 1 ||
        !std::equal(base.nodes.begin(), base.nodes.end(), plan.nodes.begin()) ||
        !std::equal(base.edges.begin(), base.edges.end(), plan.edges.begin())) return false;
    if (q.tail == Tail::Confirmed && (base.reached != base.edges.size() || q.to_boundary)) return false;
    std::set<std::string_view> ids;
    for (const auto& robot : s.fleet) {
        if (robot.robot.empty() || !ids.insert(robot.robot).second) return false;
        if (robot.robot == plan.robot && q.tail == Tail::Confirmed &&
            (base.nodes.back() >= s.graph.nodes.size() || robot.node != s.graph.nodes[base.nodes.back()].id))
            return false;
    }
    // До расчёта проверяем исходные резервы, габариты и защищённые выезды.
    return !joint_base_issue(s.graph, s.router, s.fleet, s.held, {}, s.exits) &&
        FixedRouteGate{}.check(s.graph, s.fleet, held, base).granted;
}

// Прогноз допустим только до последнего конфликта на подтверждённой base.
// На копии проверяем, что после выезда этого робота другой владелец не блокирует путь.
std::optional<Time> release_time(const Review& r, const ProtectedRoute& path,
                                 const ProtectedRoute& peer, const DetourObservation& state) {
    const auto& s = r.scene;
    const auto ahead = Path(peer.nodes).subspan(peer.reached);
    const auto tail = Path(path.nodes).subspan(r.base.edges.size());
    const auto clear = DepartureGeometry{s.graph, s.fleet}.clear_after(peer.robot, ahead, path.robot, tail);
    if (!clear || !*clear || *clear > state.confirmed_exit_edges ||
        !clear_after_exit(s.graph, s.fleet, r.held, path, peer)) return {};
    const auto progress = state.progress.value_or(ForecastProgress{0, 1.});
    if (!(progress.remaining_fraction >= 0 && progress.remaining_fraction <= 1) ||
        progress.incoming_remaining < 0 || (state.progress && progress.confirmed_edges < *clear)) return {};
    const auto drive = s.window.remaining_time(Path(peer.edges).subspan(peer.reached, *clear), progress);
    constexpr auto margin = DetourTiming::limits.release_margin;
    if (drive >= kForever - margin) return {};
    return drive + margin;
}

// Сначала ограничиваем предложение перекрёстком, затем проверяем общие выезды.
// Если выход занят, не обрезаем разрешение внутри перекрёстка.
std::size_t safe_prefix(const Review& r, const ProtectedRoute& path, std::size_t clear,
                        std::optional<std::size_t> following_from, std::span<const ProtectedRoute> fixed) {
    if (!clear) return 0;
    const auto& s = r.scene;
    const auto at = r.base.edges.size();
    const auto nodes = Path(path.nodes).subspan(at);
    const auto can_stop = [&](std::size_t i) {
        const auto final = i == path.edges.size();
        if (!final && s.window.is_junction(path.nodes[i])) return false;
        return s.can_stop(path, i, {}) ||
            (!final && following_from && i > *following_from &&
             r.request.can_follow && r.request.can_follow(path, i));
    };
    const auto issued = Path(r.base.nodes).subspan(r.base.reached);
    const auto stop = [&](auto i) { return can_stop(at + i); };
    const auto limit = std::min(clear, GrantWindow::intersection_lookahead);
    auto end = s.window.junction_end(issued, nodes, limit, limit + 1 == nodes.size(), stop);
    if (!end) {
        const auto edges = Path(path.edges).subspan(at, limit);
        end = s.window.limit(nodes.first(limit + 1), edges, r.request.to_boundary,
            [](auto) { return true; }, [&](auto i) {
                return (i + 1 == nodes.size() || !s.window.inside_corridor(nodes[i])) && stop(i);
            });
    }
    if (!*end) return 0;
    auto trial = path;
    trial.terminal_parking &= at + *end == path.edges.size();
    trial.edges.resize(at + *end);
    trial.nodes.resize(trial.edges.size() + 1);
    const auto safe = longest_safe_base(s.graph, s.router, s.fleet, s.held, fixed, trial, s.exits, can_stop);
    return safe ? safe->edges.size() - at : 0;
}

void inspect_blocker(const Review& r, const ProtectedRoute& path, const GateResult& gate, Option& option) {
    const auto peer = r.scene.held.find(gate.blocking_robot);
    option.blocker = gate.blocking_robot;
    if (peer == r.scene.held.end() || !r.request.observe) return;
    const auto& leader = peer->second;
    const auto state = r.request.observe(leader);
    if (!state.fresh || !state.moving_order || state.moving_order->map_version != path.version ||
        !state.confirmed_exit_edges || state.confirmed_exit_edges > leader.edges.size() - leader.reached)
        return;
    const auto tail = Path(path.nodes).subspan(r.base.edges.size());
    if (follows_at(path, gate.free_nodes, leader) &&
        !(leader.terminal_parking && std::ranges::contains(tail, leader.nodes.back()))) {
        // На боковом подъезде до слияния у роботов ещё нет общего проезда.
        auto i = gate.free_nodes, j = leader.reached;
        while (i > r.base.edges.size() && j && path.edges[i-1] == leader.edges[j-1]) {
            --i;
            --j;
        }
        if (i < gate.free_nodes) option.following_from = i;
    }
    option.release = release_time(r, path, leader, state);
}

Option inspect(const Review& r, const ProtectedRoute& path) {
    const auto& s = r.scene;
    // Здесь нужен первый физический конфликт. Точку остановки выбирает safe_prefix.
    const auto gate = FixedRouteGate{}.plan_extension(s.graph, s.fleet, r.held, path,
                                                       [](auto) { return true; });
    Option option;
    if (gate.free_nodes) {
        option.clear = gate.free_nodes - r.base.nodes.size();
        inspect_blocker(r, path, gate, option);
    } else if (gate.granted) {
        option.clear = path.edges.size() - r.base.edges.size();
        option.release = 0;
    }
    option.stop = safe_prefix(r, path, option.clear, option.following_from);
    return option;
}

std::optional<RouteScore> score(const Review& r, const TailCost& cost, const Option& option,
                                Path edges, std::size_t approach) {
    if (!option.release) return {};
    // Пока робот едет к остановке, ведущий тоже движется.
    const auto left = std::max<Time>(0, *option.release - r.request.to_boundary);
    const auto drive = r.scene.window.remaining_time(edges.first(approach), {0, 1.});
    const auto wait = std::max<Time>(0, left - drive);
    if (wait >= kForever - cost.drive - cost.penalty) return {};
    return RouteScore{.finish=cost.drive + wait, .wait=wait, .penalty=cost.penalty,
                      .drive=cost.drive, .usable=true};
}

// Обратные рёбра входят во время движения. Их цена служит порогом смены пути.
bool return_pays_off(const Review& r, const routing::Route& via, const RouteScore& old,
                     const RouteScore& next) {
    const auto nodes = Path(r.request.plan.nodes).subspan(r.base.edges.size());
    const auto back = extra_return_edges(r.base, nodes, via);
    if (back.empty()) return true;
    const auto gain = old.finish + old.penalty - (next.finish + next.penalty);
    return gain > std::min(r.scene.router.path_seconds(back) * 1000., double(DetourTiming::max_exit_wait));
}

} // namespace inspection

namespace {
using inspection::Review;
using inspection::Option;

void compare_shortcut(const Review& r, const routing::Route& via, const TailCost& cost,
                      const Option& current, RouteContinuation& out) {
    const auto& [s, q, base, held] = r;
    const auto original = Path(q.plan.edges).subspan(base.edges.size());
    const std::size_t common = std::ranges::mismatch(original, via.edges).in1 - original.begin();
    auto other = base;
    other.terminal_parking = q.plan.terminal_parking;
    other.edges.insert(other.edges.end(), via.edges.begin(), via.edges.end());
    other.nodes.insert(other.nodes.end(), via.nodes.begin() + 1, via.nodes.end());
    const auto alternative = inspect(r, other);
    const auto shared = current.stop <= common ? current.stop :
        safe_prefix(r, q.plan, common, current.following_from);
    const bool blocked = alternative.clear < via.edges.size();
    out.scores[1] = score(r, cost, alternative, via.edges, shared);
    // Срок идёт и во время подъезда. Вычитаем поездку только из оценки простоя.
    if (blocked && out.scores[1] && *alternative.release > q.wait_left)
        out.scores[1]->usable = false;
    if (!out.scores[1] || select_route_score(out.scores) != 1) return;
    if (out.scores[0] && !return_pays_off(r, via, *out.scores[0], *out.scores[1])) return;

    // На ходу сохраняем выданный поворот. До подтверждения можно продлить
    // только одинаковые направленные рёбра обоих продолжений.
    if (shared) {
        out.action = Action::Approach;
        out.edges = shared;
    } else {
        if (s.window.is_junction(base.nodes.back()) || !s.can_stop(q.plan, base.edges.size(), {})) return;
        out.action = blocked ? Action::WaitForExit : Action::WaitForBoundary;
        out.edges = 0;
    }
    if (blocked) out.waiting_for = alternative.blocker;
    out.shortcut = via;
}
} // namespace

const std::optional<routing::Route>& ShortcutSearch::find(
    routing::Router& router, std::uint32_t from, std::uint32_t goal) {
    const Key key{router.network_id(), from, goal};
    if (key_ != key) {
        path_ = router.route(from, std::span(&goal, 1), {}, RouteAlternatives::limit);
        other_.reset();
        tried_other_ = false;
        key_ = key;
    }
    return path_;
}

const std::optional<routing::Route>& ShortcutSearch::other_exit(
    const Graph& graph, routing::Router& router, std::uint32_t from, std::uint32_t goal) {
    const auto& direct = find(router, from, goal);
    if (!tried_other_ && direct && direct->nodes.size() > 1) {
        // Исключаем только первый поворот. Дальше пути могут снова соединиться.
        const auto first = direct->nodes[1];
        other_ = router.route(from, std::span(&goal, 1), [&](auto edge, auto to) {
            return graph.edges[edge].from != from || to != first;
        }, RouteAlternatives::limit);
        tried_other_ = true;
    }
    return other_;
}

RouteContinuation review_continuation(const RouteScene& scene, const ContinuationRequest& request,
                                      ShortcutSearch* search) {
    ShortcutSearch local;
    auto& geometry = search ? *search : local;
    // На границе сравниваем группу один раз. На ходу сохраняем поворот из base.
    if (request.tail == Tail::Confirmed) return review_passage(scene, request, geometry);
    const auto& plan = request.plan;
    const auto it = scene.held.find(plan.robot);
    if (it == scene.held.end()) return {};
    std::vector<ProtectedRoute> held;
    for (const auto& [id, route] : scene.held)
        if (route.map == scene.graph.map_id) held.push_back(route);
    const Review r{scene, request, it->second, held};
    if (!valid_request(r)) return {};

    const auto at = r.base.edges.size();
    const auto nodes = Path(plan.nodes).subspan(at);
    const auto edges = Path(plan.edges).subspan(at);
    const auto cost = tail_cost(scene.graph, scene.window, nodes, edges);
    if (!cost) return {};
    const auto current = inspect(r, plan);
    RouteContinuation out;
    out.edges = current.stop;
    const bool follows = current.following_from && at + out.edges > *current.following_from;
    out.action = !out.edges ? Action::WaitForExit : follows ? Action::Follow : Action::Continue;
    out.scores[0] = score(r, *cost, current, edges, current.stop);
    if (request.tail == Tail::Locked) return out;

    // Одна ограниченная попытка поиска от конца base до прежней цели шага.
    const auto& via = geometry.find(scene.router, nodes.front(), nodes.back());
    if (!via || std::ranges::equal(edges, via->edges)) return out;
    const auto shorter = tail_cost(scene.graph, scene.window, via->nodes, via->edges);
    if (shorter && shorter->drive + shorter->penalty < cost->drive + cost->penalty)
        compare_shortcut(r, *via, *shorter, current, out);
    return out;
}
} // namespace traffic
