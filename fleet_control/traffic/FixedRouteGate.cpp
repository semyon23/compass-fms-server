#include "FixedRouteGate.hpp"
#include "traffic/ClearBeforeDetour.hpp"
#include "traffic/GroupDetour.hpp"
#include "traffic/PointPassage.hpp"
#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <format>
#include <limits>
#include <set>
#include <stdexcept>
#include <string_view>

namespace traffic {

namespace {

struct TimedChoice {
    routing::Route route;
    std::chrono::milliseconds max_wait;
};

std::optional<TimedChoice> timed_detour(
    const Graph& graph, std::span<const TrafficOccupant> occupants,
    const std::map<std::string, const ProtectedRoute*>& held,
    const std::map<std::string, RobotId>& ids, RobotId robot,
    const routing::Route& available, const DetourTiming& timing) {
    std::vector<ForecastBase> bases;
    bases.reserve(ids.size());
    bool has_progress = false;
    for (const auto& [owner, route] : held) {
        const auto id = ids.at(owner);
        if (id == robot) continue;
        const auto progress = timing.observe(*route).progress;
        has_progress |= progress.has_value();
        bases.push_back({id, std::span(route->nodes).subspan(route->reached),
                        std::span(route->edges).subspan(route->reached), progress});
    }
    if (!has_progress) return std::nullopt;

    // Места стоящих роботов уже проверены при построении BaseGuard.
    // reserve сохраняет адреса одиночных узлов до конца поиска.
    std::vector<std::uint32_t> parked;
    parked.reserve(occupants.size());
    for (const auto& o : occupants) {
        if (o.map != graph.map_id || held.contains(o.robot)) continue;
        parked.push_back(graph.node_index.at(o.node));
        bases.push_back({ids.at(o.robot), std::span(&parked.back(), 1), {}, std::nullopt});
    }
    const auto table = timing.planner.forecast.build(DetourTiming::now, bases, timing.limits);
    if (!table) return std::nullopt;

    // Дольше уже свободного объезда ждать нет смысла. Ограничиваем
    // горизонт и число раскрытий на один вызов SIPP.
    const auto horizon = static_cast<Time>(std::min(120'000.0, std::ceil(available.seconds * 1'000.0)));
    auto result = timing.planner.sipp.search(*table, {
        .robot = robot, .from = available.nodes.front(), .goals = {available.nodes.back()},
        .start_time = DetourTiming::now, .latest_arrival = DetourTiming::now + horizon,
        .max_expansions = 4'000
    });
    if (result.status != SippStatus::Found) return std::nullopt;

    routing::Route route;
    route.nodes.reserve(result.visits.size());
    for (const auto& visit : result.visits) route.nodes.push_back(visit.node);
    route.edges = std::move(result.edges);
    route.seconds = (result.visits.back().arrival - DetourTiming::now) / 1'000.0;
    Time driving = 0;
    for (std::size_t i = 0; i < route.edges.size(); ++i)
        driving += result.visits[i + 1].arrival - result.visits[i].departure;
    return TimedChoice{std::move(route), std::chrono::milliseconds(horizon - driving)};
}

std::optional<Time> confirmed_exit_time(const ProtectedRoute& owner, const ResourceMap& resources,
                                        std::uint32_t blocked_edge, std::uint32_t blocked_node,
                                        const GrantWindow& window, std::size_t confirmed, Time time_left,
                                        bool awaiting_arrival, const ForecastProgress* progress = nullptr) {
    if (!confirmed) return std::nullopt;

    const auto nodes = std::span(owner.nodes).subspan(owner.reached);
    const auto edges = std::span(owner.edges).subspan(owner.reached);
    const auto lane = resources.lane_resource(blocked_edge);
    std::size_t leave_after = 0;
    // Учитываем последнее удержание, в том числе встречное ребро той же дороги.
    // Если заблокированный узел последний в base, выезд ещё не подтверждён.
    for (std::size_t i = 0; i < nodes.size(); ++i) {
        if (nodes[i] == blocked_node || (i < edges.size() && resources.lane_resource(edges[i]) == lane))
            leave_after = i + 1;
    }
    if (!leave_after || leave_after > confirmed || leave_after > edges.size()) return std::nullopt;

    const auto duration = awaiting_arrival ? Time{0} :
        window.remaining_time(edges.first(leave_after), progress ? *progress : ForecastProgress{0, 1.0});
    if (duration > time_left - DetourTiming::limits.release_margin) return std::nullopt;
    return duration + DetourTiming::limits.release_margin;
}

// В ключе «миссия/попытка/sN» может измениться только номер шага.
bool next_step(std::string_view previous, std::string_view current) {
    const auto pos = previous.rfind("/s");
    if (pos == std::string_view::npos || !current.starts_with(previous.substr(0, pos + 2))) return false;
    const auto number = previous.substr(pos + 2);
    std::size_t step{};
    const auto [end, ec] = std::from_chars(number.data(), number.data() + number.size(), step);
    return ec == std::errc{} && end == number.data() + number.size() &&
        step < std::numeric_limits<std::size_t>::max() && current.substr(pos + 2) == std::to_string(step + 1);
}

// Проверяем разворот до замены horizon. stop — последняя свободная
// точка прямого пути. Если она совпала с текущей, ехать пока нельзя.
std::optional<GateResult> review_fork_return(
    const Graph& graph, std::span<const TrafficOccupant> fleet, std::span<const ProtectedRoute> held,
    const ProtectedRoute& path, const ProtectedRoute& owner, std::size_t stop, double extra_ms,
    const DetourTiming& timing, const FixedRouteGate::CanWait& can_wait, const std::string& reason) {
    using namespace std::chrono;
    const auto* wait = timing.waiting;
    const bool approach = stop > path.reached;
    const bool repeat = wait && wait->fork_exit;
    if (!timing.branch || !timing.branch->stop || !timing.observe || !timing.ready_opposing ||
        !std::isfinite(extra_ms) || extra_ms <= DetourTiming::limits.release_margin) return {};
    if (approach) {
        if (wait) return {};
    } else {
        // Новый выезд или пройденный узел. Повтор State не даёт нового срока.
        if (!wait || !wait->confirmed_exit || wait->route_key != path.key || wait->blocker != owner.robot ||
            wait->queue || !wait->continuation_deadline || timing.tick >= wait->until) return {};
        const bool same = owner.key == wait->blocker_key;
        // После принятия команды ключ уже новый. Проверяем движение на этом же шаге.
        if (wait->review && (!wait->review->awaiting_step_start || timing.tick >= wait->review->until)) return {};
        if (repeat || wait->review) {
            if (!same || owner.reached < wait->blocker_reached) return {};
        } else if (same ? owner.reached <= wait->blocker_reached : !next_step(wait->blocker_key, owner.key)) return {};
    }

    const auto state = timing.observe(owner);
    if (!state.moving_order || state.moving_order->map_version != graph.version ||
        (!repeat && !state.fresh) || (repeat && (!wait->blocker_order ||
            state.moving_order->revision < wait->blocker_order->revision))) return {};

    // До последнего конфликта габаритов учитываем только подтверждённую base.
    const auto tail = std::span(path.nodes).subspan(path.reached);
    const auto ahead = std::span(owner.nodes).subspan(owner.reached);
    const auto clear = DepartureGeometry{graph, fleet}.clear_after(owner.robot, ahead, path.robot, tail);
    if (!clear || !*clear || *clear > state.confirmed_exit_edges) return {};
    const auto& window = timing.planner.grant_window;
    const auto leave = window.remaining_time(std::span(owner.edges).subspan(owner.reached, *clear), {0, 1.0});
    const auto count = stop - path.reached;
    const auto drive = window.remaining_time(std::span(path.edges).subspan(path.reached, count), {0, 1.0});
    if (leave >= kForever - passage_margin || drive == kForever) return {};

    // Роботы движутся одновременно. Обратные рёбра уже входят в цену объезда.
    const auto delay = std::max<Time>(0, leave + passage_margin - drive);
    if (delay > DetourTiming::max_exit_wait) return {};
    const auto cost = delay + DetourTiming::limits.release_margin;
    if (extra_ms <= cost) return {};
    const auto until = timing.tick + milliseconds(delay);
    if (!approach && !repeat && (until <= wait->until || until > *wait->continuation_deadline ||
        extra_ms <= static_cast<double>(timing.branch->waited_ms) + cost)) return {};

    // Проверяем остальные резервы на копии. Реальный участок остаётся занят.
    const auto safe = [&](auto i) { return can_wait(tail[i]) && timing.branch->stop(tail[i]); };
    if (timing.ready_opposing(tail)) return {};
    if (approach) {
        // Засчитываем время лишь до доступного выхода с этой развилки.
        if (window.junction_end(tail.first(1), tail, count, false, safe) != count) return {};
    } else if (!safe(0)) return {};
    if (!clear_after_exit(graph, fleet, held, path, owner)) return {};
    if (approach)
        return GateResult{.granted = true, .reason = reason + " (approach before return)",
            .released_nodes = stop + 1, .blocking_robot = owner.robot,
            .free_nodes = stop + 1, .block = GateResult::Block::Node};

    auto next = *wait;
    next.blocker_key = owner.key;
    next.blocker_reached = owner.reached;
    next.blocker_order = state.moving_order;
    next.review.reset();
    next.timed_path.clear();
    if (!repeat) next.until = until;
    next.fork_exit = true;
    next.reason = reason + " (confirmed exit before return)";
    return GateResult{false, next.reason, stop + 1, {}, std::move(next), owner.robot};
}

// Робот подтвердил P. До выдачи P → X → B можно выбрать другой выход из X.
// release возвращает 0 для свободного ребра и nullopt для неизвестного срока.
template<class Release>
GateResult compare_branches(const Graph& graph, routing::Router& router, const GrantWindow& window,
    const ProtectedRoute& wanted, const DetourTiming& timing, const FixedRouteGate::CanWait& can_wait,
    BaseGuard& guard, RobotId robot, GateResult direct, Release release) {
    const auto at = wanted.reached;
    const auto nodes = std::span(wanted.nodes).subspan(at);
    const auto edges = std::span(wanted.edges).subspan(at);
    const auto blocked = direct.free_nodes - at;
    if (blocked < 3 || blocked > GrantWindow::intersection_lookahead ||
        window.is_junction(nodes[0]) || !window.is_junction(nodes[1]) ||
        timing.ready_opposing(nodes)) return direct;

    // Учитываем только эту развилку и текущий шаг. Из тупика можно
    // стартовать, но возврат через X уже входит в выбранный манёвр.
    const auto fork = nodes[1];
    if (nodes[2] == nodes[0] ||
        std::ranges::contains(std::span(wanted.nodes).first(at), fork) ||
        std::ranges::contains(nodes.subspan(2), fork)) return direct;

    // Учитываем время подъезда только до пригодной остановки перед занятым местом.
    const auto safe = [&](auto node) { return can_wait(node) && timing.branch->stop(node); };
    const auto approach = [&](auto path, auto lanes, std::size_t clear, Time leave) {
        const auto stop = [&](auto i) { return !window.is_junction(path[i]) && safe(path[i]); };
        const auto exit = window.junction_end(nodes.first(1), path, clear, false, stop).value_or(0);
        if (exit < 2) return std::pair{std::size_t{0}, kForever};
        // За первой разрешённой остановкой возможна новая очередь.
        const auto drive = window.remaining_time(lanes.first(exit), {0, 1.0});
        return std::pair{exit, std::max<Time>(0, leave - drive)};
    };
    const auto leave = release(edges[blocked - 1], nodes[blocked], {});
    if (!leave) return direct;
    const auto [exit, wait] = approach(nodes, edges, blocked - 1, *leave);
    constexpr auto margin = DetourTiming::limits.release_margin;
    if (!exit || wait <= margin) return direct;

    // Ищем независимую ветку. Повторный въезд в base того же лидера
    // за развилкой оставит нас в той же очереди.
    auto other = router.route(nodes.front(), nodes.last(1), [&](auto edge, auto to) {
        const auto from = graph.edges[edge].from;
        if (from == nodes.front()) return edge == edges.front();
        if (to == nodes.front() || (from == nodes[1] && to == nodes[2])) return false;
        const auto until = release(edge, to, direct.blocking_robot);
        return until && (from != nodes[1] || !*until);
    }, 4'000);
    if (!other || other->edges.size() < 3 || timing.ready_opposing(other->nodes)) return direct;

    // Оценка выезда не освобождает ресурс. В base пойдёт только свободный выход.
    auto clear = other->edges.size();
    Time ready = 0;
    for (std::size_t i = 0; i < other->edges.size(); ++i) {
        const auto until = release(other->edges[i], other->nodes[i + 1], direct.blocking_robot);
        if (!until) return direct;
        if (!*until) continue;
        clear = std::min(clear, i);
        ready = std::max(ready, *until);
    }
    if (clear < 2 || clear >= GrantWindow::intersection_lookahead) return direct;
    const auto [end, delay] = approach(std::span(other->nodes), std::span(other->edges), clear, ready);
    if (!end) return direct;
    // Если обе ветки надолго закрыты, оставляем развилку свободной.
    // GrantWait отсчитывает один срок на позицию, включая повторные State.
    constexpr auto limit = DetourTiming::max_exit_wait;
    if (std::min(wait, delay) > limit && timing.branch->waited_ms < limit && safe(nodes[0])) {
        direct.review_at_fork = true;
        return direct;
    }
    if (other->seconds + (delay + margin) / 1000.0 >= router.path_seconds(edges) + wait / 1000.0 ||
        guard.extend(robot, 1, std::span(other->nodes).first(end + 1), std::span(other->edges).first(end)))
        return direct;
    return {.granted = true,
            .reason = std::format("branch via {} (wait {} vs {} ms)", graph.nodes[other->nodes[2]].id, delay, wait),
            .released_nodes = at + 1 + end, .detour = std::move(other),
            .shorter_tail = true, .branch_change = true};
}

// Встречный должен стоять на границе своей base. Проверяем каждое ребро
// до выхода, включая конечную точку. Проверка не создаёт резервов.
bool independent_exits(const Graph& graph, const OpposingQueue& queue,
                       const std::map<std::string, const ProtectedRoute*>& held,
                       const BaseGuard& guard, const PointPassage& geometry) {
    const auto& resources = guard.resources();
    for (const auto& [robot, path] : queue.members) {
        const auto it = held.find(robot);
        if (it == held.end() || it->second->key != path.key ||
            it->second->reached != path.reached || it->second->edges.size() != path.reached) return false;
        auto from = it->second->nodes.back();
        for (auto e : path.edges) {
            const auto& link = graph.edges.at(e);
            if (link.from != from || guard.owner(resources.lane_resource(e)) ||
                guard.owner(resources.node_resource(link.to)) ||
                !geometry.clear(robot, e, link.to)) return false;
            from = link.to;
        }
    }
    return true;
}

// Повторная оценка уже выбранного ожидания. Давность State влияет только
// на выбор между ожиданием и разворотом, но не освобождает ни одного ребра.
bool exit_fits_from_state(const ProtectedRoute& owner, const ResourceMap& resources,
                          std::uint32_t edge, std::uint32_t node, const GrantWindow& window,
                          const DetourObservation& state, Time left) {
    if (!state.fresh || !state.progress) return false;
    const auto& p = *state.progress;
    if (p.observed_at < 0 || p.observed_at > DetourTiming::now ||
        p.confirmed_edges != state.confirmed_exit_edges) return false;

    const auto exit = confirmed_exit_time(owner, resources, edge, node, window,
                                          p.confirmed_edges, kForever, false, &p);
    if (!exit) return false;

    // Учитываем время от снимка только в пределах первого ребра.
    // Следующие рёбра и запас на подтверждение считаем целиком.
    const auto first = std::span(owner.edges).subspan(owner.reached, 1);
    const auto age = DetourTiming::now - p.observed_at;
    return *exit - std::min(age, window.remaining_time(first, p)) <= left;
}

// До выдачи проезда через развилку ещё можно сменить ветку без разворота.
// Встречный едет от места слияния навстречу нам и уходит в сторону.
std::optional<routing::Approach> before_last_fork(
    routing::Router& router, const GrantWindow& window, const ProtectedRoute& wanted,
    std::size_t blocked, const ProtectedRoute& owner, const DetourTiming& timing,
    const routing::Router::AllowEdge& free, const FixedRouteGate::CanWait& can_wait) {
    const auto path = std::span(wanted.nodes).subspan(wanted.reached);
    const auto edges = std::span(wanted.edges).subspan(wanted.reached);
    const auto entry = blocked - wanted.reached;
    if (entry < 3 || entry > GrantWindow::intersection_lookahead || !window.is_junction(path[1]))
        return std::nullopt;
    // Если до занятого места есть ещё развилка, решим на следующей выдаче.
    for (std::size_t i = 2; i < entry; ++i)
        if (window.is_junction(path[i])) return std::nullopt;

    const auto peer = std::span(owner.nodes).subspan(owner.reached);
    const auto at = std::ranges::find(peer, path[entry]);
    const auto shared = static_cast<std::size_t>(at - peer.begin());
    const auto join = entry + shared;
    if (!shared || shared + 1 >= peer.size() || join >= path.size() ||
        peer[shared + 1] == path[entry - 1]) return std::nullopt;
    for (std::size_t i = 0; i <= shared; ++i)
        if (path[entry + i] != peer[shared - i]) return std::nullopt;

    const auto state = timing.observe(owner);
    if (!state.moving_order || state.moving_order->map_version != owner.version ||
        state.confirmed_exit_edges <= shared) return std::nullopt;
    // Первое ребро встречный мог уже почти пройти. Считаем только оставшиеся
    // полные рёбра до выхода. Оценка влияет на выбор пути, но не снимает резерв.
    const auto leave = window.remaining_time(
        std::span(owner.edges).subspan(owner.reached + 1, shared), {0, 1.0});
    const auto arrive = router.path_seconds(edges.first(entry - 1)) * 1'000.0;
    const auto budget = leave - arrive - DetourTiming::limits.release_margin;
    if (budget <= 0) return std::nullopt;

    // Только точку слияния можно оставить занятой. Она попадёт строго в horizon.
    auto branch = router.route(path[1], path.subspan(join, 1), [&](auto edge, auto to) {
        return to != path.front() && to != path[2] &&
               (to == path[join] || free(edge, to));
    }, 4'000);
    if (!branch || branch->edges.size() < 2 ||
        (branch->seconds - router.path_seconds(edges.subspan(1, join - 1))) * 1'000.0 >= budget)
        return std::nullopt;

    // До слияния выдать можно только свободный выход за развилкой.
    branch->nodes.insert(branch->nodes.begin(), path.front());
    branch->edges.insert(branch->edges.begin(), edges.front());
    const auto end = window.junction_end(path.first(1), branch->nodes, branch->edges.size() - 1,
        false, [&](auto i) { return can_wait(branch->nodes[i]); });
    if (!end || !*end) return std::nullopt;
    branch->nodes.insert(branch->nodes.end(), path.begin() + join + 1, path.end());
    branch->edges.insert(branch->edges.end(), edges.begin() + join, edges.end());
    branch->seconds = router.path_seconds(branch->edges);
    return routing::Approach{std::move(*branch), *end};
}

// Перед слиянием робот уже доехал до места ожидания. Проверяем по текущей
// base соседа, что он едет в ту же сторону и ему выдан отдельный выезд.
bool clearing_shared_lane(const ProtectedRoute& wanted, std::size_t blocked,
                          const ProtectedRoute& lead) {
    const auto path = std::span(wanted.nodes).subspan(wanted.reached);
    const auto base = std::span(lead.nodes).subspan(lead.reached);
    const auto ahead = base.first(std::min(base.size(), GrantWindow::intersection_lookahead + 1));
    const auto at = blocked - wanted.reached;
    if (!at || at > GrantWindow::intersection_lookahead) return false;
    const auto hit = std::ranges::find(ahead, path[at]);
    if (hit == ahead.end()) return false;

    // У последнего общего узла попутное ребро уже позади. Пока узел
    // удерживается, учитываем и ребро, которым сосед в него приехал.
    const auto index = lead.reached + (hit - ahead.begin());
    const bool same_incoming = index && lead.nodes[index - 1] == path[at - 1];
    const auto [ours, theirs] = std::mismatch(path.begin() + at, path.end(), hit, ahead.end());
    if (!same_incoming && theirs == hit + 1) return false; // Совпал только узел.
    // Оба пути выходят из общей полосы. Сосед не возвращается на наш подъезд.
    return ours != path.end() && theirs != ahead.end() &&
        std::find(path.begin(), ours, *theirs) == ours;
}

bool can_wait_before_crossing(std::span<const std::uint32_t> path, std::size_t blocked,
                             const ProtectedRoute& owner, const FixedRouteGate::CanWait& can_wait,
                             const GrantWindow& window, const DetourTiming& timing) {
    const auto stop = path[blocked - 1];
    const auto crossing = path[blocked];
    if (!window.inside_corridor(stop) || window.inside_corridor(crossing)) return false;

    const auto remaining = std::span(owner.nodes).subspan(owner.reached);
    const auto at = std::ranges::find(remaining, crossing);
    // У владельца должен быть выдан выезд с перекрёстка в другую ветку.
    if (at == remaining.end() || at + 1 == remaining.end() || *(at + 1) == stop) return false;
    const auto exit_edge = static_cast<std::size_t>(at - remaining.begin());
    const auto observation = timing.observe(owner);
    if (!observation.fresh || !observation.progress || observation.progress->confirmed_edges <= exit_edge)
        return false;

    // В свободной части однополосного подхода учитываем заявки соседей
    // на все узлы до входа, включая ещё не разрешённые маршруты.
    for (auto i = blocked; i > 0 && window.inside_corridor(path[i - 1]); --i) {
        if (!can_wait(path[i - 1])) return false;
    }
    return true;
}

}  // namespace

const ProtectedRoute* FixedRouteGate::wait_before_detour(
    const ProtectedRoute& base, const ProtectedRoute& wanted, const routing::Route& via,
    std::size_t grant, std::span<const ProtectedRoute> held, const DetourTiming& timing,
    std::optional<DetourReview>& review, const CanWait& safe_here,
    std::optional<std::size_t> contested_edge) {
    const auto old = base.nodes.size();
    const auto end = std::min(via.edges.size(), GrantWindow::intersection_lookahead);
    if (old < 2 || base.reached != old - 1 || !grant || grant >= end ||
        via.nodes.size() != via.edges.size() + 1 || via.nodes.front() != base.nodes.back() ||
        base.key != wanted.key || base.map != wanted.map || base.robot != wanted.robot ||
        base.version != wanted.version || wanted.nodes.size() <= old ||
        wanted.nodes[old - 1] != via.nodes.front() || via.nodes.back() != wanted.nodes.back() ||
        via.nodes[1] == wanted.nodes[old] || timing.transit_clearance ||
        (timing.waiting && !contested_edge)) return nullptr;

    // Учитываем только выданные участки на этой карте, включая только что выбранного лидера.
    const auto owner = [&](auto node) -> const ProtectedRoute* {
        for (const auto& peer : held)
            if (peer.robot != base.robot && peer.map == base.map && peer.version == base.version &&
                peer.reached < peer.nodes.size() &&
                std::ranges::contains(std::span(peer.nodes).subspan(peer.reached), node)) return &peer;
        return nullptr;
    };
    const auto* leaving = owner(wanted.nodes[old]);
    if (!leaving) return nullptr;
    const bool same = review && review->route == base.key && review->reached == base.reached;
    if (same && (review->owner != leaving->key || review->robot != leaving->robot ||
                 review->order.map_version != base.version ||
                 timing.tick >= review->until)) return nullptr;

    // У физического препятствия на объезде остаётся прежняя проверка.
    auto i = grant + 1;
    const ProtectedRoute* ahead = nullptr;
    while (i <= end && !(ahead = owner(via.nodes[i]))) ++i;
    const auto& window = timing.planner.grant_window;
    const auto direct = std::span(wanted.nodes).subspan(old);
    const bool contested = !ahead && contested_edge && *contested_edge > grant &&
        *contested_edge < end && via.nodes[1] == base.nodes[old - 2];
    if (contested) {
        // Заявка в horizon не занимает дорогу. Она влияет только на дорогой
        // разворот, если на исходном пути нет того же спорного участка.
        i = *contested_edge;
        if (wanted.edges.size() + 1 != wanted.nodes.size() ||
            std::ranges::contains(direct, via.nodes[i]) ||
            std::ranges::contains(std::span(leaving->nodes).subspan(leaving->reached), base.nodes.back()))
            return nullptr;
        const auto straight = window.remaining_time(std::span(wanted.edges).subspan(old - 1), {0, 1.0});
        const auto around = window.remaining_time(via.edges, {0, 1.0});
        if (around == kForever || around - straight <= DetourTiming::max_exit_wait) return nullptr;
        // Не подменяем чужое ожидание, очередь или уже истёкший срок.
        const auto* wait = timing.waiting;
        if (wait && (!wait->confirmed_exit || wait->queue || wait->review ||
            wait->route_key != base.key || wait->blocker != leaving->robot ||
            wait->blocker_key != leaving->key || wait->blocker_reached > leaving->reached ||
            (wait->blocker_order && wait->blocker_order->map_version != base.version) ||
            wait->until <= timing.tick)) return nullptr;
    } else if (timing.waiting || !ahead || ahead == leaving || std::ranges::contains(direct, via.nodes[i])) {
        return nullptr;
    }

    // Считаем до последнего посещения узла в подтверждённой части заказа.
    const auto exit_time = [&](const ProtectedRoute& peer, auto node, const DetourObservation& state) -> Time {
        const auto nodes = std::span(peer.nodes).subspan(peer.reached);
        const auto last = std::find(nodes.rbegin(), nodes.rend(), node);
        const auto count = static_cast<std::size_t>(last.base() - nodes.begin());
        if (!count || count >= nodes.size() || peer.edges.size() + 1 != peer.nodes.size()) return kForever;
        if (!state.moving_order || state.moving_order->map_version != base.version ||
            state.confirmed_exit_edges < count) return kForever;
        const auto edges = std::span(peer.edges).subspan(peer.reached, count);
        // Без свежей позиции считаем всё ребро от подтверждённого узла.
        if (contested && !state.fresh) return window.remaining_time(edges, {0, 1.0});
        return window.remaining_time(edges, state.progress.value_or(ForecastProgress{0, 1.0}));
    };
    // До последней точки, где ещё можно остаться перед встречным участком.
    const auto drive = window.remaining_time(std::span(via.edges).first(i - 1), {0, 1.0});
    const auto state = timing.observe(*leaving);
    if (!same && (!state.moving_order || (!contested && !state.fresh))) return nullptr;
    if (contested && state.moving_order &&
        ((same && state.moving_order->revision < review->order.revision) ||
         (timing.waiting && timing.waiting->blocker_order &&
          state.moving_order->revision < timing.waiting->blocker_order->revision))) return nullptr;
    // У выхода driving уже false. Пока последний резерв на месте, сохраняем
    // только прежнее ожидание. Само прибытие не даёт разрешения ехать.
    const bool arriving = same && !state.moving_order && state.arrival && state.arrival->order == review->order &&
        state.confirmed_exit_edges == 1 && leaving->reached + 2 == leaving->nodes.size() &&
        leaving->edges.size() + 1 == leaving->nodes.size() && leaving->nodes.back() != wanted.nodes[old];
    const auto exit = arriving ? Time{0} : exit_time(*leaving, wanted.nodes[old], state);
    const auto limit = contested ? GroupTurn::max_wait : DetourTiming::max_exit_wait;
    if (exit > limit - DetourTiming::limits.release_margin ||
        exit + DetourTiming::limits.release_margin >= drive ||
        (ahead && exit_time(*ahead, via.nodes[i], timing.observe(*ahead)) <= drive) ||
        !safe_here(base.nodes.back())) return nullptr;

    // Повторный State или продление чужой base не дают нового срока.
    if (!same) {
        auto until = timing.tick + std::chrono::milliseconds(exit + DetourTiming::limits.release_margin);
        if (timing.waiting) until = std::min(until, timing.waiting->until);
        review = DetourReview{base.key, leaving->key, base.reached, until, leaving->robot, *state.moving_order};
    } else if (state.moving_order) {
        review->order = *state.moving_order;
    }
    return leaving;
}

bool FixedRouteGate::review_departure_loop(
    const GrantWindow& window, const ProtectedRoute& base, const ProtectedRoute& wanted,
    const GateResult& choice, std::size_t grant, const std::function<bool(std::size_t)>& safe_stop) {
    // Удаление петли оставит подмножество уже проверенных рёбер одного шага.
    // При неполной проверке пути до цели сохраняем обычную выдачу.
    const auto old = base.nodes.size();
    if (grant < 2 || !choice.granted || choice.detour || choice.wait || choice.first_approach ||
        choice.released_nodes != wanted.nodes.size() || wanted.nodes.size() != wanted.edges.size() + 1 ||
        old < 2 || old > wanted.nodes.size() || wanted.nodes[old - 1] != base.nodes.back()) return false;

    // P → X → ... → карман → ... → X → Q. Поворот после X ещё не выдан.
    const auto path = std::span(wanted.nodes).subspan(old - 1);
    if (path.size() < 5 || window.is_junction(path[0]) || !window.is_junction(path[1])) return false;
    const auto back = std::ranges::find(path.subspan(2), path[1]);
    if (back == path.end() || back + 1 == path.end()) return false;
    const auto exit = static_cast<std::size_t>(back - path.begin()) + 1;
    const auto loop = path.subspan(1, exit - 1);
    if (loop.size() < 3 || !std::equal(loop.begin(), loop.end(), loop.rbegin()) ||
        path[exit] == path[0] || path[exit] == path[2] || window.is_junction(path[exit])) return false;

    // Ждать можно в P, а пересечь X после пересчёта можно только с выходом в Q.
    const auto extra = std::span(wanted.edges).subspan(old, loop.size() - 1);
    return window.remaining_time(extra, {0, 1.0}) > DetourTiming::limits.release_margin &&
           safe_stop(0) && safe_stop(exit);
}

std::optional<GateResult> FixedRouteGate::common_approach(
    const GrantWindow& window, const ProtectedRoute& base, const ProtectedRoute& wanted,
    const GateResult& choice, const std::function<bool(std::size_t)>& opposing,
    const std::function<bool(std::size_t)>& safe_stop) {
    const auto old = base.nodes.size();
    if (!choice.granted || !choice.detour || choice.wait || choice.first_approach ||
        !old || base.reached != old - 1 || choice.released_nodes <= old ||
        wanted.nodes.size() != wanted.edges.size() + 1 || wanted.nodes.size() <= old ||
        wanted.nodes[old - 1] != base.nodes.back()) return std::nullopt;

    const auto& via = *choice.detour;
    const auto nodes = std::span(wanted.nodes).subspan(old - 1);
    const auto edges = std::span(wanted.edges).subspan(old - 1);
    if (via.nodes.size() != via.edges.size() + 1 || via.nodes.front() != nodes.front() ||
        via.nodes.back() != nodes.back()) return std::nullopt;

    // Учитываем только физически проверенную часть объезда. Даже у двух
    // одинаковых узлов на карте могут быть разные направленные рёбра.
    const auto limit = std::min({choice.released_nodes - old, edges.size(), via.edges.size(),
                                 GrantWindow::intersection_lookahead});
    std::size_t common = 0;
    while (common < limit && edges[common] == via.edges[common] &&
           nodes[common + 1] == via.nodes[common + 1] && !opposing(common)) ++common;
    if (common < 2) return std::nullopt;

    // Оставляем хотя бы одно общее ребро для выезда. На развилке не ждём.
    const auto stop = window.junction_end(std::span(base.nodes).last(1), nodes,
                                          common - 1, false, safe_stop);
    if (!stop || !*stop) return std::nullopt;
    return GateResult{.granted = true, .released_nodes = old + *stop};
}

std::size_t FixedRouteGate::following_approach(
    const GateResult& denied, const ProtectedRoute& wanted, const ProtectedRoute& current,
    std::span<const ProtectedRoute> routes, const GrantWindow& window,
    const std::function<bool(std::size_t)>& can_stop) {
    const auto issued = current.nodes.size();
    const auto clear = denied.free_nodes;
    if (denied.granted || denied.wait || !issued || current.reached != issued - 1 ||
        clear <= issued || clear >= wanted.nodes.size()) return 0;

    // Состояние ведущего подтвердило проезд одного общего ребра.
    // Префикс перед ним уже проверен по всем жёстким резервам.
    const auto leader = std::ranges::find(routes, denied.blocking_robot, &ProtectedRoute::robot);
    if (leader == routes.end() || leader->map != wanted.map || leader->version != wanted.version ||
        !leader->reached || leader->reached >= leader->nodes.size() ||
        leader->nodes[leader->reached] != wanted.nodes[clear] ||
        leader->nodes[leader->reached - 1] != wanted.nodes[clear - 1]) return 0;

    const auto anchor = issued - 1;
    const auto path = std::span(wanted.nodes).subspan(anchor);
    if (leader->terminal_parking && std::ranges::find(path, leader->nodes.back()) != path.end()) return 0;

    const auto edges = std::min(clear - issued, GrantWindow::intersection_lookahead);
    if (issued == 1) {
        if (const auto end = window.approach_end(path))
            return GrantWindow::last_usable_stop(std::min(*end, edges), can_stop);
    }
    const auto nodes = path.first(edges + 1);
    const auto approach = std::span(wanted.edges).subspan(anchor, edges);
    return window.limit(nodes, approach, 0, [](auto) { return true; }, [&](std::size_t index) {
        return !window.inside_corridor(nodes[index]) && can_stop(anchor + index);
    });
}

bool FixedRouteGate::detour_approach_clear(
    const Graph& graph, std::span<const TrafficOccupant> occupants,
    std::span<const ProtectedRoute> routes, const ProtectedRoute& current,
    const routing::Route& detour, std::size_t edges, const CanWait& can_wait) const {
    if (!edges || edges >= detour.edges.size() || detour.nodes.size() != detour.edges.size() + 1 ||
        current.nodes.empty() || current.reached != current.nodes.size() - 1 ||
        current.nodes.back() != detour.nodes.front()) return false;

    // В проверку входят сохранённая base и только рёбра до новой остановки.
    auto wanted = current;
    wanted.nodes.insert(wanted.nodes.end(), detour.nodes.begin() + 1, detour.nodes.begin() + edges + 1);
    wanted.edges.insert(wanted.edges.end(), detour.edges.begin(), detour.edges.begin() + edges);
    return check(graph, occupants, routes, wanted).granted && can_wait(wanted.nodes.back());
}

GateResult FixedRouteGate::check(
    const Graph& graph,
    std::span<const TrafficOccupant> occupants,
    std::span<const ProtectedRoute> routes,
    const ProtectedRoute& wanted) const {

    return check(graph, occupants, routes, wanted,
                 RecoveryBounds{graph.map_id, graph.version, true, {}});
}

GateResult FixedRouteGate::check(
    const Graph& graph,
    std::span<const TrafficOccupant> occupants,
    std::span<const ProtectedRoute> routes,
    const ProtectedRoute& wanted,
    const RecoveryBounds& recovery) const {
    return check_impl(graph, occupants, routes, wanted, recovery, nullptr);
}

GateResult FixedRouteGate::plan_extension(
    const Graph& graph,
    std::span<const TrafficOccupant> occupants,
    std::span<const ProtectedRoute> routes,
    const ProtectedRoute& wanted,
    const CanWait& can_wait,
    routing::Router* detour_router,
    const DetourTiming* timing,
    bool wait_for_step_confirmation,
    const GrantWindow* grant_window, bool stage_first_base,
    const std::function<bool(std::size_t)>& following_stop, bool recheck_clear_tail,
    bool allow_following_approach, bool recheck_cyclic_approach) const {
    auto result = check_impl(graph, occupants, routes, wanted,
        RecoveryBounds{graph.map_id, graph.version, true, {}},
        &can_wait, detour_router, timing, wait_for_step_confirmation, grant_window, recheck_clear_tail,
        recheck_cyclic_approach);
    if ((!stage_first_base && !following_stop) || !grant_window || result.wait) return result;

    // free_nodes учитывает первый занятый узел или ребро даже тогда, когда
    // прежнее правило остановки в коридоре отклонило весь свободный подход.
    const auto clear = result.free_nodes ? result.free_nodes : result.released_nodes;
    if (clear <= 1) return result;
    const auto held = std::ranges::find(routes, wanted.robot, &ProtectedRoute::robot);
    if (held == routes.end()) return result;
    // Занятый участок дальше по маршруту не должен скрыть свободный выход
    // сразу за X. free_nodes получен при проверке физических резервов.
    const auto old = held->nodes.size();
    if (following_stop && !result.detour && result.free_nodes > old) {
        const auto tail = std::span(wanted.nodes).subspan(old - 1);
        const auto stop = grant_window->junction_end(std::span(held->nodes).subspan(held->reached),
            tail, result.free_nodes - old, true, [&](auto i) { return can_wait(tail[i]) || following_stop(old - 1 + i); });
        if (stop && *stop && old + *stop > result.released_nodes) {
            result.granted = true;
            result.released_nodes = old + *stop;
        }
    }
    if (!stage_first_base || !held->edges.empty()) return result;
    const auto stage_approach = [&](GateResult& choice, std::size_t free_count) {
        const auto& path = choice.detour ? choice.detour->nodes : wanted.nodes;
        if (const auto end = grant_window->approach_end(path)) {
            const auto stop = GrantWindow::last_usable_stop(std::min(*end, free_count - 1),
                [&](std::size_t i) {
                    // Попутный horizon допускает остановку ведущего, когда
                    // проверено и ребро для продолжения за этой точкой.
                    return can_wait(path[i]) || (allow_following_approach && !choice.detour &&
                        i + 1 < free_count && following_stop && following_stop(i));
                });
            choice.released_nodes = 1 + stop;
            choice.granted = stop > 0;
            choice.first_approach = true;
            if (!choice.granted && choice.reason.empty()) choice.reason = "no safe stop before the first junction";
        }
    };
    stage_approach(result, clear);
    if (!result.granted && result.shorter_tail) {
        // Быстрый путь может не оставить места дождаться проезда.
        // Исходный маршрут уже проверен по всему пути.
        result = {true, {}, wanted.nodes.size()};
        stage_approach(result, result.released_nodes);
    }
    return result;
}

GateResult FixedRouteGate::check_impl(
    const Graph& graph,
    std::span<const TrafficOccupant> occupants,
    std::span<const ProtectedRoute> routes,
    const ProtectedRoute& wanted,
    const RecoveryBounds& recovery,
    const CanWait* can_wait,
    routing::Router* detour_router,
    const DetourTiming* timing,
    bool wait_for_step_confirmation,
    const GrantWindow* grant_window,
    bool recheck_clear_tail, bool recheck_cyclic_approach) const {

    if (!recovery.complete || recovery.map != graph.map_id ||
        recovery.version != graph.version) {
        return {false, "recovery inventory incomplete or stale"};
    }

    BaseGuard guard(graph);
    std::map<std::string, RobotId> ids;
    std::map<std::string, const ProtectedRoute*> by_robot;

    auto id = [&](const std::string& robot) {
        if (robot.empty()) {
            throw std::invalid_argument("empty traffic robot");
        }

        auto found = ids.find(robot);
        if (found != ids.end()) {
            return found->second;
        }

        if (ids.size() >= std::numeric_limits<RobotId>::max()) {
            throw std::length_error("too many traffic robots");
        }

        return ids.emplace(
            robot, static_cast<RobotId>(ids.size())).first->second;
    };

    auto validate = [&](const ProtectedRoute& route) {
        if (route.robot.empty() ||
            route.key.empty() ||
            route.map != graph.map_id ||
            route.version != graph.version ||
            route.nodes.empty() ||
            route.edges.size() != route.nodes.size() - 1 ||
            route.reached >= route.nodes.size()) {
            throw std::invalid_argument("invalid protected route");
        }

        for (auto node : route.nodes) {
            if (node >= graph.nodes.size()) {
                throw std::out_of_range("traffic node");
            }
        }

        for (std::size_t i = 0; i < route.edges.size(); ++i) {
            const auto& edge = graph.edges.at(route.edges[i]);

            if (edge.from != route.nodes[i] ||
                edge.to != route.nodes[i + 1]) {
                throw std::invalid_argument(
                    "traffic edge topology mismatch");
            }
        }
    };

    validate(wanted);

    // Сначала восстанавливаем все уже выданные разрешения.
    for (const auto& route : routes) {
        if (route.map != graph.map_id) continue;

        validate(route);

        if (!by_robot.emplace(route.robot, &route).second) {
            throw std::invalid_argument(
                "multiple protected routes for one robot");
        }

        const auto robot = id(route.robot);
        const auto nodes =
            std::span(route.nodes).subspan(route.reached);
        const auto edges =
            std::span(route.edges).subspan(route.reached);

        if (guard.begin(robot, 1, nodes.front()) ||
            guard.extend(robot, 1, nodes, edges)) {
            return {
                false,
                "existing protected routes conflict"
            };
        }
    }

    // Затем учитываем стоящих роботов, включая роботов без миссии.
    std::set<std::string> seen;

    for (const auto& occupant : occupants) {
        if (!seen.insert(occupant.robot).second) {
            throw std::invalid_argument(
                "duplicate traffic occupant");
        }

        if (occupant.map.empty()) {
            return {false, "robot map is unknown"};
        }

        if (occupant.map != graph.map_id) {
            if (by_robot.contains(occupant.robot)) {
                return {false, "robot changed map"};
            }

            continue;
        }

        if (by_robot.contains(occupant.robot)) continue;

        if (!occupant.stationary ||
            occupant.has_mission ||
            occupant.node.empty()) {
            return {
                false,
                "untracked robot position or base is unknown"
            };
        }

        const auto node = graph.node_index.find(occupant.node);
        if (node == graph.node_index.end()) {
            return {false, "robot is outside graph"};
        }

        if (guard.begin(id(occupant.robot), 1, node->second)) {
            return {
                false,
                "stationary robot conflicts with protected route"
            };
        }
    }

    for (const auto& [robot, route] : by_robot) {
        if (!seen.contains(robot)) {
            return {
                false,
                "protected robot missing from inventory"
            };
        }
    }

    std::set<std::string> recovering;
    for (const auto& mission : recovery.missions) {
        if (mission.steps.empty()) return {false, "unknown issued base"};
        const auto& robot = mission.steps.front().robot;
        const auto it = by_robot.find(robot);
        if (robot == wanted.robot || it == by_robot.end() ||
            !recovering.insert(robot).second) {
            return {false, "recovery owner unavailable"};
        }

        const auto& held = *it->second;
        const RobotId owner = ids.at(robot);
        const auto& resources = guard.resources();
        bool matching_step = false;
        for (const auto& base : mission.steps) {
            try {
                validate(base);
            } catch (const std::logic_error&) {
                return {false, "invalid recovery base"};
            }
            if (base.robot != robot) return {false, "inconsistent recovery owner"};
            if (base.key == held.key) {
                if (matching_step || base.nodes.size() > held.nodes.size() ||
                    !std::equal(base.nodes.begin(), base.nodes.end(), held.nodes.begin()) ||
                    !std::equal(base.edges.begin(), base.edges.end(), held.edges.begin())) {
                    return {false, "inconsistent recovery prefix"};
                }
                matching_step = true;
            }
            // A retry may start a step again. Check the entire possible grant
            // against what the guard actually owns after applying held.reached.
            for (auto node : base.nodes) {
                if (guard.owner(resources.node_resource(node)) != owner)
                    return {false, "recovery node is not protected"};
            }
            for (auto edge : base.edges) {
                if (guard.owner(resources.lane_resource(edge)) != owner)
                    return {false, "recovery lane is not protected"};
            }
        }
        if (!matching_step) return {false, "recovery attempt is not protected"};
    }

    auto previous = by_robot.find(wanted.robot);

    if (previous == by_robot.end() ||
        !seen.contains(wanted.robot)) {
        return {
            false,
            "target robot has no protected origin"
        };
    }

    const auto& old = *previous->second;

    if (old.key != wanted.key ||
        old.reached != wanted.reached ||
        old.nodes.size() > wanted.nodes.size() ||
        !std::equal(
            old.nodes.begin(), old.nodes.end(),
            wanted.nodes.begin()) ||
        !std::equal(
            old.edges.begin(), old.edges.end(),
            wanted.edges.begin())) {
        throw std::invalid_argument(
            "protected prefix changed");
    }

    const auto robot = id(wanted.robot);
    std::vector<const ProtectedRoute*> issued;
    issued.reserve(by_robot.size());
    for (const auto& [owner, route] : by_robot) issued.push_back(route);
    const PointPassage geometry(graph, occupants, issued);
    if (const auto unknown = geometry.unknown_geometry())
        return {false, std::format("robot {} has unknown traffic dimensions", *unknown)};

    if (can_wait) {
        const auto& resources = guard.resources();
        const auto old_size = old.nodes.size();
        const auto outside_corridor = [&](std::uint32_t node) {
            return (!grant_window || !grant_window->inside_corridor(node)) && (*can_wait)(node);
        };
        const auto free = [&](std::uint32_t edge, std::uint32_t to) {
            const auto lane = guard.owner(resources.lane_resource(edge));
            const auto node = guard.owner(resources.node_resource(to));
            return (!lane || *lane == robot) && (!node || *node == robot) &&
                geometry.clear(wanted.robot, edge, to);
        };
        const auto geometry_clear = [&](const routing::Route& route) {
            for (std::size_t edge = 0; edge < route.edges.size(); ++edge)
                if (!geometry.clear(wanted.robot, route.edges[edge], route.nodes[edge + 1])) return false;
            return true;
        };
        // Ищем путь до той же физической точки прибытия.
        const auto goal = wanted.nodes.back();
        const auto start = old.nodes.back();
        // Разворот возникает только при смене направления на стыке с выданной base.
        const auto returns_along_base = [&](const routing::Route& route) {
            return old_size > 1 && old_size < wanted.nodes.size() && !route.edges.empty() &&
                route.nodes[1] == old.nodes[old_size - 2] && route.nodes[1] != wanted.nodes[old_size];
        };
        const auto opposed = [&](std::span<const std::uint32_t> path) {
            return timing && timing->ready_opposing && !path.empty() && timing->ready_opposing(path);
        };
        // P — конец base, X — ближайшая развилка. После выдачи X → D
        // сменить ветку без возврата уже нельзя. Смотрим только до выдачи.
        const auto before_fork = [&](GateResult choice) {
            if (!timing || !timing->fork || !grant_window || timing->waiting || timing->transit_clearance ||
                !choice.granted || old_size < 2 || std::max(choice.released_nodes, choice.free_nodes) < old_size + 2 ||
                grant_window->is_junction(start) || !grant_window->is_junction(wanted.nodes[old_size]))
                return choice;

            const auto& fork = *timing->fork;
            const auto tail = std::span(wanted.edges).subspan(old_size - 1);
            auto& router = fork.router.get();
            const auto cost = router.path_seconds(tail);
            // Смена horizon требует остановки. Выигрыш должен перекрывать
            // весь обычный бюджет ожидания и запас на подтверждение.
            constexpr auto margin = (DetourTiming::max_exit_wait + DetourTiming::limits.release_margin) / 1'000.0;
            if (cost <= margin) return choice;
            auto path = router.route(start, std::span(&goal, 1), {}, 4'000);
            if (!path || path->edges.size() < 2 || path->edges.front() != tail.front() ||
                path->nodes[2] == wanted.nodes[old_size + 1] || path->seconds + margin >= cost)
                return choice;

            // Не подменяем один крюк возвратом по недавнему участку.
            const auto recent = std::span(old.nodes).last(std::min(old_size, GrantWindow::intersection_lookahead));
            for (std::size_t j = 1; j < recent.size(); ++j)
                for (std::size_t k = 1; k < path->nodes.size(); ++k)
                    if (path->nodes[k - 1] == recent[j] && path->nodes[k] == recent[j - 1]) return choice;

            // Если короткий путь пока занят, нужен подтверждённый выезд
            // того же робота, который перекрывает продолжение объезда.
            auto clear = path->edges.size();
            const auto peer = by_robot.find(choice.blocking_robot);
            std::optional<DetourObservation> state;
            for (std::size_t k = 0; k < path->edges.size(); ++k) {
                const auto e = path->edges[k], to = path->nodes[k + 1];
                if (free(e, to)) continue;
                if (k < 2 || peer == by_robot.end() || k >= GrantWindow::intersection_lookahead || !timing->observe)
                    return choice;
                const auto& owner = *peer->second;
                const auto lane = guard.owner(resources.lane_resource(e));
                const auto holder = ids.at(owner.robot);
                const auto destination = guard.owner(resources.node_resource(to));
                // Выезд из общей точки уже подтверждён на предыдущем ребре.
                // Тот же корпус задевает начало следующего. Границу clear
                // оставляем ПЕРЕД общей точкой, её резерв не меняем.
                if (k == clear + 1 && !lane && !destination && !geometry.node_blocker(wanted.robot, to) &&
                    geometry.only_body_at_join(wanted.robot, owner.robot, path->edges[k - 1], e))
                    continue;
                if (destination != holder || (lane && *lane != robot && *lane != holder)) return choice;
                if (auto other = geometry.edge_blocker(wanted.robot, e); other && *other != owner.robot) return choice;
                if (auto other = geometry.node_blocker(wanted.robot, to); other && *other != owner.robot) return choice;
                if (!state) state = timing->observe(owner);
                if (!state->moving_order || state->moving_order->map_version != graph.version) return choice;
                // Обе ветки заканчиваются одним ребром за движущимся лидером.
                // Сравниваем подъезды. Цель остаётся занята, clear уже ограничен
                // первым занятым узлом. Ни одно ребро лидера не попадёт в base.
                if (k + 1 == path->edges.size() && clear < k && owner.terminal_parking &&
                    state->fresh && tail.back() == e && state->confirmed_exit_edges == k - clear &&
                    std::ranges::equal(std::span(owner.edges).subspan(owner.reached),
                                       std::span(path->edges).subspan(clear + 1)))
                    break;
                if (!confirmed_exit_time(owner, resources, e, to, *grant_window,
                                         state->confirmed_exit_edges, DetourTiming::max_exit_wait, false))
                    return choice;
                clear = std::min(clear, k);
            }

            // Проверяем настоящую точку выхода с X, а не только свободный въезд.
            const auto stop = [&](std::size_t k) {
                const bool final = k == path->edges.size();
                return (final || (*can_wait)(path->nodes[k])) && fork.stop_admitted(path->nodes[k], final);
            };
            const auto exit = grant_window->junction_end(std::span(old.nodes).last(1), path->nodes, clear, true, stop);
            if (!exit || *exit < 2 || opposed(path->nodes) ||
                opposed(std::span(wanted.nodes).subspan(old_size - 1))) return choice;
            if (!detour_router || old.reached + 1 != old_size) {
                // До подтверждённого State нельзя менять ни base, ни horizon.
                // Попутный horizon не отменяет пересчёт в конце своей base.
                // Выезд за X проверен выше. Остановка в P тоже должна быть безопасна.
                const bool approach = (*can_wait)(start) || (fork.followers &&
                    fork.followers(old.nodes[old_size - 2], start, path->nodes[1]));
                choice.review_at_fork = approach && fork.stop_admitted(start, false);
                return choice;
            }
            if (!recheck_clear_tail || guard.extend(robot, 1, std::span(path->nodes).first(*exit + 1),
                                                     std::span(path->edges).first(*exit))) return choice;
            return GateResult{.granted = true,
                .reason = std::format("shorter branch via {} ({:.2f}s, previous {:.2f}s)",
                                      graph.nodes[path->nodes[2]].id, path->seconds, cost),
                .released_nodes = old_size + *exit, .detour = std::move(path), .shorter_tail = true};
        };
        // Сначала ищем первый занятый ресурс по ходу движения. Если путь
        // открыт до цели, промежуточная точка ожидания не требуется.
        for (auto i = old_size; i < wanted.nodes.size(); ++i) {
            const auto edge = wanted.edges[i - 1];
            const auto node = wanted.nodes[i];
            const auto lane_owner = guard.owner(resources.lane_resource(edge));
            const auto node_owner = guard.owner(resources.node_resource(node));
            const bool lane_blocked = lane_owner && *lane_owner != robot;
            const bool node_blocked = node_owner && *node_owner != robot;
            std::string blocker;
            std::string reason;
            bool geometry_blocked = false;
            using Block = GateResult::Block;
            auto conflict = lane_blocked ? Block::Lane : Block::Node;
            if (lane_blocked || node_blocked) {
                const auto owner = lane_blocked ? *lane_owner : *node_owner;
                blocker = std::ranges::find_if(ids, [owner](const auto& entry) {
                    return entry.second == owner;
                })->first;
                reason = std::format("{} {} is reserved by robot {}", lane_blocked ? "lane" : "node",
                    lane_blocked ? graph.edges[edge].id : graph.nodes[node].id, blocker);
            } else if (const auto parked = geometry.edge_blocker(wanted.robot, edge)) {
                blocker = *parked;
                conflict = Block::Footprint;
                geometry_blocked = true;
                reason = std::format("lane {} overlaps the footprint of robot {}", graph.edges[edge].id, blocker);
            } else if (const auto passage = geometry.node_blocker(wanted.robot, node)) {
                blocker = *passage;
                conflict = Block::Passage;
                geometry_blocked = true;
                reason = std::format("node {} overlaps a released lane of robot {}", graph.nodes[node].id, blocker);
            } else {
                continue;
            }

            if (wait_for_step_confirmation) {
                // После первого state можно сравнить безопасный подъезд с объездом.
                return {.reason = reason + " (waiting for new step confirmation)",
                        .released_nodes = old_size, .block = GateResult::Block::Step};
            }

            const auto held_by_blocker = by_robot.find(blocker);
            const auto free_nodes = i;
            const bool corridor_stop = i > old_size && !lane_blocked && !geometry_blocked && grant_window && timing &&
                held_by_blocker != by_robot.end() &&
                can_wait_before_crossing(wanted.nodes, i, *held_by_blocker->second, *can_wait,
                                         *grant_window, *timing);
            if (corridor_stop) {
                reason += std::format(" (corridor approach to {})", graph.nodes[wanted.nodes[i - 1]].id);
            } else {
                while (i > old_size && !outside_corridor(wanted.nodes[i - 1])) --i;
            }

            // Сравниваем найденный подъезд с доступным объездом.
            if (detour_router && old.reached + 1 == old_size) {
                const auto* clearance = timing && timing->transit_clearance && !geometry_blocked &&
                    held_by_blocker != by_robot.end() && held_by_blocker->second->key == timing->transit_clearance->base
                        ? &*timing->transit_clearance : nullptr;
                // У геометрического пересечения нет времени освобождения по схеме графа.
                const auto* wait = timing && !geometry_blocked && !clearance ? timing->waiting : nullptr;
                if (wait && (wait->route_key != old.key ||
                    (wait->blocker_order && wait->blocker_order->map_version != graph.version))) wait = nullptr;
                // Не считаем выданные выезды ожидающими второй раз. На время
                // расчёта оставляем в очереди заявки и текущего владельца.
                OpposingQueue issued_queue;
                std::optional<DetourWait> pending;
                if (wait && wait->confirmed_exit && wait->queue && timing->tick < wait->until) {
                    issued_queue = issued_exits(*wait->queue, wanted, routes, timing->planner.grant_window, blocker);
                    if (!issued_queue.members.empty()) {
                        pending = *wait;
                        for (const auto& [id, _] : issued_queue.members) pending->queue->members.erase(id);
                        pending->queue->delay -= issued_queue.delay;
                        if (pending->queue->members.empty()) pending->queue.reset();
                        wait = &*pending;
                    }
                }
                const auto wait_here = [&](DetourWait next) {
                    // Сохраняем только ожидание. У прежней границы один срок.
                    if (next.confirmed_exit && !issued_queue.members.empty()) {
                        if (!next.queue) next.queue.emplace().boundary = wanted.reached;
                        if (!include_exits(*next.queue, issued_queue)) {
                            next.queue.reset();
                            next.parallel_exit = false;
                        }
                        next.until = std::min(next.until, wait->until);
                    }
                    GateResult result{false, next.reason, old_size, {}, {}, next.blocker};
                    result.wait = std::move(next);
                    return result;
                };
                const auto peer = wait ? by_robot.find(wait->blocker) : by_robot.end();
                const bool same_route = peer != by_robot.end() && peer->second->key == wait->blocker_key;
                const bool same_base = same_route && peer->second->reached == wait->blocker_reached;
                // Срок относится к ожиданию этого шага. Новый заказ соседа
                // может изменить выбор пути, но не возобновляет потраченный срок.
                const bool exit_wait = wait && wait->confirmed_exit;
                const bool queued_owner = exit_wait && wait->queue && wait->queue->members.contains(blocker);
                // Проезд очередного узла не меняет заказ. Передать его
                // другому владельцу или другой попытке нельзя.
                const auto exit_order = exit_wait && same_route && blocker == wait->blocker
                    ? wait->blocker_order : std::nullopt;
                const bool expired = wait && (same_base || wait->blocker_order || exit_wait) &&
                    timing->tick >= wait->until;
                std::optional<DetourObservation> current_motion;
                const auto observe_peer = [&]() -> const DetourObservation& {
                    if (!current_motion) current_motion = timing->observe(*peer->second);
                    return *current_motion;
                };
                const auto keep_waiting = [&] {
                    if (!same_base || expired || exit_wait) return false;
                    const auto& observed = observe_peer();
                    // При воспроизведении старого журнала номер заказа мог отсутствовать.
                    return wait->blocker_order ? observed.moving_order == wait->blocker_order : observed.fresh;
                };
                constexpr auto queue_reason = " (ready opposing request on the SIPP route)";
                const bool waiting_path_opposed = wait && opposed(wait->timed_path);

                // Итоговый State может обновить наблюдение раньше резерва. Пока
                // тот же участок занят, сохраняем прежний срок ожидания.
                if (wait && wait->blocker_order && wait->review && wait->review->awaiting_arrival &&
                    same_base && !expired && blocker == wait->blocker &&
                    !(lane_blocked && node_blocked && lane_owner != node_owner) &&
                    timing->tick < wait->review->until) {
                    const auto& state = observe_peer();
                    if ((!state.arrival || state.arrival->order == *wait->blocker_order) &&
                        (!state.moving_order || state.moving_order == wait->blocker_order))
                        return wait_here(*wait);
                }

                // Повторный State на старте не меняет ни один из двух сроков.
                if (!queued_owner && wait && wait->review && !wait->review->awaiting_extension && same_base && !expired &&
                    blocker == wait->blocker && i == old_size && !waiting_path_opposed &&
                    timing->tick < wait->review->until) {
                    const auto& state = observe_peer();
                    if (state.departure_state_ms == wait->review->state_at_ms) return wait_here(*wait);
                    if (wait->review->awaiting_step_start && state.departure_state_ms &&
                        *state.departure_state_ms > wait->review->state_at_ms &&
                        confirmed_exit_time(*peer->second, resources, edge, node, timing->planner.grant_window,
                                            state.confirmed_exit_edges, kForever, false)) return wait_here(*wait);
                }

                // Готовая встречная заявка может изменить прогноз раньше, чем
                // сдвинется владелец текущей base. Перепроверяем доступный объезд.
                if (wait && wait->blocker_order && i == old_size && !waiting_path_opposed && keep_waiting())
                    return wait_here(*wait);

                auto detour = detour_router->route(start, std::span(&goal, 1), free);
                if (detour && !detour->edges.empty()) {
                    // Сохраняем место конфликта до усечения подъезда до безопасной остановки.
                    const auto bypassed = node_blocked && !lane_blocked ? std::optional{free_nodes} : std::nullopt;
                    if (timing && !geometry_blocked) {
                        const auto direct = detour_router->path_seconds(std::span(wanted.edges).subspan(old_size - 1));
                        const auto reverses_at_boundary = [&](const routing::Route& route) {
                            return i == old_size && returns_along_base(route);
                        };
                        constexpr Time max_expensive_wait = 30'000;
                        const auto saving = [&](const routing::Route& route) {
                            return (route.seconds - direct) * 1'000.0;
                        };
                        if (!clearance && node_blocked && !lane_blocked && i == free_nodes &&
                            returns_along_base(*detour) && held_by_blocker != by_robot.end() &&
                            timing->waiting == wait) {
                            if (auto review = review_fork_return(graph, occupants, routes, wanted,
                                    *held_by_blocker->second, i - 1, saving(*detour), *timing, *can_wait, reason))
                                return std::move(*review);
                        }
                        const auto continuation_deadline = [&](const routing::Route& route, const ProtectedRoute& owner)
                                -> std::optional<std::chrono::steady_clock::time_point> {
                            if (wait) {
                                return wait->blocker == owner.robot && wait->blocker_key == owner.key
                                    ? wait->continuation_deadline : std::nullopt;
                            }
                            if (clearance || i != old_size || !(saving(route) > DetourTiming::max_exit_wait))
                                return std::nullopt;
                            return timing->tick + std::chrono::milliseconds(
                                static_cast<Time>(std::min<double>(saving(route), max_expensive_wait)));
                        };
                        const auto waiting_leaves_exit = [&](const ProtectedRoute& owner, std::size_t confirmed) {
                            // Ожидающий остаётся на конце своей base. Проверяем его
                            // корпус и резервы всего парка на выданном выезде соседа.
                            const PointPassage parked(graph, occupants, issued, ProjectedStop{wanted.robot, start});
                            const auto remaining = std::span(owner.edges).subspan(owner.reached);
                            return std::ranges::none_of(remaining.first(std::min(confirmed, remaining.size())),
                                [&](auto released_edge) { return parked.edge_blocker(owner.robot, released_edge).has_value(); });
                        };
                        const auto allow_long_reverse_wait = [&](const routing::Route& route,
                                const ProtectedRoute& owner, const DetourObservation& state) {
                            if (!reverses_at_boundary(route)) return false;
                            const auto limit = std::min<double>(saving(route), max_expensive_wait);
                            if (!(limit > DetourTiming::max_exit_wait)) return false;
                            const auto confirmed = state.confirmed_exit_edges;
                            const auto exit = confirmed_exit_time(owner, resources, edge, node,
                                timing->planner.grant_window, confirmed, static_cast<Time>(limit), false);
                            // Сосед приблизился к выезду. Короткий прогноз не должен заново
                            // ограничивать остаток уже согласованного срока для того же заказа.
                            // Ниже по-прежнему берём минимум из wait->until и цены объезда.
                            const bool keep_limit = exit_order && state.moving_order == exit_order &&
                                wait->continuation_deadline && wait->until <= *wait->continuation_deadline &&
                                wait->until - timing->tick > std::chrono::milliseconds(DetourTiming::max_exit_wait);
                            return exit && (*exit > DetourTiming::max_exit_wait || keep_limit) &&
                                waiting_leaves_exit(owner, confirmed);
                        };
                        // Смена владельца у самого въезда требует проверки нового выезда.
                        // Обычное ожидание старта здесь потеряло бы общий срок.
                        const bool handover = exit_wait && wait->continuation_deadline && !wait->blocker_order && !wait->queue &&
                            issued_queue.members.empty() && blocker != wait->blocker && node_blocked &&
                            !lane_blocked && free_nodes == old_size && reverses_at_boundary(*detour) &&
                            saving(*detour) > DetourTiming::max_exit_wait;
                        const auto review_before_reversing = [&](const routing::Route& route) -> std::optional<GateResult> {
                            if (handover || queued_owner || clearance || expired || (wait && wait->review) ||
                                !reverses_at_boundary(route) || held_by_blocker == by_robot.end() ||
                                (lane_blocked && node_blocked && lane_owner != node_owner)) return std::nullopt;
                            const auto& owner = *held_by_blocker->second;
                            const auto state = timing->observe(owner);
                            if (!state.departure_state_ms || !confirmed_exit_time(owner, resources, edge, node,
                                    timing->planner.grant_window, state.confirmed_exit_edges, kForever, false))
                                return std::nullopt;

                            const auto saved_ms = saving(route);
                            if (!(saved_ms > DetourTiming::limits.release_margin)) return std::nullopt;
                            const auto path = std::span(wanted.nodes).subspan(old_size - 1);
                            if (opposed(path) && !opposed(route.nodes)) return std::nullopt;

                            // Считаем объезд целиком от стыка, включая рёбра обратного хода.
                            const auto limit = allow_long_reverse_wait(route, owner, state)
                                ? max_expensive_wait : DetourTiming::max_exit_wait;
                            const auto budget = static_cast<Time>(std::min<double>(saved_ms, limit));
                            auto until = timing->tick + std::chrono::milliseconds(budget);
                            if (wait) until = std::min(until, wait->until);
                            if (until <= timing->tick) return std::nullopt;
                            const auto review_until = std::min(until,
                                timing->tick + std::chrono::milliseconds(DetourTiming::max_state_review));
                            // Принятие нового шага сохраняет прежний предел. Сам срок пока не увеличиваем.
                            const bool step_start = timing->branch && exit_wait && !wait->queue &&
                                wait->continuation_deadline && blocker == wait->blocker && node_blocked &&
                                !lane_blocked && next_step(wait->blocker_key, owner.key);
                            return wait_here({.route_key = old.key, .blocker = blocker, .blocker_key = owner.key,
                                .blocker_reached = owner.reached, .until = until,
                                .reason = std::format("{} (wait for next State before reversing, direct {:.2f}s, detour {:.2f}s)",
                                                      reason, direct, route.seconds),
                                .blocker_order = exit_order,
                                .timed_path = timing->ready_opposing ? std::vector(path.begin(), path.end()) :
                                                                     std::vector<std::uint32_t>{},
                                .confirmed_exit = true,
                                .review = DetourStateReview{.state_at_ms = *state.departure_state_ms,
                                    .until = review_until, .awaiting_step_start = step_start},
                                .continuation_deadline = step_start ? wait->continuation_deadline :
                                    continuation_deadline(route, owner)});
                        };
                        const auto review_at_boundary = [&]() -> std::optional<GateResult> {
                            if (queued_owner || !exit_wait || expired || clearance || !wait->continuation_deadline ||
                                held_by_blocker == by_robot.end() || blocker != wait->blocker ||
                                !(saving(*detour) > DetourTiming::max_exit_wait) ||
                                (lane_blocked && node_blocked && lane_owner != node_owner))
                                return std::nullopt;
                            const auto& owner = *held_by_blocker->second;
                            if (owner.key != wait->blocker_key) return std::nullopt;
                            const auto path = std::span(wanted.nodes).subspan(old_size - 1);
                            if (opposed(path) && !opposed(detour->nodes)) return std::nullopt;
                            if (wait->review && wait->review->awaiting_extension) {
                                // Окно уже начали. Повторы и новый узел не продлевают его.
                                if (wait->blocker_order || owner.reached != wait->blocker_reached ||
                                    timing->tick >= wait->review->until) return std::nullopt;
                                const auto state = timing->observe(owner);
                                if (state.moving_order) return std::nullopt;
                                if (state.boundary_state_ms && owner.nodes[owner.reached] == node) return wait_here(*wait);
                                // До начала движения выезд должен оставаться подтверждённым.
                                const auto left = std::chrono::ceil<std::chrono::milliseconds>(wait->until - timing->tick);
                                if (!state.departure_state_ms || opposed(path) ||
                                    !confirmed_exit_time(owner, resources, edge, node, timing->planner.grant_window,
                                                         state.confirmed_exit_edges, left.count(), false) ||
                                    !waiting_leaves_exit(owner, state.confirmed_exit_edges)) return std::nullopt;
                                return wait_here(*wait);
                            }
                            if (owner.reached <= wait->blocker_reached || owner.nodes[owner.reached] != node)
                                return std::nullopt;
                            const auto state = timing->observe(owner);
                            if (!state.boundary_state_ms) return std::nullopt;

                            // Сосед подтвердил новый узел. Даём один короткий срок на
                            // State с продолжением той же base, сохраняя исходный предел.
                            const auto review_until = std::min(wait->until,
                                timing->tick + std::chrono::milliseconds(DetourTiming::max_state_review));
                            auto next = *wait;
                            next.blocker_reached = owner.reached;
                            next.blocker_order.reset();
                            next.queue.reset();
                            next.parallel_exit = false;
                            next.until = *wait->continuation_deadline;
                            next.reason = reason + " (wait for confirmed extension at the boundary)";
                            next.review = DetourStateReview{*state.boundary_state_ms, review_until, true};
                            return wait_here(next);
                        };
                        // Проверка старта относится к одной попытке выезда того же робота.
                        const bool departure_review = exit_wait && same_route && blocker == wait->blocker &&
                            wait->continuation_deadline && !wait->queue && wait->review &&
                            !wait->review->awaiting_extension && !wait->review->awaiting_arrival;
                        // Разворот уже сравнили с ожиданием. Пересматриваем срок только
                        // по новому факту у ближайшего узла, пока старый срок ещё действует.
                        const auto exit_progress = [&](const ProtectedRoute& owner, const DetourObservation& state)
                                -> std::optional<GateResult> {
                            using std::chrono::milliseconds;
                            if (!exit_wait || wait->queue || !wait->continuation_deadline ||
                                !same_route || !node_blocked || lane_blocked || free_nodes != old_size ||
                                !reverses_at_boundary(*detour) || !(saving(*detour) > DetourTiming::max_exit_wait))
                                return std::nullopt;
                            const bool moving = state.fresh && state.moving_order &&
                                state.moving_order->map_version == graph.version;
                            if (owner.robot != wait->blocker) {
                                // Прежний робот прошёл этот узел. Он может стоять за ним.
                                // Его следующий резерв проверим отдельно перед выдачей base.
                                const auto& prior = *peer->second;
                                if (!handover || !same_base || !prior.reached || prior.nodes[prior.reached - 1] != node ||
                                    (!moving && !state.departure_state_ms)) return std::nullopt;
                                if (wait->review && (!wait->review->awaiting_extension ||
                                    wait->review->awaiting_arrival || timing->tick >= wait->review->until))
                                    return std::nullopt;
                            } else {
                                if (!moving || owner.reached <= wait->blocker_reached ||
                                    owner.nodes[owner.reached] != node || !state.progress) return std::nullopt;
                                // После старта принимаем прогресс только по сохранённой команде.
                                if ((wait->review || wait->blocker_order) &&
                                    !(departure_review && exit_order && state.moving_order == exit_order))
                                    return std::nullopt;
                            }
                            const auto limit = std::min(*wait->continuation_deadline, timing->tick +
                                milliseconds(static_cast<Time>(std::min<double>(saving(*detour), max_expensive_wait))));
                            // До первой проверки старта короткий срок относится к прежнему
                            // роботу. После неё ни один из двух сроков не сдвигаем.
                            const auto until = handover && wait->review ? std::min(wait->until, limit) : limit;
                            const auto left = std::chrono::duration_cast<milliseconds>(until - timing->tick).count();
                            const auto exit = confirmed_exit_time(owner, resources, edge, node,
                                timing->planner.grant_window, state.confirmed_exit_edges, left, false,
                                state.progress ? &*state.progress : nullptr);
                            if (!exit || opposed(std::span(wanted.nodes).subspan(old_size - 1)) ||
                                !waiting_leaves_exit(owner, state.confirmed_exit_edges)) return std::nullopt;

                            auto next = *wait;
                            if (handover) {
                                next.until = until;
                                next.blocker = owner.robot;
                                next.blocker_key = owner.key;
                                if (moving) next.review.reset();
                                else {
                                    const auto end = wait->review ? wait->review->until :
                                        std::min(wait->until, timing->tick + milliseconds(DetourTiming::max_state_review));
                                    next.review = DetourStateReview{*state.departure_state_ms, std::min(end, until), true};
                                }
                                next.reason = reason + " (confirmed successor on the same crossing)";
                            } else {
                                // Добавляем лишь недостающее время на выезд и итоговый State.
                                // Повтор того же узла не сдвигает ни один из двух сроков.
                                next.until = std::min(until, timing->tick + milliseconds(*exit + DetourTiming::max_state_review));
                                if (next.until <= wait->until) return std::nullopt;
                                next.reason = reason + " (confirmed progress through the blocked node)";
                            }
                            next.blocker_reached = owner.reached;
                            next.blocker_order = state.moving_order;
                            return wait_here(next);
                        };
                        const bool fork_exit = wait && wait->fork_exit;
                        const auto wait_for_exit = [&]() -> std::optional<GateResult> {
                            if (expired || (wait && !exit_wait) || held_by_blocker == by_robot.end() ||
                                (lane_blocked && node_blocked && lane_owner != node_owner)) return std::nullopt;
                            // На развилке продолжаем только прежний выезд. Смена владельца
                            // или повторная проверка не дают нового срока.
                            if (fork_exit && (!exit_order || !same_base || wait->queue || wait->review))
                                return std::nullopt;
                            const auto& owner = *held_by_blocker->second;
                            const auto state = timing->observe(owner);
                            if (queued_owner) {
                                // Смена владельца ожидаема, только если он получил
                                // именно согласованный выезд, а разворот всё ещё дорог.
                                const auto confirmed = state.confirmed_exit_edges;
                                // Первый узел уже свободен, но дальше ещё выезжает
                                // участник согласованной очереди. Сам разворот начинается здесь.
                                if (!returns_along_base(*detour) || saving(*detour) <= DetourTiming::max_exit_wait ||
                                    !confirmed_exit_time(owner, resources, edge, node, timing->planner.grant_window,
                                                         confirmed, kForever, false) ||
                                    !waiting_leaves_exit(owner, confirmed)) return std::nullopt;
                                auto next = follow_queued_exit(*wait, wanted, owner, state, *timing);
                                if (!next || next->queue->delay >= saving(*detour)) return std::nullopt;
                                next->reason = reason + " (waiting for queued exit before reversing)";
                                return wait_here(*next);
                            }
                            if (auto decision = exit_progress(owner, state)) return decision;
                            if (handover) return std::nullopt; // Нельзя начать новое ожидание после отказа.
                            auto review = wait ? wait->review : std::nullopt;
                            // Лидер прошёл наш вход. Окно подтверждения его заказа
                            // не относится к следующему препятствию дальше по пути.
                            if (review && review->awaiting_extension && !review->awaiting_arrival &&
                                wait->blocker_order && !wait->queue && same_route && owner.robot != wait->blocker &&
                                free_nodes > old_size && peer->second->reached > wait->blocker_reached) {
                                const auto passed = std::span(peer->second->nodes).first(peer->second->reached)
                                    .subspan(wait->blocker_reached);
                                if (std::ranges::contains(passed, wanted.nodes[old_size])) review.reset();
                            }
                            const bool extended = review && review->awaiting_extension;
                            const bool followed_exit = exit_order &&
                                (!state.moving_order || state.moving_order == exit_order);
                            // На последнем ребре State об остановке может прийти
                            // раньше подтверждения узла. То же возможно и без
                            // промежуточного ожидания продления base.
                            const bool awaiting_final_state = followed_exit && same_base &&
                                state.arrival && state.confirmed_exit_edges == 1 && owner.reached + 2 == owner.nodes.size() &&
                                state.arrival->order == *exit_order &&
                                !(review && review->awaiting_arrival);
                            // Обычная остановка на ребре не подтверждает прибытие.
                            if (fork_exit && !awaiting_final_state) return std::nullopt;
                            if (extended && (owner.robot != wait->blocker || owner.key != wait->blocker_key ||
                                review->awaiting_arrival || (!followed_exit && timing->tick >= review->until)))
                                return std::nullopt;
                            // Первое подтверждение движения должно относиться к текущей карте.
                            if (extended && !followed_exit && state.moving_order &&
                                (!state.fresh || state.moving_order->map_version != graph.version)) return std::nullopt;
                            // На старте заказ уже принят, но driving ещё может быть false.
                            const bool starting = !review && followed_exit && state.departure_state_ms;
                            if ((review || followed_exit) && !state.moving_order && !starting && !awaiting_final_state)
                                return std::nullopt;
                            // Между State координаты устаревают раньше подтверждённой base.
                            // При первом выборе считаем весь выезд от последнего узла.
                            // Для повторного решения действуют прежние заказ и срок.
                            const bool confirmed_motion = state.moving_order &&
                                (state.fresh || (followed_exit && same_base) ||
                                 (!wait && state.confirmed_exit_edges > 0));
                            const bool long_reverse_wait = !clearance && confirmed_motion &&
                                allow_long_reverse_wait(*detour, owner, state);
                            const auto exit_limit = long_reverse_wait || extended
                                ? max_expensive_wait : DetourTiming::max_exit_wait;
                            // Служебному выезду уже выделен срок на этой границе.
                            // Берём остаток и подтверждённое движение того же заказа.
                            auto time_left = clearance
                                ? std::chrono::duration_cast<std::chrono::milliseconds>(clearance->until - timing->tick).count()
                                : exit_limit;
                            if (review || exit_order) {
                                // Даже после смены ревизии сравниваем выезд с остатком
                                // срока. Округление вниз теряло бы долю мс на каждом цикле.
                                const auto left = std::chrono::ceil<std::chrono::milliseconds>(wait->until - timing->tick);
                                time_left = std::min(time_left, left.count());
                            }
                            if (time_left <= 0) return std::nullopt;
                            // На последнем разрешённом ребре поза у стоянки
                            // уточняет прогноз. Освобождение проверяет BaseGuard.
                            const bool awaiting_arrival = clearance && clearance->awaiting_arrival &&
                                owner.terminal_parking && owner.reached + 2 == owner.nodes.size();
                            const bool awaiting_start = clearance && clearance->start_until && owner.reached == 0 &&
                                !state.moving_order && !awaiting_arrival && *clearance->start_until > timing->tick;
                            if (clearance && !state.moving_order && !awaiting_arrival && !awaiting_start) return std::nullopt;
                            const auto start_delay = awaiting_start
                                ? std::chrono::ceil<std::chrono::milliseconds>(*clearance->start_until - timing->tick).count()
                                : Time{0};
                            auto confirmed = state.confirmed_exit_edges;
                            if (awaiting_arrival) confirmed = 1;
                            // На старте диспетчер уже подтвердил всю удерживаемую base.
                            if (awaiting_start) confirmed = owner.edges.size();
                            const auto exit = confirmed_exit_time(owner, resources, edge, node,
                                timing->planner.grant_window, confirmed, kForever,
                                awaiting_arrival || awaiting_final_state,
                                review && state.progress ? &*state.progress : nullptr);
                            if (!exit) return std::nullopt;
                            const auto release = *exit + start_delay;

                            // В длину объезда входит и обратный ход по уже пройденному участку.
                            const auto saved_ms = saving(*detour);
                            const auto budget_ms = std::min<double>(saved_ms, time_left);
                            const auto detour_avoids_queue = [&] {
                                return opposed(std::span(wanted.nodes).subspan(old_size - 1)) && !opposed(detour->nodes);
                            };
                            // На последнем State ждём только применения резерва:
                            // полсекунды запаса на движение здесь не нужны.
                            const bool fits_budget = release <= budget_ms || (awaiting_final_state && budget_ms >= 1);
                            std::optional<OpposingQueue> queue;
                            std::optional<ExitOrders> orders;
                            bool keep_deadline = false;
                            if ((fits_budget || (wait && wait->queue)) && detour_avoids_queue()) {
                                // Подтверждение движения, свободный выезд и возможность
                                // стоять здесь проверяем даже при неизменной очереди.
                                if (!followed_exit || (!confirmed_motion && !awaiting_final_state) ||
                                    !reverses_at_boundary(*detour) || saved_ms <= DetourTiming::max_exit_wait ||
                                    !timing->opposing_queue || (!long_reverse_wait && !waiting_leaves_exit(owner, confirmed)))
                                    return std::nullopt;
                                queue = timing->opposing_queue();
                                if (!queue || queue->delay <= 0) return std::nullopt;

                                // Между State прогноз всё ещё содержит целое ребро.
                                // Второй раз не вычитаем его из уже убывающего срока.
                                keep_deadline = wait->queue == queue && owner.reached >= wait->blocker_reached;
                                if (!keep_deadline && !confirmed_motion) return std::nullopt;
                                // Если последовательный выезд слишком долгий, сравниваем
                                // три порядка. При повторе заново проверяем все резервы,
                                // но не списываем второй раз время до следующего State.
                                const auto limit = keep_deadline ? saved_ms : budget_ms;
                                if (keep_deadline ? wait->parallel_exit : queue->delay >= limit - release) {
                                    if (std::max(release, queue->delay) >= limit ||
                                        !independent_exits(graph, *queue, by_robot, guard, geometry))
                                        return std::nullopt;
                                    const auto& window = timing->planner.grant_window;
                                    orders = compare_exit_orders(graph, window, wanted, *queue, release,
                                        window.remaining_time(detour->edges, {0, 1.0}));
                                    if (!orders || !orders->prefer_queue()) return std::nullopt;
                                } else if (queue->delay >= saved_ms - release) return std::nullopt;
                            }
                            if (!fits_budget && !keep_deadline) {
                                // Между State сохраняем прежний срок. Свежий снимок
                                // должен укладываться в него с учётом времени наблюдения.
                                if (followed_exit && same_base && state.moving_order &&
                                    returns_along_base(*detour) && saved_ms > DetourTiming::max_exit_wait) {
                                    const auto left = std::chrono::ceil<std::chrono::milliseconds>(wait->until - timing->tick);
                                    const bool fits = (!state.fresh && !state.progress) ||
                                        (i == old_size && exit_fits_from_state(owner, resources, edge, node,
                                            timing->planner.grant_window, state, left.count()));
                                    if (fits && left.count() <= saved_ms && !detour_avoids_queue() &&
                                        waiting_leaves_exit(owner, confirmed)) {
                                        auto next = *wait;
                                        // Срок ожидания лидера прежний. Вернувшуюся
                                        // встречную заявку будем оценивать заново.
                                        next.queue.reset();
                                        next.parallel_exit = false;
                                        next.reason = reason + " (wait for confirmed exit until previous deadline)";
                                        return wait_here(next);
                                    }
                                }
                                return std::nullopt;
                            }
                            if ((extended || awaiting_final_state) && !waiting_leaves_exit(owner, confirmed))
                                return std::nullopt;
                            if (awaiting_final_state) {
                                // Подтверждённое движение закончилось у конца base.
                                // Запоминаем резерв на момент начала короткого ожидания.
                                auto next = *wait;
                                next.queue = std::move(queue);
                                next.parallel_exit = orders.has_value();
                                next.blocker_reached = owner.reached;
                                next.reason = reason + " (wait for final arrival State)";
                                const auto review_ms = static_cast<Time>(std::min<double>(budget_ms, DetourTiming::max_state_review));
                                next.review = DetourStateReview{state.arrival->state_at_ms,
                                    std::min(wait->until, timing->tick + std::chrono::milliseconds(review_ms)), true, true};
                                return wait_here(next);
                            }

                            const auto* detail = awaiting_arrival ? "wait for arrival confirmation" :
                                awaiting_start ? "wait for transit departure start" : "wait for confirmed exit";
                            auto comparison = std::format(
                                "{} ({}, direct {:.2f}s, release ~{:.2f}s, detour {:.2f}s)",
                                reason, detail, direct, release / 1'000.0, detour->seconds);
                            if (queue) comparison += std::format(" (opposing queue ~{:.2f}s)", queue->delay / 1'000.0);
                            if (orders) comparison += std::format(" (exit order direct/queue/detour {} / {} / {} ms)",
                                orders->direct_first.finish, orders->queue_first.finish, orders->detour.finish);
                            // Для подъезда важно, что занято за свободной частью пути.
                            // Сохраняем тип конфликта и после сравнения с объездом.
                            if (i > old_size && !extended)
                                return GateResult{.granted = true, .reason = std::move(comparison),
                                    .released_nodes = i, .blocking_robot = blocker,
                                    .free_nodes = free_nodes, .block = conflict};
                            // Смена узла или ревизии соседа не даёт нового срока.
                            const auto deadline = keep_deadline ? wait->until : clearance ? clearance->until :
                                timing->tick + std::chrono::milliseconds(static_cast<Time>(budget_ms));
                            // Даже короткий выезд занимает несколько тактов. Запоминаем
                            // команду при первом подтверждении движения в окне старта.
                            const bool confirmed_start = departure_review && !exit_order && same_base &&
                                timing->tick < wait->review->until && state.fresh && state.moving_order &&
                                state.moving_order->map_version == graph.version && reverses_at_boundary(*detour) &&
                                saved_ms > DetourTiming::max_exit_wait && waiting_leaves_exit(owner, confirmed);
                            if (review) review->until = timing->tick;
                            return wait_here({.route_key = old.key, .blocker = blocker, .blocker_key = owner.key,
                                .blocker_reached = owner.reached, .until = wait ? std::min(deadline, wait->until) : deadline,
                                .reason = std::move(comparison),
                                .blocker_order = followed_exit ? exit_order :
                                    (long_reverse_wait || extended || confirmed_start ? state.moving_order : std::nullopt),
                                .confirmed_exit = true, .review = review,
                                .continuation_deadline = continuation_deadline(*detour, owner),
                                .queue = std::move(queue), .parallel_exit = orders.has_value()});
                        };
                        if (keep_waiting()) {
                            if (!waiting_path_opposed || opposed(detour->nodes)) return wait_here(*wait);
                            reason += queue_reason;
                        } else if (expired) {
                            reason += " (wait deadline expired)";
                        } else if (!exit_wait && same_base && (!wait->blocker_order || !observe_peer().moving_order)) {
                            reason += " (peer motion unconfirmed)";
                        } else if (auto preferred = exit_wait || clearance ? std::nullopt :
                                       timed_detour(graph, occupants, by_robot, ids, robot, *detour, *timing);
                                   preferred && geometry_clear(preferred->route)) {
                            auto& route = preferred->route;
                            const auto comparison = std::format("{} (SIPP arrival {:.2f}s, free detour {:.2f}s)",
                                                                reason, route.seconds, detour->seconds);
                            const auto conflict = guard.extend(robot, 1, route.nodes, route.edges);
                            if (!conflict) {
                                if (auto review = review_before_reversing(route)) return std::move(*review);
                                if (route.edges == detour->edges) {
                                    // SIPP вернул тот же свободный объезд. Проверяем короткое ожидание.
                                    if (auto choice = wait_for_exit()) return std::move(*choice);
                                }
                                return {.granted = true, .reason = comparison,
                                        .released_nodes = old_size + route.edges.size(), .detour = std::move(route),
                                        .bypassed_node = bypassed};
                            }

                            const auto holder = std::ranges::find_if(by_robot, [&](const auto& entry) {
                                return ids.at(entry.first) == conflict->owner;
                            });
                            const auto holder_observation = holder == by_robot.end() || preferred->max_wait.count() <= 0
                                ? DetourObservation{} : timing->observe(*holder->second);
                            if (holder_observation.fresh) {
                                const auto approach = std::span(wanted.edges).subspan(old_size - 1, i - old_size);
                                // Подъезд полезен, если SIPP тоже идёт этим путём.
                                // Выдаём только уже проверенную свободную часть до точки ожидания.
                                if (!approach.empty() && approach.size() <= route.edges.size() &&
                                    std::equal(approach.begin(), approach.end(), route.edges.begin())) {
                                    return {true, comparison + " (SIPP chooses the original approach)", i};
                                }
                                // Прогноз описывает выход владельца base. Если
                                // следом ждёт встречный, используем свободный
                                // объезд, который проходит мимо его очереди.
                                if (opposed(route.nodes) && !opposed(detour->nodes)) {
                                    reason += std::format(" (SIPP arrival {:.2f}s)", route.seconds);
                                    reason += queue_reason;
                                } else {
                                    const auto& held = *holder->second;
                                    auto until = timing->tick + preferred->max_wait;
                                    if (wait && wait->blocker_order) until = std::min(until, wait->until);
                                    return wait_here({old.key, holder->first, held.key, held.reached,
                                        until, comparison + " (SIPP waits for confirmed release)",
                                        holder_observation.moving_order,
                                        timing->ready_opposing ? std::move(route.nodes) : std::vector<std::uint32_t>{}});
                                }
                            }
                        }

                        // После пересмотра на развилке допускаем только итоговый State
                        // в пределах прежнего срока. Резерв по-прежнему проверяет BaseGuard.
                        if (!fork_exit) {
                            if (auto review = review_before_reversing(*detour)) return std::move(*review);
                        }
                        if (auto choice = wait_for_exit()) return std::move(*choice);
                        if (!fork_exit) {
                            if (auto review = review_at_boundary()) return std::move(*review);
                        }
                    }
                    if (!guard.extend(robot, 1, detour->nodes, detour->edges)) {
                        return {.granted = true, .reason = std::format("{} (free detour {:.2f}s)", reason, detour->seconds),
                                .released_nodes = old_size + detour->edges.size(), .detour = std::move(detour),
                                .bypassed_node = bypassed};
                    }
                }
                if (!detour && old_size > 1 && grant_window && timing && !wait && !clearance &&
                    node_blocked && !lane_blocked && held_by_blocker != by_robot.end()) {
                    if (auto turn = before_last_fork(*detour_router, *grant_window, wanted, free_nodes,
                                                     *held_by_blocker->second, *timing, free, *can_wait)) {
                        const auto count = turn->released_edges;
                        const auto prefix = std::span(turn->route.nodes).first(count + 1);
                        if (!opposed(prefix) &&
                            !guard.extend(robot, 1, prefix, std::span(turn->route.edges).first(count))) {
                            return {.granted = true,
                                    .reason = std::format("{} (turn at last fork {})", reason, graph.nodes[prefix[1]].id),
                                    .released_nodes = old_size + count, .detour = std::move(turn->route),
                                    .free_nodes = free_nodes, .shorter_tail = true};
                        }
                    }
                }
                if (recheck_cyclic_approach) {
                    // У временного выезда из рабочей точки может быть возврат
                    // из кармана. Пока он в horizon, проверяем и подход к цели
                    // без петли. Пригодность остановки проверит обычная выдача.
                    const auto tail = std::span(wanted.nodes).subspan(old_size - 1);
                    std::set<std::uint32_t> visited;
                    if (std::ranges::any_of(tail, [&](auto n) { return !visited.insert(n).second; })) {
                        const auto approach_edge = [&](std::uint32_t edge, std::uint32_t to) {
                            // Подъезд не должен начинаться с возврата по base.
                            return (old_size == 1 || graph.edges[edge].from != start ||
                                    to != old.nodes[old_size - 2]) && free(edge, to);
                        };
                        const auto stop = [&](std::uint32_t node) {
                            return (!grant_window || !grant_window->is_junction(node)) && (*can_wait)(node);
                        };
                        auto approach = detour_router->approach(start, goal, approach_edge, stop);
                        if (approach) {
                            auto& path = approach->route;
                            const auto count = approach->released_edges;
                            const auto direct = detour_router->path_seconds(std::span(wanted.edges).subspan(old_size - 1));
                            const auto prefix = std::span(path.nodes).first(count + 1);
                            if (path.seconds + DetourTiming::limits.release_margin / 1'000.0 < direct &&
                                !opposed(prefix) && !guard.extend(robot, 1, prefix, std::span(path.edges).first(count))) {
                                return {.granted = true,
                                        .reason = std::format("shorter approach to {} ({:.2f}s, previous {:.2f}s)",
                                                              graph.nodes[prefix.back()].id, path.seconds, direct),
                                        .released_nodes = old_size + count,
                                        .detour = std::move(path), .shorter_tail = true};
                            }
                        }
                    }
                }
                if (i == old_size) {
                    if (keep_waiting()) return wait_here(*wait);
                    // Свободный путь до цели уже проверен выше. Не отменяем
                    // подъезд к слиянию ради возврата к другой занятой дороге.
                    const bool hold = recheck_clear_tail && old_size > 1 && node_blocked &&
                        !lane_blocked && held_by_blocker != by_robot.end() &&
                        clearing_shared_lane(wanted, free_nodes, *held_by_blocker->second);
                    const auto approach_edge = [&](std::uint32_t e, std::uint32_t to) {
                        if (hold && graph.edges[e].from == start && to == old.nodes[old_size - 2]) return false;
                        return free(e, to);
                    };
                    if (auto approach = detour_router->approach(start, goal, approach_edge, outside_corridor)) {
                        const auto count = approach->released_edges;
                        auto& route = approach->route;
                        if (!guard.extend(robot, 1, std::span(route.nodes).first(count + 1),
                                          std::span(route.edges).first(count))) {
                            return {true, std::format("{} (alternative approach to {})",
                                                     reason, graph.nodes[route.nodes[count]].id),
                                    old_size + count, std::move(route)};
                        }
                    }
                }
            }
            GateResult result{i > old_size, std::move(reason), i, {}, {}, std::move(blocker), free_nodes};
            result.block = conflict;
            result = before_fork(std::move(result));
            if (!detour_router || !timing || !timing->branch || !timing->observe || !timing->ready_opposing ||
                !grant_window || timing->waiting || timing->transit_clearance || old.reached + 1 != old_size ||
                !result.granted || result.detour || result.review_at_fork || geometry_blocked) return result;

            // Снимаем состояние каждого владельца один раз за поиск.
            struct Sample { const ProtectedRoute* route; DetourObservation state; };
            std::map<RobotId, Sample> samples;
            const auto release = [&](auto e, auto to, std::string_view avoid) -> std::optional<Time> {
                if (free(e, to)) return 0;
                const auto from = graph.edges[e].from;
                auto owner = guard.owner(resources.node_resource(to));
                const auto lane = guard.owner(resources.lane_resource(e));
                // Габарит на общем узле может перекрывать и выход с него.
                // Его освобождение проверяем по всей подтверждённой base.
                if (!owner && !lane && geometry.edge_blocker(wanted.robot, e))
                    owner = guard.owner(resources.node_resource(from));
                if (!owner || *owner == robot || (lane && *lane != robot && *lane != *owner)) return {};
                auto it = samples.find(*owner);
                if (it == samples.end()) {
                    const auto peer = std::ranges::find_if(issued, [&](auto p) { return ids.at(p->robot) == *owner; });
                    if (peer == issued.end()) return {};
                    it = samples.emplace(*owner, Sample{*peer, timing->observe(**peer)}).first;
                }
                const auto& base = *it->second.route;
                if (base.robot == avoid) return {};
                if (auto other = geometry.edge_blocker(wanted.robot, e); other && *other != base.robot) return {};
                if (auto other = geometry.node_blocker(wanted.robot, to); other && *other != base.robot) return {};
                const auto& state = it->second.state;
                if (!state.moving_order || state.moving_order->map_version != base.version) return {};
                const auto path = std::span(base.nodes).subspan(base.reached);
                const auto clear = DepartureGeometry{graph, occupants}.clear_after(
                    base.robot, path, wanted.robot, std::array{from, to});
                if (!clear || !*clear || *clear > state.confirmed_exit_edges) return {};
                return confirmed_exit_time(base, resources, e, path[*clear - 1], *grant_window, state.confirmed_exit_edges,
                    DetourTiming::state_interval, false, state.fresh && state.progress ? &*state.progress : nullptr);
            };
            return compare_branches(graph, *detour_router, *grant_window, wanted, *timing,
                                    *can_wait, guard, robot, std::move(result), release);
        }
        if (recheck_clear_tail && detour_router && old.reached + 1 == old_size && start != goal) {
            // Сравниваем только остаток от стыка. Выданные рёбра уже проехали.
            // Исходный хвост проверен, поэтому поиск можно ограничить по работе.
            constexpr std::size_t max_expansions = 4'000;
            const auto remaining = std::span(wanted.edges).subspan(old_size - 1);
            const auto seconds = detour_router->path_seconds(remaining);
            auto shorter = detour_router->route(start, std::span(&goal, 1), free, max_expansions);
            // Оба пути свободны. Проверяем, оправдан ли дополнительный возврат.
            const auto worthwhile = [&](const routing::Route& route) {
                const double gain = seconds - route.seconds;
                if (gain <= DetourTiming::limits.release_margin / 1'000.0) return false;

                // Считаем только непрерывный возврат от подтверждённой границы base.
                // После съезда на другую ветку совпадения с прошлым путём не важны.
                std::size_t back = 0;
                while (back < route.edges.size() && back + 1 < old_size &&
                       route.nodes[back + 1] == old.nodes[old_size - 2 - back]) ++back;
                const auto current = std::span(wanted.nodes).subspan(old_size - 1);
                std::size_t common = 0;
                while (common < back && common + 1 < current.size() &&
                       route.nodes[common + 1] == current[common + 1]) ++common;
                if (common == back) return true;

                // Обратные рёбра уже входят в route.seconds. Их цена задаёт
                // только порог смены пути. Выезд из встречной очереди сохраняем.
                const auto extra = std::span(route.edges).subspan(common, back - common);
                const auto threshold = std::min(detour_router->path_seconds(extra),
                                                DetourTiming::max_exit_wait / 1'000.0);
                return gain > threshold || (opposed(current) && !opposed(route.nodes));
            };
            if (shorter && !shorter->edges.empty() && worthwhile(*shorter) &&
                !guard.extend(robot, 1, shorter->nodes, shorter->edges)) {
                return {
                    .granted = true,
                    .reason = std::format("shorter {} {:.2f}s (previous {:.2f}s)",
                                          old_size == 1 ? "departure" : "tail", shorter->seconds, seconds),
                    .released_nodes = old_size + shorter->edges.size(),
                    .detour = std::move(shorter),
                    .shorter_tail = true
                };
            }
        }
        return before_fork({true, {}, wanted.nodes.size()});
    }

    const auto nodes =
        std::span(wanted.nodes).subspan(wanted.reached);
    const auto edges =
        std::span(wanted.edges).subspan(wanted.reached);

    for (auto node : nodes) {
        if (const auto blocker = geometry.node_blocker(wanted.robot, node))
            return {false, std::format("node {} overlaps a released lane of robot {}", graph.nodes[node].id, *blocker),
                    0, {}, {}, std::string(*blocker)};
    }
    for (auto edge : edges) {
        if (const auto blocker = geometry.edge_blocker(wanted.robot, edge))
            return {false, std::format("lane {} overlaps the footprint of robot {}", graph.edges[edge].id, *blocker),
                    0, {}, {}, std::string(*blocker)};
    }
    if (guard.extend(robot, 1, nodes, edges)) {
        return {false, "requested route is occupied"};
    }

    return {true, {}, wanted.nodes.size()};
}

} // namespace traffic
