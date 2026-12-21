#include "traffic/RouteEvaluation.hpp"
#include "traffic/GroupPassage.hpp"
#include <algorithm>
#include <cmath>
#include <unordered_map>
#include <unordered_set>

namespace traffic {
namespace {
using Path = std::span<const std::uint32_t>;
struct Passage {
    std::string_view robot;
    Path nodes;
    std::array<Time, GrantWindow::intersection_lookahead + 1> arrival{};
};

Time add(Time a, Time b) { return a + std::min(b, kForever - a); }

// Каждый вариант получает собственный снимок. Фактические base не меняем.
struct Projection {
    const RouteScene& scene;
    std::map<std::string, ProtectedRoute> held{scene.held};
    std::vector<TrafficOccupant> fleet{scene.fleet.begin(), scene.fleet.end()};

    auto issue(const ProtectedRoute& next) const {
        return joint_base_issue(scene.graph, scene.router, fleet, held,
                                std::span(&next, 1), scene.exits);
    }

    // Удаляем только пройденную часть. Корпус и остаток base остаются.
    void advance(const ProtectedRoute& route, std::size_t at) {
        auto& base = held.at(route.robot);
        base = route;
        base.nodes.erase(base.nodes.begin(), base.nodes.begin() + at);
        base.edges.erase(base.edges.begin(), base.edges.begin() + at);
        base.reached = 0;
        auto& r = *std::ranges::find(fleet, base.robot, &TrafficOccupant::robot);
        r.node = scene.graph.nodes[base.nodes.front()].id;
        r.pose.reset();
    }
};

std::optional<RouteScore> evaluate(const RouteScene& s, std::span<const RouteMember> order,
    std::size_t subject, const routing::Route* change) {
    RouteScore score;
    DepartureGeometry geometry{s.graph, s.fleet};
    std::vector<Passage> ahead;
    ProtectedRoute updated; // Пути в ahead должны жить до конца расчёта всей группы.
    std::size_t fork = 0;

    for (std::size_t i = 0; i < order.size(); ++i) {
        const auto& [plan, eta] = order[i];
        const auto found = s.held.find(plan.robot);
        if (found == s.held.end() || !eta || *eta < 0 || *eta >= kForever) return {};
        const auto& base = found->second;
        const auto anchor = base.edges.size();
        if (plan.map != s.graph.map_id || plan.version != s.graph.version ||
            base.key != plan.key || base.reached != plan.reached ||
            base.nodes.size() != anchor + 1 || plan.edges.size() <= anchor ||
            plan.nodes.size() != plan.edges.size() + 1 ||
            !std::ranges::equal(base.nodes, Path(plan.nodes).first(anchor + 1)) ||
            !std::ranges::equal(base.edges, Path(plan.edges).first(anchor))) return {};

        if (change && i == subject) {
            const auto original = Path(plan.edges).subspan(anchor);
            if (change->edges.empty() || change->nodes.size() != change->edges.size() + 1 ||
                change->nodes.front() != base.nodes.back() || change->nodes.back() != plan.nodes.back()) return {};
            fork = std::ranges::mismatch(original, change->edges).in1 - original.begin();
            std::unordered_set<std::uint32_t> seen(base.nodes.begin(), base.nodes.end());
            updated = base;
            updated.terminal_parking = plan.terminal_parking;
            for (auto v : Path(change->nodes).subspan(1)) {
                if (!seen.insert(v).second) return {};
                updated.nodes.push_back(v);
            }
            updated.edges.insert(updated.edges.end(), change->edges.begin(), change->edges.end());
        }
        const auto& candidate = change && i == subject ? updated : plan;
        const auto nodes = Path(candidate.nodes).subspan(anchor);
        const auto edges = Path(candidate.edges).subspan(anchor);

        // Проверяем весь путь до той же цели. Время проезда и штраф считаем отдельно.
        double penalty = 0;
        for (std::size_t e = 0; e < edges.size(); ++e) {
            if (edges[e] >= s.graph.edges.size()) return {};
            const auto& edge = s.graph.edges[edges[e]];
            if (edge.from != nodes[e] || edge.to != nodes[e+1] ||
                edge.to >= s.graph.nodes.size() || edge.max_speed.value_or(1) <= 0) return {};
            penalty += edge.cost;
        }
        if (!std::isfinite(penalty) || penalty < 0 || penalty * 1000 >= kForever) return {};
        const auto drive = s.window.remaining_time(edges, {0, 1.});
        if (i == subject) {
            score.penalty = static_cast<Time>(std::ceil(penalty * 1000));
            score.drive = drive;
        }

        // Сравниваем одно окно выдачи 7в. Одновременные задержки не складываем.
        const auto n = std::min(edges.size(), GrantWindow::intersection_lookahead);
        auto count = n;
        Time release = 0;
        for (const auto& peer : ahead) {
            for (std::size_t e = 0; e < n; ++e) {
                const auto clear = geometry.clear_after(peer.robot, peer.nodes, plan.robot, nodes.subspan(e, 2));
                if (!clear) return {};
                if (!*clear) continue;
                count = std::min(count, e);
                release = std::max(release, add(peer.arrival[*clear], passage_margin));
            }
        }
        auto trial = base;
        trial.nodes.insert(trial.nodes.end(), nodes.begin()+1, nodes.begin()+count+1);
        trial.edges.insert(trial.edges.end(), edges.begin(), edges.begin()+count);
        const auto stop = [&](std::size_t at) {
            const bool final = at == anchor + edges.size();
            if (!final && s.window.is_junction(candidate.nodes[at])) return false;
            // Сосед не должен занять новый путь после удаления старого.
            if (change && i != subject && !final &&
                std::ranges::contains(change->nodes, candidate.nodes[at])) return false;
            return s.can_stop(candidate, at, change ? order[subject].plan.robot : std::string_view{});
        };
        while (trial.edges.size() > anchor && !stop(trial.edges.size())) {
            trial.nodes.pop_back();
            trial.edges.pop_back();
        }
        trial.terminal_parking = plan.terminal_parking && trial.edges.size() == anchor + edges.size();
        auto safe = longest_safe_base(s.graph, s.router, s.fleet, s.held, score.preview, trial, s.exits, stop);
        if (!safe) return {};
        const auto allowed = safe->edges.size() - anchor;
        // Простой начинается на границе проверенного подъезда.
        const auto at = [&](auto k) { return add(*eta, s.window.remaining_time(edges.first(k), {0, 1.})); };
        const auto wait = std::max<Time>(0, release - at(allowed));
        score.waits.push_back(wait);
        score.wait = add(score.wait, wait);
        score.finish = std::max(score.finish, add(add(*eta, drive), wait));
        // Поздняя остановка не задерживает освобождение уже пройденных точек.
        auto& current = ahead.emplace_back(Passage{plan.robot, nodes.first(n + 1)});
        for (std::size_t k = 0; k <= n; ++k)
            current.arrival[k] = add(at(k), k > allowed ? wait : 0);
        // Общего подъезда мало. На новой ветке нужен свободный путь
        // до расчётной остановки. Неизвестный срок блокировки не угадываем.
        if (i == subject)
            score.usable = !change || (allowed > fork && safe->edges.size() == trial.edges.size());
        score.preview.push_back(std::move(*safe));
    }

    if (score.finish >= kForever - score.penalty || score.wait == kForever) return {};
    return score;
}
} // namespace

std::optional<OpposingOrders> preview_opposing_orders(const RouteScene& s,
    const ProtectedRoute& a, const ProtectedRoute& b, const std::string& owner,
    const DetourTiming& timing) {
    if (!s.can_stop || !timing.observe || a.robot == b.robot ||
        owner == a.robot || owner == b.robot || !s.held.contains(owner)) return {};

    // Проверяем исходный снимок до обращения к индексам карты.
    std::unordered_map<std::string_view, std::size_t> index;
    for (const auto& r : s.fleet)
        if (r.robot.empty() || !index.emplace(r.robot, index.size()).second) return {};
    if (joint_base_issue(s.graph, s.router, s.fleet, s.held, {}, s.exits)) return {};
    const auto& moving = s.held.at(owner);
    if (moving.map != s.graph.map_id || moving.reached >= moving.edges.size()) return {};
    std::vector<ProtectedRoute> issued;
    for (const auto& [id, base] : s.held) issued.push_back(base);
    if (!FixedRouteGate{}.check(s.graph, s.fleet, issued, moving).granted ||
        s.fleet[index.at(owner)].stationary) return {};
    const auto state = timing.observe(moving);
    if (!state.moving_order || state.moving_order->map_version != moving.version ||
        !state.confirmed_exit_edges || state.confirmed_exit_edges > moving.edges.size() - moving.reached)
        return {};

    // Оба участника уже у границы base. Прошлые заезды на те же узлы
    // не входят во встречный участок.
    std::array plans{a, b};
    for (const auto& plan : plans) {
        const auto it = s.held.find(plan.robot);
        if (it == s.held.end()) return {};
        const auto& base = it->second;
        if (base.map != s.graph.map_id || plan.map != base.map || plan.version != base.version ||
            plan.key != base.key || base.terminal_parking || plan.reached != base.reached ||
            base.reached != base.edges.size() || plan.edges.size() <= base.reached ||
            plan.nodes.size() != plan.edges.size() + 1 ||
            !std::equal(base.nodes.begin(), base.nodes.end(), plan.nodes.begin()) ||
            !std::equal(base.edges.begin(), base.edges.end(), plan.edges.begin())) return {};
        for (auto k = plan.reached; k < plan.edges.size(); ++k) {
            if (plan.edges[k] >= s.graph.edges.size()) return {};
            const auto& edge = s.graph.edges[plan.edges[k]];
            if (edge.from != plan.nodes[k] || edge.to != plan.nodes[k+1] ||
                edge.max_speed.value_or(1) <= 0) return {};
        }
        if (s.fleet[index.at(plan.robot)].node != s.graph.nodes[base.nodes.back()].id ||
            !s.can_stop(plan, plan.reached, {})) return {};
    }

    const std::array tails{Path(a.nodes).subspan(a.reached), Path(b.nodes).subspan(b.reached)};
    const DepartureGeometry geometry{s.graph, s.fleet};
    OpposingOrders out;
    out.revision = state.moving_order->revision;
    for (std::size_t i = 0; i < plans.size(); ++i) {
        auto& plan = plans[i];
        const auto shared = opposing_edges_for(tails[i], tails[1-i]);
        const auto exit = s.window.shared_exit(tails[i], tails[i].size() - 1, shared,
            [&](auto k) { return s.can_stop(plan, plan.reached + k, {}); });
        if (!exit) return {};
        // Учитываем последний конфликт корпуса с обоими путями, включая выезды.
        const auto clear = geometry.clear_after(owner, Path(moving.nodes).subspan(moving.reached),
                                               plan.robot, tails[i].first(exit + 1));
        if (!clear || !*clear || *clear > state.confirmed_exit_edges) return {};
        out.clear_at = std::max(out.clear_at, moving.reached + *clear);
        const auto end = plan.reached + exit;
        out.exit_at[i] = end;
        plan.terminal_parking = plan.terminal_parking && end == plan.edges.size();
        plan.nodes.resize(end + 1);
        plan.edges.resize(end);
    }

    // Оба порядка начинаются с одного снимка. Меняем только копии.
    const auto check_order = [&](const auto& first, const auto& second) {
        Projection trial{s};
        trial.advance(moving, out.clear_at);
        if (auto why = trial.issue(first)) return why;
        trial.advance(first, first.edges.size());
        return trial.issue(second);
    };
    out.blocked = {check_order(plans[0], plans[1]), check_order(plans[1], plans[0])};
    return out;
}

bool RouteScore::pays_off(const RouteScore& direct) const {
    // Медленный сосед может скрыть цену длинного объезда в общем времени.
    const auto extra = drive + penalty - (direct.drive + direct.penalty);
    return extra <= 0 || extra < std::max(direct.wait - wait, direct.finish - finish);
}

namespace {
// Длительность считаем по графу. Штрафы карты в прогноз освобождения не входят.
struct TailCost {
    Time drive{}, penalty{};
    double metres{};
};

std::optional<TailCost> tail_cost(const RouteScene& s, Path nodes, Path edges) {
    if (edges.empty() || nodes.size() != edges.size() + 1) return {};
    TailCost out;
    double penalty = 0;
    for (std::size_t k = 0; k < edges.size(); ++k) {
        if (edges[k] >= s.graph.edges.size()) return {};
        const auto& edge = s.graph.edges[edges[k]];
        if (edge.from != nodes[k] || edge.to != nodes[k+1] ||
            edge.max_speed.value_or(1) <= 0 || edge.cost < 0) return {};
        out.metres += edge.length;
        penalty += edge.cost;
    }
    if (!std::isfinite(out.metres) || !std::isfinite(penalty) || penalty * 1000 >= kForever) return {};
    out.penalty = static_cast<Time>(std::ceil(penalty * 1000));
    out.drive = s.window.remaining_time(edges, {0, 1.});
    if (add(out.drive, out.penalty) == kForever) return {};
    return out;
}

ProtectedRoute through(ProtectedRoute path, std::size_t end) {
    path.terminal_parking = path.terminal_parking && end == path.edges.size();
    path.edges.resize(end);
    path.nodes.resize(end + 1);
    return path;
}

// На объезде a может ехать сразу. Если пути опять сходятся, b проходит
// общий участок первым. Проверяем место ожидания и оба выезда на копии.
std::optional<Time> detour_wait(const RouteScene& s, const ProtectedRoute& a,
    const ProtectedRoute& b, const ProtectedRoute& owner, const OpposingOrders& orders,
    const routing::Route& via, Time release) {
    const auto peer = through(b, orders.exit_at[1]);
    const auto path = Path(peer.nodes).subspan(b.reached);
    const auto edges = Path(peer.edges).subspan(b.reached);
    const DepartureGeometry geometry{s.graph, s.fleet};
    auto stop = via.edges.size();
    std::size_t clear = 0;
    for (std::size_t k = 0; k < via.edges.size(); ++k) {
        const auto until = geometry.clear_after(b.robot, path, a.robot, Path(via.nodes).subspan(k, 2));
        if (!until) return {}; // b останется на пути объезда.
        if (*until) {
            stop = std::min(stop, k);
            clear = std::max(clear, *until);
        }
    }
    auto alt = s.held.at(a.robot);
    alt.nodes.insert(alt.nodes.end(), via.nodes.begin() + 1, via.nodes.end());
    alt.edges.insert(alt.edges.end(), via.edges.begin(), via.edges.end());
    alt.terminal_parking = a.terminal_parking;
    if (!s.can_stop(alt, alt.edges.size(), a.robot) ||
        !s.can_stop(b, orders.exit_at[1], a.robot)) return {};
    const auto original = Path(a.edges).subspan(a.reached);
    const auto fork = std::ranges::mismatch(original, via.edges).in1 - original.begin();
    while (stop && stop < via.edges.size() && (s.window.is_junction(via.nodes[stop]) ||
           !s.can_stop(alt, a.reached + stop, a.robot))) --stop;
    if (stop <= static_cast<std::size_t>(fork)) return {}; // Доступен только прежний путь.

    Projection trial{s};
    auto approach = through(alt, a.reached + stop);
    if (trial.issue(approach)) return {};
    trial.held.at(a.robot) = std::move(approach);
    trial.advance(owner, orders.clear_at);
    if (trial.issue(peer)) return {};
    if (!clear) return Time{0};
    trial.advance(peer, orders.exit_at[1]);
    if (trial.issue(alt)) return {};

    // Время подъезда перекрывается с движением остальных участников.
    const auto ready = add(release, add(s.window.remaining_time(edges.first(clear), {0, 1.}), passage_margin));
    const auto arrival = s.window.remaining_time(Path(via.edges).first(stop), {0, 1.});
    if (ready == kForever) return {};
    return std::max<Time>(0, ready - arrival);
}
std::optional<PassageSnapshot> checked_passages(
    const RouteScene& s, std::span<const PassageRoute> routes) {
    if (routes.size() < 2 || !s.can_stop) return {};
    auto snapshot = linked_passages(s.graph, routes);
    if (!snapshot) return {};

    // Не смешиваем планы и резервы из разных проходов планировщика.
    for (const auto& r : routes) {
        const auto it = s.held.find(r.base.robot);
        if (it == s.held.end() || it->second != r.base) return {};
    }
    for (const auto& [id, base] : s.held)
        if (base.map == s.graph.map_id && !snapshot->contains(id)) return {};
    return snapshot;
}

LinkedChoice compare_pair(const RouteScene& s, std::span<const PassageRoute> routes,
                          const PassageSnapshot& snapshot) {
    using Pick = LinkedChoice::Pick;
    LinkedChoice out;

    std::array<ProtectedRoute, 2> exit, approach;
    DepartureSchedule schedule;
    const DepartureGeometry geometry{s.graph, s.fleet};
    for (std::size_t i = 0; i < 2; ++i) {
        const auto& base = routes[i].base;
        const auto& plan = routes[i].plan;
        const auto& peer = routes[1-i].base.robot;
        const auto& view = snapshot.at(base.robot);
        const auto robot = std::ranges::find(s.fleet, base.robot, &TrafficOccupant::robot);
        if (base.terminal_parking || base.reached != base.edges.size() || view.sections.empty() ||
            robot == s.fleet.end() || robot->map != base.map ||
            robot->node != s.graph.nodes[base.nodes.back()].id) return {};

        // Сравниваем только общий въезд этой пары. Уже выданный въезд не меняем.
        const auto& section = view.sections.front();
        if (section.first <= base.reached) return {};
        std::size_t last = 0;
        for (const auto& c : section.contacts) {
            if (c.peer != peer) continue;
            if (c.peer_held || (!last && c.at != section.first)) return {};
            last = c.at;
        }
        if (!last) return {};

        // Обоим вариантам нужны одни и те же конечные точки для сравнения.
        const auto stop = [&](std::size_t k) {
            return (k == plan.edges.size() || !s.window.is_junction(plan.nodes[k])) &&
                   s.can_stop(plan, k, {});
        };
        auto end = last + 1;
        while (end < plan.nodes.size() && !stop(end)) ++end;
        if (end == plan.nodes.size()) return {};
        exit[i] = through(plan, end);
        const auto path = Path(plan.nodes).subspan(base.reached);
        const auto count = s.window.stage_before_group(path.first(1), path,
            view.approach_edges, view.approach_edges,
            [&](auto k) { return stop(base.reached + k); });
        approach[i] = through(plan, base.reached + count);
        schedule.drive[i] = s.window.remaining_time(Path(exit[i].edges).subspan(base.reached), {0, 1.});

        // Чужой горизонт не закрывает проезд. Без времени освобождения
        // следующего участка не переносим туда очередь ради местного выигрыша.
        for (const auto& part : view.sections)
            for (const auto& c : part.contacts)
                if (c.peer != peer && c.at >= last) out.downstream.insert(c.peer);
        for (const auto& next : view.future)
            if (next.edge >= last) out.downstream.insert(next.peer);
    }

    // Два подъезда проверяем вместе. У каждого должен быть свой новый участок.
    const auto length = [](const ProtectedRoute& p) { return p.edges.size() - p.reached; };
    const bool both = length(approach[0]) && length(approach[1]) &&
        !joint_base_issue(s.graph, s.router, s.fleet, s.held, approach, s.exits);
    for (std::size_t i = 0; i < 2; ++i) {
        const auto j = 1-i;
        const auto& a = exit[i];
        const auto& b = exit[j];
        Projection trial{s};
        if (trial.issue(a)) continue;
        const auto nodes = Path(a.nodes).subspan(a.reached);
        const auto edges = Path(a.edges).subspan(a.reached);
        const auto clear = geometry.clear_after(a.robot, nodes, b.robot, Path(b.nodes).subspan(b.reached));
        if (!clear || !*clear) continue;
        schedule.release[i][j] = add(s.window.remaining_time(edges.first(*clear), {0, 1.}), passage_margin);

        // Перемещаем лидера только на копии. Новая позиция остаётся занятой.
        auto& direct = out.options[i];
        direct.edges[i] = length(a);
        trial.advance(a, a.edges.size());
        if (trial.issue(b)) continue;
        const std::array order{i, j};
        const auto [finish, wait] = schedule(order);
        if (finish == kForever || wait == kForever) continue;
        direct.cost = LinkedOrder::Cost{finish, wait};

        if (!both) continue;
        // Выезд лидера должен оставаться доступным, пока сосед подъезжает.
        const std::array staged{a, approach[j]};
        if (joint_base_issue(s.graph, s.router, s.fleet, s.held, staged, s.exits)) continue;
        auto parallel = schedule;
        parallel.approach[i][j] = s.window.remaining_time(
            Path(approach[j].edges).subspan(b.reached), {0, 1.});
        const auto [end, idle] = parallel(order);
        auto& together = out.options[Pick::Approach];
        if (!together.cost || PassageScore{end, idle} < PassageScore{together.cost->finish, together.cost->wait}) {
            together.edges = {length(approach[0]), length(approach[1])};
            together.cost = LinkedOrder::Cost{end, idle};
        }
    }

    // Единственный свободный выезд не должен ждать прогноза для занятого.
    const bool a = out.options[0].edges[0], b = out.options[1].edges[1];
    if (!a || !b || !out.downstream.empty()) {
        out.selected = a ? Pick::Original : b ? Pick::Reverse : Pick::Recheck;
        return out;
    }
    // Сначала время выхода пары, затем суммарное ожидание. При близких
    // результатах оставляем исходный порядок. Не складываем допуски.
    Time best = kForever, least = kForever;
    for (const auto& v : out.options)
        if (v.cost) best = std::min(best, v.cost->finish);
    for (const auto& v : out.options)
        if (v.cost && v.cost->finish - best <= passage_tie)
            least = std::min(least, v.cost->wait);
    for (auto pick : {Pick::Original, Pick::Reverse, Pick::Approach}) {
        const auto& v = out.options[pick];
        if (v.cost && v.cost->finish - best <= passage_tie && v.cost->wait - least <= passage_tie) {
            out.selected = pick;
            break;
        }
    }
    return out;
}

} // namespace

LinkedChoice compare_linked_orders(const RouteScene& s, std::span<const PassageRoute> routes) {
    const auto snapshot = checked_passages(s, routes);
    return snapshot ? compare_pair(s, routes.first(2), *snapshot) : LinkedChoice{};
}

bool LinkedTurn::fits(const ProtectedRoute& offer) const {
    return offer.robot == limit.robot && offer.key == limit.key && offer.map == limit.map &&
        offer.version == limit.version && offer.reached == limit.reached &&
        offer.reached < offer.nodes.size() && offer.nodes.size() == offer.edges.size() + 1 &&
        offer.nodes.size() >= limit.nodes.size() && offer.edges.size() >= limit.edges.size() &&
        std::equal(limit.nodes.begin(), limit.nodes.end(), offer.nodes.begin()) &&
        std::equal(limit.edges.begin(), limit.edges.end(), offer.edges.begin());
}

LinkedTurns linked_turns(const RouteScene& s, std::span<const PassageRoute> routes,
                         std::span<const LinkedReady> ready) {
    LinkedTurns turns;
    if (ready.size() < 2) return turns;
    const auto snapshot = checked_passages(s, routes);
    if (!snapshot) return turns;
    std::map<std::string_view, const PassageRoute*> paths;
    for (const auto& r : routes) paths.emplace(r.base.robot, &r);

    // У обоих один ближайший вход и одно направление. Третья заявка на
    // этот вход оставляет решение обычной групповой очереди.
    std::map<std::string_view, std::size_t> index;
    for (std::size_t i = 0; i < ready.size(); ++i)
        if (!paths.contains(ready[i].robot) || !index.emplace(ready[i].robot, i).second) return {};
    const auto partner = [&](const PassageRoute& route) -> std::string_view {
        const auto& sections = snapshot->at(route.base.robot).sections;
        if (sections.empty()) return {};
        const auto& first = sections.front();
        std::string_view peer;
        for (const auto& contact : first.contacts) {
            if (contact.at != first.first) break;
            if (!contact.following || contact.opposing || contact.peer_held || !peer.empty()) return {};
            peer = contact.peer;
        }
        return peer;
    };
    for (std::size_t i = 0; i < ready.size(); ++i) {
        const auto& a = *paths.at(ready[i].robot);
        const auto found = index.find(partner(a));
        if (found == index.end() || found->second <= i) continue;
        const auto& other = ready[found->second];
        if (other.priority != ready[i].priority || other.score != ready[i].score) continue;
        const auto& b = *paths.at(other.robot);
        if (partner(b) != a.base.robot) continue;
        const auto entry = [&](const auto& p) {
            return p.plan.nodes[snapshot->at(p.base.robot).sections.front().first];
        };
        if (entry(a) != entry(b)) continue;
        const std::array pair{a, b};
        const auto choice = compare_pair(s, pair, *snapshot);
        if (choice.selected == LinkedChoice::Recheck) continue;
        const auto& edges = choice.options[choice.selected].edges;
        for (std::size_t k = 0; k < pair.size(); ++k) {
            const auto& r = pair[k];
            turns.emplace(r.base.robot, LinkedTurn{pair[1-k].base.robot, entry(a),
                through(r.plan, r.base.reached + edges[k]), choice.selected == LinkedChoice::Approach});
        }
    }
    return turns;
}

std::optional<bool> linked_preference(const LinkedTurns& turns, const ProtectedRoute& first,
                                      const ProtectedRoute& other) {
    const auto a = turns.find(first.robot), b = turns.find(other.robot);
    if (a == turns.end() || b == turns.end() || a->second.peer != other.robot ||
        b->second.peer != first.robot || a->second.approach || b->second.approach ||
        !a->second.fits(first) || !b->second.fits(other)) return {};
    // Укороченный подъезд никому не уступает въезд, до которого он не доходит.
    const auto enters = [&](const auto& route) {
        return std::ranges::contains(Path(route.nodes).subspan(route.reached + 1), a->second.entry);
    };
    if (!enters(first) || !enters(other)) return {};
    return b->second.moves();
}

bool linked_approach_after(const LinkedTurns& turns, const ProtectedRoute& issued,
                           const ProtectedRoute& next) {
    const auto a = turns.find(issued.robot), b = turns.find(next.robot);
    return a != turns.end() && b != turns.end() && a->second.approach && b->second.approach &&
        a->second.peer == next.robot && b->second.peer == issued.robot &&
        a->second.limit == issued && b->second.limit == next;
}

OpposingChoice compare_opposing_routes(const RouteScene& s, const ReadyPassage& a,
    const ReadyPassage& b, const std::string& owner, const DetourTiming& timing,
    const routing::Route& via) {
    using Pick = OpposingChoice::Pick;
    OpposingChoice out;
    out.orders = preview_opposing_orders(s, a.path, b.path, owner, timing);
    const auto& orders = out.orders;
    if (!orders) return out;
    const auto& moving = s.held.at(owner);
    const auto leaving = Path(moving.edges).subspan(moving.reached, orders->clear_at - moving.reached);
    out.release = add(s.window.remaining_time(leaving, {0, 1.}), DetourTiming::limits.release_margin);
    const auto cost = [&](const ProtectedRoute& r) {
        return tail_cost(s, Path(r.nodes).subspan(r.reached), Path(r.edges).subspan(r.reached));
    };
    const auto direct = cost(a.path), other = cost(b.path);
    if (!direct || !other || out.release == kForever) return out;

    // Сравниваем остатки до тех же двух целей. Путь b одинаков во всех вариантах.
    const auto score = [&](TailCost route, std::array<Time, 2> wait) -> std::optional<RouteScore> {
        RouteScore r;
        r.drive = route.drive;
        r.penalty = route.penalty;
        r.waits.assign(wait.begin(), wait.end());
        r.wait = add(wait[0], wait[1]);
        r.finish = std::max(add(route.drive, wait[0]), add(other->drive, wait[1]));
        if (r.wait == kForever || add(r.finish, r.penalty) == kForever) return {};
        r.usable = true;
        return r;
    };
    const auto segment = [&](const ProtectedRoute& r, auto i) {
        const auto n = orders->exit_at[i] - r.reached;
        return StoppedPassage{.nodes = Path(r.nodes).subspan(r.reached, n + 1), .ready = true,
            .edges = Path(r.edges).subspan(r.reached, n), .robot = r.robot};
    };
    const std::array paths{segment(a.path, 0), segment(b.path, 1)};
    const DepartureGeometry geometry{s.graph, s.fleet};
    for (std::size_t i = 0; i < 2; ++i) {
        if (!orders->can_lead(i)) continue;
        const auto& peer = paths[1-i];
        const auto clear = departure_release(s.window, geometry, paths[i], peer.robot, peer.nodes);
        std::array waits{out.release, out.release};
        waits[1-i] = add(out.release, clear);
        out.first[i] = score(*direct, waits);
    }
    std::array group{
        PassageTiming{0, 0, a.rank, out.first[0].has_value(), a.credit},
        PassageTiming{0, 0, b.rank, out.first[1].has_value(), b.credit}};
    if (out.first[0] && out.first[1]) {
        for (std::size_t i = 0; i < 2; ++i)
            group[i].saved_wait = out.first[1-i]->waits[i] - out.first[i]->waits[i];
    }
    auto first = rank_passage_orders(group, [&](auto sequence) {
        const auto& r = *out.first[sequence.front()];
        return PassageScore{r.finish, r.wait};
    });
    // При полном равенстве результат не зависит от порядка обхода роботов.
    if (out.first[0] && out.first[1] && a.rank == b.rank && b.path.key < a.path.key &&
        out.first[0]->finish == out.first[1]->finish && out.first[0]->wait == out.first[1]->wait)
        first = 1;
    if (first) out.selected = *first == 0 ? Pick::AFirst : Pick::BFirst;

    const auto around = tail_cost(s, via.nodes, via.edges);
    if (!around || via.nodes.front() != a.path.nodes[a.path.reached] ||
        via.nodes.back() != a.path.nodes.back()) return out;
    // Возврат по уже пройденным рёбрам входит в цену. Петлю внутри нового пути исключаем.
    std::unordered_set<std::uint32_t> seen;
    for (auto v : via.nodes) if (!seen.insert(v).second) return out;
    out.extra_metres = around->metres - direct->metres;
    const auto wait = detour_wait(s, a.path, b.path, moving, *orders, via, out.release);
    if (!wait) return out;
    out.detour = score(*around, {*wait, out.release});
    if (!out.detour) return out;
    // При близких результатах сохраняем текущий путь. Длинный объезд
    // должен окупиться даже тогда, когда финиш группы определяет сосед.
    const auto total = [](const RouteScore& r) { return GroupTurn::Cost{r.finish + r.penalty, r.wait}; };
    if (!first || (out.detour->pays_off(*out.first[*first]) &&
                   total(*out.detour).beats(total(*out.first[*first]))))
        out.selected = Pick::Detour;
    return out;
}

std::optional<GroupTurn> opposing_turn(const RouteScene& s, const ReadyPassage& a,
    const ReadyPassage& b, const GateResult& gate, const DetourTiming& timing,
    const DetourWait* peer_wait) {
    using Pick = OpposingChoice::Pick;
    using std::chrono::milliseconds;
    if (!gate.granted || !gate.detour || gate.wait || gate.shorter_tail || timing.transit_clearance ||
        !gate.bypassed_node || *gate.bypassed_node <= a.path.reached ||
        *gate.bypassed_node >= a.path.nodes.size()) return {};

    // Учитываем время, которое оба робота уже провели на своих границах.
    // Действующий срок можно сократить, но нельзя начать отсчёт заново.
    const auto waited = std::max(a.rank.wait_ms, b.rank.wait_ms);
    if (waited >= static_cast<std::uint64_t>(GroupTurn::max_wait)) return {};
    auto until = timing.tick + milliseconds(std::min(DetourTiming::max_exit_wait,
        GroupTurn::max_wait - static_cast<Time>(waited)));
    const auto limit = [&](const DetourWait* wait, const ProtectedRoute& path) {
        if (!wait || wait->route_key != path.key) return;
        until = std::min(until, wait->until);
        if (wait->continuation_deadline) until = std::min(until, *wait->continuation_deadline);
    };
    limit(timing.waiting, a.path);
    limit(peer_wait, b.path);
    if (until <= timing.tick) return {};

    // На свободном объезде blocker может быть пустым. Ищем владельца
    // первого занятого узла только в непройденной части реальных base.
    const auto node = a.path.nodes[*gate.bypassed_node];
    const ProtectedRoute* front = nullptr;
    for (const auto& [id, base] : s.held) {
        if (id == a.path.robot || base.map != a.path.map || base.reached >= base.nodes.size() ||
            !std::ranges::contains(Path(base.nodes).subspan(base.reached), node)) continue;
        if (front) return {};
        front = &base;
    }
    if (!front || front->robot == b.path.robot ||
        (!gate.blocking_robot.empty() && gate.blocking_robot != front->robot)) return {};

    const auto choice = compare_opposing_routes(s, a, b, front->robot, timing, *gate.detour);
    if (!choice.orders || choice.selected == Pick::Detour) return {};
    const auto& orders = *choice.orders;
    const bool review = choice.selected == Pick::Recheck;
    // Отказ из-за неполных данных не означает, что надо держать очередь.
    if (review && !std::ranges::all_of(orders.blocked, [&](const auto& why) {
            return why == JointBaseIssue{JointBaseIssue::NoExit, front->robot};
        })) return {};

    GroupTurn turn;
    turn.route = through(a.path, orders.exit_at[0]);
    if (choice.selected == Pick::BFirst) turn.peer = through(b.path, orders.exit_at[1]);
    const auto tail = [](const auto& p) { return Path(p.nodes).subspan(p.reached); };
    turn.shared = opposing_edges_for(tail(turn.first()), tail(turn.peer ? a.path : b.path));
    turn.leader = front->robot;
    turn.key = front->key;
    turn.leave = orders.clear_at;
    turn.exit_node = front->nodes[turn.leave];
    turn.terminal_exit = front->terminal_parking && turn.leave == front->edges.size();
    turn.revision = orders.revision;
    turn.until = until;
    turn.yielding = turn.participants = {b.path.key};
    std::string departure;
    if (review) {
        const auto exit = std::ranges::find(s.exits, front->key, &RequiredDeparture::arrival_key);
        if (exit == s.exits.end() || exit->next.robot != front->robot || exit->next.key.empty()) return {};
        departure = exit->next.key;
    }
    turn.pair.emplace(a.path, b.path, *front, std::move(departure));
    return turn;
}

RouteChoice compare_routes(const RouteScene& s, std::span<const RouteMember> order,
                           std::size_t subject, const AlternativeBatch::Result& alternatives) {
    RouteChoice out;
    if (order.size() < 2 || subject >= order.size() ||
        !s.can_stop || alternatives.paths.size() > 2) return out;
    out.scores.push_back(evaluate(s, order, subject, nullptr));
    if (!out.scores.front() || alternatives.pending) return out;
    for (const auto& route : alternatives.paths) {
        out.scores.push_back(evaluate(s, order, subject, &route));
        auto& next = out.scores.back();
        if (!next) continue;
        const auto& direct = *out.scores.front();
        next->usable &= next->pays_off(direct);
        // Сосед, который мог продолжить движение, не должен потерять выезд.
        for (std::size_t i = 0; i < order.size(); ++i) {
            if (i == subject) continue;
            const auto old = s.held.at(order[i].plan.robot).edges.size();
            if (direct.preview[i].edges.size() > old && next->preview[i].edges.size() == old)
                next->usable = false;
        }
    }

    // Сначала время группы с учётом цены пути. В пределах секунды сравниваем простой.
    // При близких результатах оставляем текущий маршрут.
    Time best = kForever, least = kForever;
    for (const auto& x : out.scores)
        if (x && x->usable) best = std::min(best, x->finish + x->penalty);
    const auto close = [&](const auto& x) {
        return x && x->usable && x->finish + x->penalty - best <= passage_tie;
    };
    for (const auto& x : out.scores)
        if (close(x)) least = std::min(least, x->wait);
    for (std::size_t i = 0; i < out.scores.size(); ++i) {
        const auto& x = out.scores[i];
        if (close(x) && x->wait - least <= passage_tie) {
            out.selected = i;
            break;
        }
    }
    return out;
}
} // namespace traffic
