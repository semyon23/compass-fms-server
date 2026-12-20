#include "traffic/TurnRoutes.hpp"
#include "traffic/GroupPassage.hpp"

namespace traffic {

std::optional<TurnRoutes> TurnRoutes::collect(const GroupTurn& turn, const Bases& held, const Read& read) {
    if (!turn.active || turn.peer || !turn.order || turn.order->sequence.size() < 3) return {};
    const auto& order = *turn.order;
    const auto& owner = turn.route;
    const auto& first = order.sequence.front();
    if (order.map != owner.map || order.version != owner.version || first.robot != turn.leader ||
        first.key != turn.key || order.epoch != turn.epoch) return {};

    // Лидер уже получил проезд. Оставляем его base в held.
    TurnRoutes group;
    bool found = false;
    for (const auto& entry : std::span(order.sequence).subspan(1)) {
        const auto it = held.find(entry.robot);
        if (it == held.end()) return {};
        const auto& base = it->second;
        if (base.key != entry.key || base.map != order.map || base.version != order.version ||
            base.edges.size() < entry.anchor || base.reached > base.edges.size()) return {};
        auto current = read(base);
        if (!current || current->eta < 0 || current->eta >= kForever) return {};
        const auto& path = current->plan;
        // С момента выбора очереди base могла вырасти по тому же пути.
        // Старую границу используем для сверки. Новую — для поиска.
        if (path.key != entry.key || path.robot != entry.robot || path.reached != base.reached ||
            path.nodes.size() != path.edges.size() + 1 || path.edges.size() <= base.edges.size() ||
            entry.edges.empty() || entry.edges.size() > path.edges.size() - entry.anchor ||
            !std::ranges::equal(entry.edges, std::span(path.edges).subspan(entry.anchor, entry.edges.size())))
            return {};
        if (entry.robot == owner.robot) {
            if (found || owner.key != entry.key || owner.reached != base.reached ||
                base.reached != base.edges.size() || current->eta != 0) return {};
            group.subject_ = group.members_.size();
            found = true;
        }
        group.members_.push_back({std::move(*current), base.edges.size()});
    }
    if (!found) return {};
    return group;
}

GrantWindow::PassageEdges TurnRoutes::opposing(std::span<const std::uint32_t> path) const {
    GrantWindow::PassageEdges mask;
    for (std::size_t i = 0; i < members_.size(); ++i) {
        const auto& [a, at] = members_[i];
        if (i != subject_) mask |= opposing_edges_for(path, std::span(a.plan.nodes).subspan(at));
    }
    return mask;
}

AlternativeRequest TurnRoutes::request(const Graph& graph, const routing::Router& router, const Bases& held) const {
    const auto& [a, at] = members_[subject_];
    return {graph, router, held.at(a.plan.robot), a.plan, opposing(std::span(a.plan.nodes).subspan(at))};
}

std::optional<TurnRoutes::Grant> TurnRoutes::select(const RouteScene& scene,
    const AlternativeBatch::Result& paths, const Entries& entries) const {
    if (paths.pending || paths.paths.empty()) return {};
    std::vector<RouteMember> order;
    for (const auto& [a, at] : members_) {
        // Предыдущая группа могла выдать участнику новую base в этом же цикле.
        const auto it = scene.held.find(a.plan.robot);
        if (it == scene.held.end() || it->second.edges.size() != at) return {};
        order.push_back({a.plan, a.eta});
    }
    const auto choice = compare_routes(scene, order, subject_, paths);
    if (!choice.selected) return {};
    const auto& prefix = choice.scores[choice.selected]->preview[subject_];
    const auto count = prefix.edges.size() - members_[subject_].anchor;
    const auto& path = paths.paths[choice.selected - 1];
    // Пересчитываем встречные рёбра именно на новой ветке.
    const auto shared = opposing(path.nodes);
    const auto tail = std::span(path.nodes).first(count + 1);
    // Не обходим чужую очередь. У перекрёстка могут быть разные въезды.
    for (auto node : tail.subspan(1)) {
        const auto [b, e] = entries.equal_range({scene.graph.map_id, scene.graph.nodes[node].id});
        for (auto it = b; it != e; ++it)
            if (std::ranges::none_of(members_, [&](const auto& member) {
                return member.approach.plan.robot == it->second;
            })) return {};
    }
    const auto limit = scene.window.junction_end(tail.first(1), tail, count, count == path.edges.size(),
                                                [count](auto i) { return i == count; }, shared);
    if (limit && *limit != count) return {};
    return Grant{choice.selected - 1, count, shared};
}

std::optional<TurnRoutes::Exit> TurnRoutes::earlier_exit(const AlternativeRequest& q,
    const GrantWindow& window, std::span<const TrafficOccupant> fleet, const DepartureOrder& order,
    std::size_t& budget, const std::function<bool(const routing::Route&, std::size_t)>& admitted) {
    const auto& [graph, router, base, plan, shared] = q;
    const auto at = base.edges.size();
    if (!budget || base.reached != at || plan.reached != at || order.map != graph.map_id ||
        order.version != graph.version || order.sequence.size() < 3 || shared.count() < 2 || !admitted) return {};
    const auto& lead = order.sequence.front();
    const auto end = lead.edges.size();
    if (lead.anchor != at || !lead.matches(plan) || end > GrantWindow::intersection_lookahead ||
        at + end == plan.edges.size()) return {};

    // Сохраняем въезд в полосу. Для поиска исключаем только её последнее ребро.
    auto search = q;
    search.opposing.reset();
    auto last = end;
    while (last && !shared[last - 1]) --last;
    if (last < 2) return {};
    search.opposing.set(last - 1);
    auto batch = RouteAlternatives{}.cycle(std::span(&search, 1), budget);
    budget -= batch.expanded;
    auto& result = batch.results.front();
    if (result.pending || result.paths.empty()) return {}; // Не задерживаем прямую выдачу.
    auto& path = result.paths.front();
    const auto direct = std::span(plan.edges).subspan(at);
    // Съезд сразу с общей полосы. Конец base должен лежать за развилкой.
    const auto fork = std::size_t(std::ranges::mismatch(direct, path.edges).in1 - direct.begin());
    const auto count = fork + 1;
    if (!fork || count >= end || count >= path.edges.size() || !shared[fork - 1] ||
        !shared[fork] || !window.is_junction(path.nodes[fork])) return {};
    const auto extra = 1000 * (path.seconds - router.path_seconds(direct));
    if (extra > passage_tie) return {};
    auto mask = shared;
    for (auto i = fork; i < mask.size(); ++i) mask.reset(i);
    if (window.shared_exit(path.nodes, count, mask, [=](auto i) { return i == count; }) != count)
        return {};

    // Сохраняем исходную дальность расчёта всех соседей, включая будущий шаг.
    const DepartureGeometry scene{graph, fleet};
    const StoppedPassage old{.nodes = std::span(plan.nodes).subspan(at, end + 1),
                             .edges = lead.edges, .robot = lead.robot};
    const StoppedPassage next{.nodes = std::span(path.nodes).first(count + 1),
                              .edges = std::span(path.edges).first(count), .robot = lead.robot};
    Time gain = 0;
    for (const auto& peer : std::span(order.sequence).subspan(1)) {
        std::vector<std::uint32_t> nodes;
        for (auto id : peer.edges) {
            if (id >= graph.edges.size()) return {};
            const auto& e = graph.edges[id];
            if (nodes.empty()) nodes.push_back(e.from);
            if (nodes.back() != e.from) return {};
            nodes.push_back(e.to);
        }
        const auto before = departure_release(window, scene, old, peer.robot, nodes);
        const auto after = departure_release(window, scene, next, peer.robot, nodes);
        if (before == kForever || after > before) return {};
        // Сосед может уже подъезжать. Не отодвигаем его возможный старт.
        const StoppedPassage other{.nodes = nodes, .edges = peer.edges, .robot = peer.robot};
        const auto delay = [&](const auto& leader) {
            Time out, in;
            departure_gap(window, scene, leader, other, out, in);
            return std::max<Time>(0, out - in);
        };
        if (delay(next) > delay(old)) return {};
        gain = std::max(gain, before - after);
    }
    if (!gain || gain <= extra || !admitted(path, count)) return {};
    return Exit{std::move(path), count, mask};
}

} // namespace traffic
