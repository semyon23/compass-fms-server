#include "traffic/RouteAlternatives.hpp"
#include <algorithm>
#include <deque>

namespace traffic {

RouteAlternatives::Search::Search(const Key& k) {
    // Нулевые метки не позволяют вернуться на уже выданный путь.
    for (auto v : k.prefix) best.emplace(v, Label{});
    frontier.emplace(0., k.prefix.back());
}

// Один вызов извлекает ровно один узел. Следующий вызов продолжает ту же волну.
void RouteAlternatives::Search::expand(const Key& k, const routing::Router& router) {
    const auto [time, u] = *frontier.begin();
    frontier.erase(frontier.begin());
    if (u == k.goal) {
        auto& p = path.emplace();
        p.seconds = time;
        for (auto v = u; v != k.prefix.back(); v = best.at(v).parent) {
            p.nodes.push_back(v);
            p.edges.push_back(best.at(v).edge);
        }
        p.nodes.push_back(k.prefix.back());
        std::ranges::reverse(p.nodes);
        std::ranges::reverse(p.edges);
        frontier.clear();
    } else {
        router.each_exit(u, [&](Id edge, Id v, double seconds) {
            // Параллельные рёбра между теми же точками не дают объезда.
            if (u == k.from && v == k.to) return;
            const auto cost = time + seconds;
            auto [it, fresh] = best.try_emplace(v);
            if (!fresh && it->second.seconds <= cost) return;
            if (!fresh) frontier.erase({it->second.seconds, v});
            it->second = {cost, u, edge};
            frontier.emplace(cost, v);
        });
    }
    if (frontier.empty()) decltype(best){}.swap(best);
}

AlternativeBatch RouteAlternatives::cycle(std::span<const AlternativeRequest> requests,
                                           std::size_t budget) {
    AlternativeBatch batch;
    batch.results.resize(requests.size());
    std::map<Key, Search> active;
    struct Job { const Key* key; Search* search; const routing::Router* router; };
    std::deque<Job> queue;
    std::vector<std::pair<std::size_t, Search*>> answers;

    for (std::size_t i = 0; i < requests.size(); ++i) {
        const auto& [graph, router, base, plan, mask] = requests[i];
        const auto anchor = base.edges.size();
        // При сохранении из UI граф получает версию уже после построения Router.
        if (mask.none() || base.map != graph.map_id || base.version != graph.version ||
            base.map != plan.map || base.version != plan.version || base.robot != plan.robot ||
            base.key != plan.key || base.terminal_parking || base.reached > anchor ||
            base.nodes.size() != anchor + 1 || plan.nodes.size() != plan.edges.size() + 1 ||
            plan.reached > anchor || plan.edges.size() <= anchor ||
            !std::ranges::equal(base.nodes, std::span(plan.nodes).first(anchor + 1)) ||
            !std::ranges::equal(base.edges, std::span(plan.edges).first(anchor)) ||
            std::ranges::contains(base.nodes, plan.nodes.back())) continue;

        // Только первый непрерывный встречный участок в окне выдачи.
        const auto tail = std::span(plan.nodes).subspan(anchor);
        const auto n = std::min(tail.size() - 1, GrantWindow::intersection_lookahead);
        std::size_t first = 0;
        while (first < n && !mask[first]) ++first;
        if (first == n) continue;
        auto last = first;
        while (last + 1 < n && mask[last + 1]) ++last;
        auto add = [&](std::size_t j) {
            Key k{router.network_id(), graph.version, base.nodes, tail.back(), tail[j], tail[j + 1]};
            auto it = active.find(k);
            if (it == active.end()) {
                auto old = cache_.extract(k);
                it = old.empty() ? active.try_emplace(k, k).first : active.insert(std::move(old)).position;
                if (!it->second.last) it->second.last = ++turn_;
                if (!it->second.frontier.empty()) queue.push_back({&it->first, &it->second, &router});
            }
            answers.emplace_back(i, &it->second);
        };
        // За границей обзора конец участка пока не известен.
        if (last != first && !(last + 1 == n && tail.size() > n + 1 && mask[n])) add(last);
        add(first);
    }
    cache_.swap(active);
    // Впереди тот, кто дольше не получал ход. Порядок роботов в снимке может меняться.
    std::ranges::stable_sort(queue, {}, [](const Job& j) { return j.search->last; });
    while (!queue.empty() && batch.expanded < std::min(limit, budget)) {
        auto job = queue.front();
        queue.pop_front();
        job.search->expand(*job.key, *job.router);
        job.search->last = ++turn_;
        ++batch.expanded;
        if (!job.search->frontier.empty()) queue.push_back(job);
    }
    for (auto [i, search] : answers) {
        auto& out = batch.results[i];
        out.pending |= !search->frontier.empty();
        if (search->path && (out.paths.empty() || out.paths.front().edges != search->path->edges))
            out.paths.push_back(*search->path);
    }
    return batch;
}

} // namespace traffic
