#include "traffic/RouteEvaluation.hpp"
#include "traffic/GroupPassage.hpp"
#include <cmath>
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

bool RouteScore::pays_off(const RouteScore& direct) const {
    // Медленный сосед может скрыть цену длинного объезда в общем времени.
    const auto extra = drive + penalty - (direct.drive + direct.penalty);
    return extra <= 0 || extra < std::max(direct.wait - wait, direct.finish - finish);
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
