#include "traffic/DepartureComparison.hpp"

namespace traffic {
namespace {
using Order = std::span<const std::size_t>;
using Paths = std::span<const StoppedPassage>;
using Trial = std::optional<DepartureEstimate>;

// Сравниваем одни и те же конечные точки. За проверенной границей лежит horizon.
std::vector<StoppedPassage> checked_paths(Paths stops, const PassageExit& first, Order order) {
    if (order.size() < 2 || order.size() > max_passage_group || order.size() != stops.size() ||
        order.front() != first.member || first.member >= stops.size() ||
        first.edges != first.checked_edges[first.member]) return {};

    std::vector<StoppedPassage> paths(stops.begin(), stops.end());
    std::array<bool, max_passage_group> seen{};
    for (auto i : order) {
        if (i >= paths.size() || std::exchange(seen[i], true)) return {};
        auto& p = paths[i];
        const auto n = first.checked_edges[i];
        if (!p.ready || !n || n > p.edges.size() || p.nodes.size() != p.edges.size() + 1) return {};
        p.nodes = p.nodes.first(n + 1);
        p.edges = p.edges.first(n);
    }
    return paths;
}

Trial estimate(const DepartureSchedule& schedule, Order order, Order lengths) {
    DepartureEstimate result;
    const auto [finish, wait] = schedule.evaluate(order, result.wait);
    if (finish >= kForever || wait >= kForever) return {};
    result.order.assign(order.begin(), order.end());
    result.initial_edges.assign(lengths.begin(), lengths.end());
    result.last_exit = finish;
    result.total_wait = wait;
    return result;
}

// Сначала сохраняем действующее право первого проезда. Не обходим старшего,
// которому уже пришлось пропустить соседа с тем же приоритетом.
bool may_precede(const PassageTiming& lead, const PassageTiming& peer) {
    if (!lead.credit || !peer.credit || lead.rank.score != peer.rank.score ||
        lead.credit->priority != peer.credit->priority) return false;
    const auto age = [](const PassageTiming& bid) {
        return std::tuple{bid.credit->passed, bid.credit->returning, bid.rank.wait_ms};
    };
    return !lead.credit->passed || age(peer) >= age(lead);
}

// Для каждого другого первого сохраняем лучший порядок остальных.
// При равенстве двух оценок оставляем исходный порядок остальных.
Trial alternate(const DepartureSchedule& schedule, Paths paths, Order current, std::size_t first) {
    std::vector<std::size_t> lengths(paths.size());
    lengths[first] = paths[first].edges.size();
    std::vector<std::size_t> order(current.begin(), current.end());
    const auto at = std::ranges::find(order, first);
    std::rotate(order.begin(), at, at + 1);
    auto best = schedule(order);
    auto chosen = order;
    auto rest = std::span(order).subspan(1);
    std::ranges::sort(rest);
    do {
        const auto score = schedule(order);
        if (score < best) {
            best = score;
            chosen = order;
        }
    } while (std::next_permutation(rest.begin(), rest.end()));
    return estimate(schedule, chosen, lengths);
}

// Остановка на чужом пути может перенести затор на следующий узел.
// Проверяем и точку остановки, и габариты относительно всей полосы.
bool clear_stop(const DepartureGeometry& scene, Paths paths, std::size_t i, std::size_t end) {
    const auto& p = paths[i];
    const auto shared = [&](auto e) { return e >= p.shared.size() || p.shared[e]; };
    if (!GrantWindow::opposing_stop_allowed(end, p.edges.size(), false, shared)) return false;
    for (const auto& peer : paths) {
        if (&peer == &p) continue;
        // nullopt означает, что даже после последнего ребра путь не освободится.
        if (!scene.clear_after(p.robot, p.nodes.first(end + 1), peer.robot, peer.nodes)) return false;
    }
    return true;
}

struct ShortBase {
    const GrantWindow& window;
    const DepartureGeometry& scene;
    Paths paths;
    Order order;
    const DepartureChecks& checks;
    DepartureComparison& result;

    // Подъезд соседа не должен мешать продолжению движения предшественников.
    bool independent(std::size_t i, std::size_t end) const {
        const auto& p = paths[i];
        for (auto j : order) {
            if (j == i) break;
            const auto& before = paths[j];
            if (scene.clear_after(before.robot, before.nodes, p.robot, p.nodes.first(end + 1)) != 0)
                return false;
        }
        return true;
    }

    // Добавляем по одному подъезду в принятой очередности. При отказе пробуем
    // предыдущую точку, не меняя уже согласованные границы.
    void approach(std::vector<std::size_t>& lengths, std::size_t i) const {
        const auto& p = paths[i];
        const auto n = p.edges.size();
        lengths[i] = window.stage_before_group(p.nodes.first(1), p.nodes, n, n, [&](auto end) {
            if (!independent(i, end) || !clear_stop(scene, paths, i, end)) return false;
            if (end < n && !checks.can_hold(i, end)) return false;
            lengths[i] = end;
            const bool safe = checks.together(lengths);
            if (!safe) ++result.joint_refusals;
            lengths[i] = 0;
            return safe;
        });
    }

    Trial evaluate(DepartureSchedule schedule, std::size_t end) const {
        const auto lead = order.front();
        if (!clear_stop(scene, paths, lead, end) || !checks.can_hold(lead, end)) return {};
        ++result.usable_stops;
        std::vector<std::size_t> lengths(paths.size());
        lengths[lead] = end;
        bool parallel = false;
        for (auto i : order.subspan(1)) {
            approach(lengths, i);
            if (!lengths[i]) continue;
            parallel = true;
            const auto drive = window.remaining_time(paths[i].edges.first(lengths[i]), {0, 1.0});
            for (auto j : order) {
                if (i == j) break;
                schedule.approach[j][i] = drive;
            }
        }
        // Время всего пути остаётся прежним. Из простоя вычитаем только
        // движение до проверенной точки. Повторную остановку учитываем.
        return parallel ? estimate(schedule, order, lengths) : Trial{};
    }

    void compare(const DepartureSchedule& schedule) const {
        auto& best = result.shorter;
        if (!checks.can_hold || !checks.together) return;
        // При равной оценке оставляем более длинную безопасную base.
        for (auto end = paths[order.front()].edges.size() - 1; end > 0; --end) {
            auto next = evaluate(schedule, end);
            if (!next) continue;
            if (!best || PassageScore{next->last_exit, next->total_wait} <
                         PassageScore{best->last_exit, best->total_wait})
                best = std::move(next);
        }
    }
};
} // namespace

std::optional<DepartureComparison> compare_departures(
    const GrantWindow& window, const DepartureGeometry& scene, std::span<const PassageTiming> bids,
    Paths stopped, const PassageExit& first, Order order, const DepartureChecks& checks) {
    if (bids.size() != stopped.size()) return {};
    // У пары с отдельным подъездом first_stopped_pair возвращает только
    // первого. Второй известен однозначно. Для трёх и более порядок обязателен.
    std::array<std::size_t, 2> pair{};
    if (order.empty() && stopped.size() == 2 && first.member < 2) {
        pair = {first.member, 1 - first.member};
        order = pair;
    }
    const auto paths = checked_paths(stopped, first, order);
    const auto schedule = departure_schedule(window, scene, paths, DepartureScope::CheckedPath);
    if (!schedule) return {};
    std::vector<std::size_t> lengths(paths.size());
    lengths[first.member] = first.edges;
    auto current = estimate(*schedule, order, lengths);
    if (!current) return {};

    DepartureComparison result{std::move(*current), {}, {}};
    ShortBase{window, scene, paths, order, checks, result}.compare(*schedule);
    for (auto peer : order.subspan(1)) {
        if (!may_precede(bids[first.member], bids[peer])) continue;
        if (auto other = alternate(*schedule, paths, order, peer))
            result.other_first.push_back(std::move(*other));
    }
    return result;
}

} // namespace traffic
