#include "traffic/DepartureQueue.hpp"
#include "traffic/RouteTail.hpp"

namespace traffic {
namespace {
using Paths = std::span<const StoppedPassage>;
using Choice = DepartureComparison::Choice;

std::optional<Time> available_at_base(const GrantWindow& window, const QueueRequest& q) {
    const auto& base = q.base;
    const auto& motion = q.observation;
    if (base.reached == base.edges.size())
        return motion.boundary_state_ms ? std::optional<Time>{0} : std::nullopt;
    const auto left = std::span(base.edges).subspan(base.reached);
    if (!motion.fresh || !motion.progress || motion.confirmed_exit_edges != left.size() ||
        motion.moving_order != DetourOrder{base.version, q.revision}) return {};
    return window.confirmed_approach_time(left, *motion.progress, DetourTiming::now);
}

// Для прогноза проверяем, что проезду мешает именно ведущий. Удаляем его
// только из пробной копии. Реальный резерв нельзя снять по расчётному времени.
bool blocked_only_by(const DepartureGeometry& scene, std::span<const ProtectedRoute> held,
                     const ProtectedRoute& trial, std::string_view leader) {
    const FixedRouteGate gate;
    const auto blocked = gate.check(scene.graph, scene.fleet, held, trial);
    if (blocked.granted || blocked.blocking_robot != leader) return false;
    std::vector<TrafficOccupant> fleet;
    std::vector<ProtectedRoute> bases;
    const auto other = [leader](const auto& item) { return item.robot != leader; };
    std::ranges::copy_if(scene.fleet, std::back_inserter(fleet), other);
    std::ranges::copy_if(held, std::back_inserter(bases), other);
    return gate.check(scene.graph, fleet, bases, trial).granted;
}

// До первого отвода ведомый должен ехать именно за ведущим. Остановка
// в общей полосе или на перекрёстке не считается освобождением.
std::optional<std::size_t> first_exit(const GrantWindow& window, const QueueRequest& q,
                                      Paths group, std::size_t lead) {
    const auto& p = q.wanted;
    const auto anchor = q.base.edges.size();
    const auto end = std::min(p.edges.size(), anchor + GrantWindow::intersection_lookahead);
    const auto front = group[lead].nodes;
    bool follows = false;
    for (auto k = anchor; k < end; ++k) {
        if (p.nodes[k] == front[0] && p.nodes[k + 1] == front[1]) follows = true;
        const auto node = p.nodes[k + 1];
        if (window.is_junction(node) || std::ranges::any_of(group, [node](const auto& member) {
            return std::ranges::contains(member.nodes, node);
        })) continue;
        if (!q.can_hold(node)) continue;
        // Есть независимая остановка до ведущего. Пока учитываем только
        // роботов, которые не могут получить свой следующий проезд без него.
        if (!follows) return {};
        return k + 1;
    }
    return {};
}

struct QueueDelay {
    std::size_t leader;
    Time available, drive;
    DepartureSchedule::Times before{}, after{};

    // Ищем окно между уже рассчитанными проездами. При пересечении двух
    // интервалов ждём до конца последнего, не складывая обе задержки.
    bool include(DepartureEstimate& trial) const {
        for (auto i : trial.order)
            if (trial.wait[i] >= kForever - before[i]) return false;
        auto start = std::max(available, trial.wait[leader] + before[leader]);
        auto order = trial.order;
        const auto until = [&](auto i) { return trial.wait[i] + before[i]; };
        std::ranges::sort(order, {}, until);
        for (auto i : order) {
            if (!before[i] || start >= until(i)) continue;
            if (start > trial.wait[i] - after[i]) start = until(i);
        }
        const auto wait = start - available;
        if (start >= kForever - drive || wait >= kForever - trial.total_wait) return false;
        trial.following_wait += wait;
        trial.total_wait += wait;
        trial.following_exit = std::max(trial.following_exit, start + drive);
        return true;
    }
};

std::optional<QueueDelay> delay(const GrantWindow& window, const DepartureGeometry& scene,
    Paths group, const PassageExit& first, const QueueApproach& q) {
    const auto& path = q.path;
    if (q.leader >= group.size() || q.available_ms < 0 || q.available_ms >= kForever) return {};
    const auto cost = tail_cost(scene.graph, window, path.nodes, path.edges);
    if (!cost) return {};
    const StoppedPassage tail{.nodes=path.nodes, .ready=true, .edges=path.edges, .robot=path.robot};
    QueueDelay result{q.leader, q.available_ms, cost->drive};
    for (std::size_t i = 0; i < group.size(); ++i) {
        auto p = group[i];
        const auto n = first.checked_edges[i];
        if (!n || n > p.edges.size() || n >= p.nodes.size()) return {};
        p.nodes = p.nodes.first(n + 1);
        p.edges = p.edges.first(n);
        result.before[i] = departure_release(window, scene, p, tail.robot, tail.nodes);
        result.after[i] = departure_release(window, scene, tail, p.robot, p.nodes);
        if (result.before[i] >= kForever || result.after[i] >= kForever) return {};
    }
    if (!result.before[q.leader]) return {};
    return result;
}

bool independent(const DepartureGeometry& scene, std::span<const QueueApproach> following) {
    for (const auto& a : following) {
        for (const auto& b : following) {
            if (&a == &b) continue;
            if (scene.clear_after(a.path.robot, a.path.nodes, b.path.robot, b.path.nodes) != 0)
                return false;
        }
    }
    return true;
}

// Перенос ожидания на другую группу не считаем выигрышем. Для смены
// очереди нужна экономия за пределами обычного допуска на равенство.
bool improves(const DepartureEstimate& trial, const DepartureEstimate& initial) {
    return trial.last_exit <= initial.last_exit && trial.total_wait <= initial.total_wait &&
           std::max(trial.last_exit, trial.following_exit) <= std::max(initial.last_exit, initial.following_exit) &&
           (initial.last_exit - trial.last_exit > passage_tie ||
            initial.total_wait - trial.total_wait > passage_tie);
}
} // namespace

std::optional<QueueApproach> queue_approach(
    const GrantWindow& window, const DepartureGeometry& scene, std::span<const ProtectedRoute> held,
    Paths group, std::size_t leader, const QueueRequest& q) {
    const auto& base = q.base;
    const auto& route = q.wanted;
    if (leader >= group.size() || group[leader].nodes.size() < 2 || !q.can_hold ||
        std::ranges::find(group, base.robot, &StoppedPassage::robot) != group.end() ||
        base.map != scene.graph.map_id || base.version != scene.graph.version || base.key.empty() ||
        base.key != route.key || base.robot != route.robot || route.map != base.map || route.version != base.version ||
        base.nodes.size() != base.edges.size() + 1 || base.reached >= base.nodes.size() ||
        route.reached != base.reached || route.edges.size() <= base.edges.size() ||
        route.nodes.size() != route.edges.size() + 1 ||
        !std::ranges::equal(std::span(route.nodes).first(base.nodes.size()), base.nodes) ||
        !std::ranges::equal(std::span(route.edges).first(base.edges.size()), base.edges) ||
        !tail_cost(scene.graph, window, route.nodes, route.edges)) return {};

    const auto available = available_at_base(window, q);
    if (!available) return {};
    const auto end = first_exit(window, q, group, leader);
    if (!end) return {};
    auto trial = route;
    trial.nodes.resize(*end + 1);
    trial.edges.resize(*end);
    if (!blocked_only_by(scene, held, trial, group[leader].robot)) return {};
    trial.nodes.erase(trial.nodes.begin(), trial.nodes.begin() + base.edges.size());
    trial.edges.erase(trial.edges.begin(), trial.edges.begin() + base.edges.size());
    trial.reached = 0;
    return QueueApproach{leader, std::move(trial), *available};
}

void choose_departure(const GrantWindow& window, const DepartureGeometry& scene,
    Paths group, std::span<const PassageTiming> bids, const PassageExit& first,
    const DepartureChecks& checks, std::span<const QueueApproach> following, DepartureComparison& options) {
    if (!checks.together || group.empty() || group.size() > max_passage_group ||
        group.size() != bids.size() || first.member >= group.size() || !independent(scene, following)) return;
    if (options.current.order.size() != group.size() || options.current.order.front() != first.member) return;
    const auto& lead = bids[first.member];
    if (!lead.credit || std::ranges::any_of(bids, [&](const auto& bid) {
        return !bid.credit || bid.credit->priority != lead.credit->priority ||
               bid.rank.score != lead.rank.score;
    })) return;
    // Одинаковая группа для всех вариантов. Если выезд ведомого неизвестен,
    // прежнее решение надёжнее предположения о нулевой задержке.
    auto assessed = options;
    for (const auto& peer : following) {
        const auto impact = delay(window, scene, group, first, peer);
        if (!impact || !impact->include(assessed.current)) return;
        if (assessed.shorter && !impact->include(*assessed.shorter)) return;
        for (auto& trial : assessed.other_first)
            if (!impact->include(trial)) return;
    }

    options = std::move(assessed);
    if (options.shorter && improves(*options.shorter, options.current)) {
        auto together = options.shorter->initial_edges;
        together[first.member] = first.edges;
        // Если остальные и так могут подъехать, нет причины останавливать первого.
        if (!checks.together(together)) options.choice = Choice::Shorter;
    }
    for (std::size_t i = 0; i < options.other_first.size(); ++i) {
        const auto& trial = options.other_first[i];
        if (!improves(trial, options.current) ||
            PassageScore{trial.last_exit, trial.total_wait} >=
            PassageScore{options.chosen().last_exit, options.chosen().total_wait}) continue;
        // При перестановке первого нельзя отодвинуть уже уступавшего
        // участника в середине очереди. Сравниваем со старым порядком.
        const auto falls_back = [&](auto member) {
            return bids[member].credit->passed &&
                std::ranges::find(trial.order, member) - trial.order.begin() >
                std::ranges::find(options.current.order, member) - options.current.order.begin();
        };
        if (std::ranges::any_of(options.current.order, falls_back) ||
            !checks.together(trial.initial_edges)) continue;
        options.choice = Choice::OtherFirst;
        options.alternative = i;
    }
}

} // namespace traffic
