#include "StartForecast.hpp"
#include "fms_types.pb.h"
#include "traffic/GroupPassage.hpp"

#include <algorithm>
#include <cmath>

namespace assignment {
namespace {
using namespace traffic;

// Нижняя оценка времени после первого прибытия. При нескольких точках
// обслуживания нельзя подставлять произвольный вход в станцию.
struct Travel {
    double first = 0;
    double rest = 0;
    double total() const { return first + rest; }
};

std::optional<Travel> onward(const Graph& graph, routing::Router& router, const Mission& job) {
    Travel time;
    for (std::size_t i = 1; i < job.steps.size(); ++i) {
        const auto from = graph.find_node(job.steps[i - 1].node_id);
        const auto to = graph.find_node(job.steps[i].node_id);
        if (!from || !to) return {};
        const auto starts = graph.arrival_nodes(*from);
        if (starts.size() != 1) return {};
        const auto leg = router.route(starts.front(), graph.arrival_nodes(*to));
        if (!leg) return {};
        if (i == 1) time.first = leg->seconds;
        else time.rest += leg->seconds;
    }
    return time;
}

// После слияния оба должны продолжить по одному направленному ребру.
// Встречный въезд и остановка лидера на слиянии не подходят.
std::size_t before_merge(const routing::Route& lead, const routing::Route& next) {
    const auto join = std::ranges::find_first_of(next.nodes, lead.nodes);
    if (join == next.nodes.end()) return 0;
    const std::size_t i = std::ranges::find(lead.nodes, *join) - lead.nodes.begin();
    const std::size_t j = join - next.nodes.begin();
    if (!i || !j || i >= lead.edges.size() || j >= next.edges.size() || lead.edges[i] != next.edges[j])
        return 0;
    return j;
}
} // namespace

std::optional<ArrivalWait> ArrivalWait::begin(const Graph& graph, routing::Router& router,
    const Mission& job, const Start& incoming, const fms::v1::RobotStatus& state,
    double approach_seconds, Time now, std::optional<ApproachCost> after_release) {
    using namespace std::chrono;
    if (!eligible(job) || job.map_id != graph.map_id || incoming.robot != state.robot_id() ||
        !state.driving() || state.observed_order().idle() || state.observed_order().order_id().empty()) return {};

    // Считаем текущее ребро целиком. Время нужно только для сравнения.
    // В ожидание включаем запас на завершение и закрытие прежнего заказа.
    constexpr auto max_wait = seconds(15);
    if (!std::isfinite(incoming.edge_seconds) || incoming.edge_seconds <= 0 ||
        incoming.edge_seconds > max_wait.count() || !std::isfinite(approach_seconds)) return {};
    const auto budget = ceil<milliseconds>(duration<double>(incoming.edge_seconds)) +
                        milliseconds(traffic::passage_margin);
    if (after_release && (after_release->local || !std::isfinite(after_release->seconds) ||
                          after_release->seconds <= 0)) return {};
    const auto travel = after_release ? after_release->seconds : 0.;
    if (budget > max_wait || duration<double>(approach_seconds - travel) <= budget) return {};

    // Для станции с несколькими въездами совпадения имени недостаточно.
    const auto first = graph.find_node(job.steps.front().node_id);
    const auto next = graph.find_node(job.steps[1].node_id);
    if (!first || !next) return {};
    const auto targets = graph.arrival_nodes(*first);
    if (targets.size() != 1) return {};
    const bool needs_approach = targets.front() != incoming.node;
    if (needs_approach != after_release.has_value()) return {};
    const auto exit = router.route(targets.front(), graph.arrival_nodes(*next));
    if (!exit || exit->edges.empty()) return {};
    const auto& order = state.observed_order();
    return ArrivalWait{incoming.robot, order.order_id(), order.update_id(), graph.version,
                       now + budget, {}, after_release};
}

std::optional<ArrivalWait::Time> ArrivalWait::review(const Graph& graph,
    const fms::v1::RobotStatus& state, bool confirmed, double approach_seconds, Time now) {
    using namespace std::chrono;
    // Обновление State не открывает новое окно. Если освободился более
    // близкий робот, сравниваем его путь с остатком первоначального срока.
    const auto& current = state.observed_order();
    const auto travel = after_release ? after_release->seconds : 0.;
    if (now >= deadline || !std::isfinite(approach_seconds) ||
        duration<double>(approach_seconds - travel) <= deadline - now ||
        state.robot_id() != robot || graph.version != version || current.order_id() != order ||
        current.update_id() != revision || !state.localized() || state.pose().map_id() != graph.map_id ||
        state.connection() != fms::v1::CONNECTION_STATE_ONLINE || state.paused() || !state.errors().empty() ||
        (state.operating_mode() != fms::v1::OPERATING_MODE_AUTOMATIC &&
         state.operating_mode() != fms::v1::OPERATING_MODE_SEMIAUTOMATIC) ||
        state.safety().field_violation() || state.safety().emergency_stop() != fms::v1::EMERGENCY_STOP_NONE)
        return {};

    // MoveProgress мог догнать State без отдельного пробуждения очереди.
    // Даже при вызове по таймеру сначала проверяем актуальное движение.
    if (confirmed && state.driving()) {
        sync_until.reset();
        return deadline;
    }
    // Перед финишем driving=false может прийти раньше последнего узла.
    // Повторная остановка без подтверждения не продлевает ожидание.
    if (!sync_until) sync_until = std::min(deadline, now + milliseconds(500));
    if (now >= *sync_until) {
        deadline = *sync_until;
        return {};
    }
    return sync_until;
}

void StartBatches::expire(Time now) {
    std::erase_if(starts_, [&](const auto& entry) { return entry.second.deadline <= now; });
}

void StartBatches::started(const Mission& job, Time now, std::int64_t wall_ms) {
    // Старая очередь после освобождения робота не открывает новое окно.
    if (!comparable_move(job) || job.steps.size() < 2 || job.priority > 1 ||
        job.created_at_ms > wall_ms || wall_ms - job.created_at_ms >= kReadyPairWait.count()) return;
    starts_.try_emplace(job.map_id, Start{now + kReadyPairWait, job.priority, job.created_at_ms});
}

std::optional<StartBatches::Time> StartBatches::until(
    const Mission& head, Time now, std::size_t waiting, std::size_t idle) const {
    if (!waiting || idle < 2 || waiting >= std::min(idle, kReadyMissionWindow)) return {};
    const auto it = starts_.find(head.map_id);
    if (it == starts_.end()) return {};
    const auto& first = it->second;
    if (now >= first.deadline || head.priority != first.priority || head.created_at_ms < first.created ||
        head.created_at_ms - first.created > kReadyMissionAgeGapMs) return {};
    return first.deadline;
}

bool can_group(const Graph& graph, std::span<Mission* const> jobs,
               std::span<const Start> idle, const ReadyTurns& turns) {
    if (idle.size() < 2 || jobs.empty() || jobs.size() > kReadyMissionWindow ||
        ready_pair_cohort(jobs).size() != jobs.size()) return false;
    for (const auto* job : jobs) {
        if (!comparable_move(*job) || job->priority > 1 || job->steps.size() < 2 ||
            turns.protected_job(*job)) return false;
        const auto target = graph.find_node(job->steps.front().node_id);
        if (!target) return false;
        const auto arrivals = graph.arrival_nodes(*target);
        if (arrivals.size() != 1 || std::ranges::contains(idle, arrivals.front(), &Start::node))
            return false;
    }
    return true;
}

std::optional<GroupFinish> group_finish(std::vector<Costs> rows, std::span<const double> later) {
    for (double t : later) if (!std::isfinite(t) || t < 0) return {};
    // Сначала минимизируем время последнего финиша. Один общий рейтинг
    // на промежуточном шаге потерял бы короткий путь при длинной последней миссии.
    const auto limit = match_rows<double>(rows, later.size(), {},
        [&](auto& best, double previous, const ApproachCost& c, std::size_t, std::size_t j) {
            const double last = std::max(previous, c.seconds + later[j]);
            if (std::isfinite(last) && (!best || last < *best)) best = last;
        });
    if (!limit) return {};
    // При том же финише выбираем меньший порожний пробег по всей группе.
    for (auto& row : rows)
        for (std::size_t j = 0; j < later.size(); ++j)
            if (row[j] && row[j]->seconds + later[j] > *limit) row[j].reset();
    auto result = allocate(rows, later.size(), {}, true);
    if (!result) return {};
    return GroupFinish{*result, *limit};
}

std::optional<GroupFinish> plan_group(const Graph& graph, routing::Router& router,
    const traffic::AssignmentTraffic& snapshot, std::span<Mission* const> jobs,
    std::span<const Start> idle, const std::function<bool(const Mission&, const Start&)>& admitted) {
    if (!admitted || jobs.size() < 2 || jobs.size() > idle.size() ||
        jobs.size() > kReadyMissionWindow) return {};
    std::vector<double> later;
    std::vector<Costs> rows(idle.size());
    for (std::size_t j = 0; j < jobs.size(); ++j) {
        const auto& job = *jobs[j];
        if (job.steps.size() < 2) return {};
        const auto time = onward(graph, router, job);
        if (!time) return {};
        later.push_back(time->total());
        const auto goal = graph.find_node(job.steps.front().node_id);
        if (!goal) return {};
        const auto targets = graph.arrival_nodes(*goal);
        for (std::size_t r = 0; r < idle.size(); ++r) {
            const auto& start = idle[r];
            if (!admitted(job, start)) continue;
            // Не навязываем объезд, если обычная оценка выбрала ожидание.
            const auto path = snapshot.assess(router, start.robot, start.node, targets);
            if (path && path->clear) rows[r][j] = cost(graph, path->route);
        }
    }
    return group_finish(std::move(rows), later);
}

ForecastResult review_start(const Graph& graph, routing::Router& router,
    const GrantWindow& window, const work_point::DepartureTraffic& state,
    const StartForecast& plan, const std::function<bool(std::string_view, std::uint32_t)>& can_wait) {
    using enum ForecastResult;
    if (!can_wait || plan.waiting.size() < 2 || plan.starts.size() != plan.costs.size() ||
        !plan.local.robot[0] || plan.local.robot[0] >= plan.starts.size() ||
        !plan.normal.robot[1] || plan.normal.robot[1] >= plan.starts.size() ||
        !plan.costs[plan.normal.robot[1]][1]) return NoApproach;
    const auto& idle = plan.starts.front();
    const auto& peer = plan.starts[plan.local.robot[0]];
    const auto& oldest = *plan.waiting[0];
    const auto& local = *plan.waiting[1];
    const auto end = state.held.find(peer.robot);
    if (oldest.steps.empty() || local.steps.size() < 2 ||
        end == state.held.end() || end->second.map != graph.map_id || !end->second.terminal_parking ||
        end->second.nodes.empty() || end->second.nodes.back() != peer.node ||
        state.held.contains(idle.robot)) return NoApproach;

    // Прогноз работает на копии. До прибытия второго робота учитываем всю его base.
    std::vector<ProtectedRoute> bases;
    std::vector<std::uint32_t> parked;
    std::vector<ParkingContinuation> exits(state.continuations.begin(), state.continuations.end());
    for (const auto& [id, base] : state.held) {
        if (base.map != graph.map_id) continue;
        if (base.version != graph.version || base.nodes.empty()) return NoExit;
        bases.push_back(base);
        if (base.terminal_parking) parked.push_back(base.nodes.back());
    }
    for (const auto& o : state.occupants)
        if (o.map == graph.map_id && o.stationary && !o.has_mission && o.robot != idle.robot)
            if (const auto v = graph.find_node(o.node)) parked.push_back(*v);
    bases.push_back({idle.robot, "preview", graph.map_id, graph.version, {idle.node}});
    const auto preview = [&](const Start& start, const routing::Route& path, std::size_t clear) {
        ProtectedRoute wanted{start.robot, "preview", graph.map_id, graph.version, path.nodes, path.edges};
        return preview_departure(graph, router, wanted, state.occupants, bases,
            {window, parked, exits, [&](auto node) {
                return (node == path.nodes.back() || !std::ranges::contains(state.goals, node)) &&
                       can_wait(start.robot, node);
            }}, clear);
    };
    const auto head = preview(idle, plan.ordinary, plan.ordinary.nodes.size());
    const auto lead = preview(idle, plan.departure, plan.departure.nodes.size());
    if (!head || !lead) return NoExit;

    // Старшая должна сохранить проход и после выдачи первого участка младшей.
    const auto goal = graph.find_node(oldest.steps.front().node_id);
    if (!goal) return NoApproach;
    const auto path = plan.snapshot.assess(router, peer.robot, peer.node, graph.arrival_nodes(*goal), true);
    if (!path || !path->clear || path->route.edges.empty()) return NoApproach;
    // Только в этой копии второй робот уже достиг своей конечной точки.
    bases.back().nodes = lead->nodes;
    bases.back().edges = lead->edges;
    const auto own = std::ranges::find(bases, peer.robot, &ProtectedRoute::robot);
    *own = {peer.robot, "preview", graph.map_id, graph.version, {peer.node}};
    std::erase(parked, peer.node);
    if (lead->nodes.back() != plan.departure.nodes.back())
        exits.push_back({lead->nodes.back(), plan.departure.nodes.back(), false, idle.robot});
    else parked.push_back(lead->nodes.back());

    // Учитываем и заявки за пределами матрицы назначений.
    for (auto* job : plan.waiting.subspan(2)) {
        if (job->map_id != graph.map_id || job->priority < oldest.priority ||
            job->steps.empty() || !comparable_move(*job)) continue;
        const auto start = graph.find_node(job->steps.front().node_id);
        if (start && std::ranges::contains(graph.arrival_nodes(*start), peer.node)) return CompetingJob;
    }

    ProtectedRoute next{peer.robot, "preview", graph.map_id, graph.version, path->route.nodes, path->route.edges};
    const auto gate = FixedRouteGate{}.plan_extension(graph, state.occupants, bases, next,
        [](auto) { return false; });
    const bool clear = gate.granted && gate.released_nodes == next.nodes.size();
    if (!clear && lead->nodes.back() == plan.departure.nodes.back() &&
        std::ranges::contains(next.nodes, lead->nodes.back())) return NoApproach;
    // Корпус, встречное ребро и чужая base до слияния не дают права на попутный подъезд.
    if (!clear && (gate.block != GateResult::Block::Node || gate.blocking_robot != idle.robot ||
        !gate.free_nodes || gate.free_nodes != before_merge(*lead, path->route))) return NoApproach;
    if (!preview(peer, path->route, clear ? next.nodes.size() : gate.free_nodes)) return NoApproach;

    // Время до завершения обеих заявок. Остаток пути второго робота
    // входит в цену старшей ровно один раз. В обычной паре добавляем его здесь.
    const auto a = onward(graph, router, oldest);
    const auto b = onward(graph, router, local);
    if (!a || !b) return Slower;
    const auto normal = plan.normal.robot[1];
    const double regular = std::max(plan.ordinary.seconds + a->total(),
        plan.starts[normal].edge_seconds + plan.costs[normal][1]->seconds + b->total());
    const double proposed = std::max(peer.edge_seconds + path->route.seconds + a->total(),
        plan.departure.seconds + b->rest);
    if (!std::isfinite(regular) || !std::isfinite(proposed) || proposed > regular + 0.001) return Slower;
    return clear ? Clear : Following;
}

} // namespace assignment
