#include "MissionAssigner.hpp"
#include "ReadyMissionPair.hpp"
#include "StartForecast.hpp"
#include "ReadyMissionSelection.hpp"
#include "missions/WorkPoint.hpp"

#include <algorithm>
#include <array>
#include <boost/asio/as_tuple.hpp>
#include <boost/asio/co_spawn.hpp>
#include <boost/asio/experimental/awaitable_operators.hpp>
#include <boost/asio/use_awaitable.hpp>
#include <cstddef>
#include <format>
#include <limits>
#include <optional>
#include <span>
#include <utility>
#include <spdlog/spdlog.h>

using namespace boost::asio::experimental::awaitable_operators;

namespace {

constexpr auto kSafetyPeriod = std::chrono::seconds(5);
constexpr double kInf = std::numeric_limits<double>::infinity();

void fail_no_route(MissionStore& missions, Mission& mission, const std::string& message) {
    mission.state = "FAILED";
    mission.finished_at_ms = now_ms();
    mission.error = MissionError{"NO_ROUTE", message};
    for (auto& step : mission.step_states) {
        step.state = "CANCELED";
    }
    spdlog::warn("[assigner] mission {} failed: {}", mission.id, message);
    missions.changed(mission);   // завершённая уходит из памяти: mission дальше не трогаем
}

}  // namespace

MissionAssigner::MissionAssigner(asio::io_context& io_context, MissionStore& missions, AvailabilityTracker& availability,
                MapStore& maps, MissionRunner& runner)
    : io_context_(io_context),
      missions_(missions),
      availability_(availability),
      maps_(maps),
      runner_(runner),
      wakeup_(io_context, 1),
      timer_(io_context) {}

void MissionAssigner::start() {
    asio::co_spawn(io_context_, loop(), [](std::exception_ptr error) {
        if (!error) return;
        try {
            std::rethrow_exception(error);
        } catch (const std::exception& e) {
            spdlog::error("[assigner] coroutine failed: {}", e.what());
        }
    });
}

void MissionAssigner::stop() {
    stopped_ = true;
    wakeup_.close();
    timer_.cancel();
}

void MissionAssigner::wake() {
    wakeup_.try_send(boost::system::error_code{});
}

bool MissionAssigner::waiting_for_arrival(const std::string& robot) const {
    return std::ranges::any_of(arrivals_, [&](const auto& item) { return item.second.robot == robot; });
}

auto MissionAssigner::arrival_deadline(const Mission& job, const Graph& graph, routing::Router& router,
    double approach, const MissionRunner::Finishing* peer,
    const std::unordered_set<std::string>& requested) -> std::optional<Clock::time_point> {
    auto wait = arrivals_.find(job.id);
    if (wait == arrivals_.end() && (!peer || waiting_for_arrival(peer->robot_id))) return {};
    const auto& id = wait == arrivals_.end() ? peer->robot_id : wait->second.robot;
    const auto* state = availability_.live_status(id);
    if (!state || requested.contains(id) || !availability_.charge_allows_work(*state)) return {};

    const auto now = Clock::now();
    if (wait == arrivals_.end()) {
        auto hold = assignment::ArrivalWait::begin(graph, router, job,
            {id, peer->end_node, peer->edge_seconds}, *state, approach, now);
        if (!hold) return {};
        spdlog::info("[assigner] arrival wait for {} robot={} node={} remaining_s={:.3f} approach_s={:.3f} budget_ms={}",
            job.id, id, graph.nodes[peer->end_node].id, peer->edge_seconds, approach,
            std::chrono::duration_cast<std::chrono::milliseconds>(hold->deadline - now).count());
        wait = arrivals_.emplace(job.id, std::move(*hold)).first;
    }
    return wait->second.review(graph, *state, peer && peer->robot_id == id, approach, now);
}

asio::awaitable<void> MissionAssigner::loop() {
    std::optional<Clock::time_point> deadline;
    while (!stopped_) {
        const auto safety = Clock::now() + kSafetyPeriod;
        timer_.expires_at(std::min(deadline.value_or(safety), safety));
        // Событие может собрать пару раньше срока, а страховочный проход остаётся.
        co_await (wakeup_.async_receive(asio::as_tuple(asio::use_awaitable)) ||
                  timer_.async_wait(asio::as_tuple(asio::use_awaitable)));
        if (!stopped_) {
            if (auto departure = runner_.point_departure()) {
                const auto status = co_await missions_.create(std::move(*departure));
                if (!status.ok()) spdlog::warn("[assigner] cannot queue departure: {}", status.error_message());
            }
        }
        if (!stopped_) {
            deadline = assign();
        }
    }
}


auto MissionAssigner::assign() -> std::optional<Clock::time_point> {
    const bool scoped = !runner_.traffic_ready();
    if (!maps_.loaded() || !missions_.loaded() || (scoped && !runner_.recovery_assignment_ready())) {
        return std::nullopt;
    }
    turns_.refresh([this](const auto& id) { return missions_.find(id); });
    std::erase_if(arrivals_, [&](const auto& entry) {
        const auto* job = missions_.find(entry.first);
        return !job || job->state != "QUEUED";
    });
    auto queue = missions_.queue();

    const auto now = Clock::now();
    batches_.expire(now);
    const auto busy = missions_.busy_robots();
    std::vector<AvailabilityTracker::IdleRobot> free;
    auto idle = availability_.idle_robots();
    free.reserve(idle.size());
    decltype(free_since_) observed;
    observed.reserve(idle.size());
    for (auto& robot : idle) {
        if (busy.contains(robot.robot_id)) continue;
        auto previous = free_since_.extract(robot.robot_id);
        if (previous.empty()) observed.emplace(robot.robot_id, now);
        else observed.insert(std::move(previous));
        free.push_back(std::move(robot));
    }
    free_since_.swap(observed);
    std::unordered_set<std::string> leaving;
    std::erase_if(queue, [&](Mission* mission) {
        if (mission->yield_from.empty()) return false;
        const auto free_robot = std::ranges::find(free, mission->requested_robot_id, &AvailabilityTracker::IdleRobot::robot_id);
        const bool start_changed = free_robot != free.end() &&
            (free_robot->map_id != mission->map_id || free_robot->last_node_id != mission->yield_from);
        const bool stale_transit = !scoped && mission->transit_yield && !runner_.transit_yield_current(*mission);
        if (start_changed || stale_transit) {
            // Служебная заявка ещё в очереди, а робот уже освободил её старт.
            mission->state = "CANCELED";
            mission->finished_at_ms = now_ms();
            mission->step_states.front().state = "CANCELED";
            missions_.changed(*mission, stale_transit ? "transit yield expired or parking requested" : "work point already clear");
            return true;
        }
        leaving.insert(mission->requested_robot_id);
        return false;
    });
    if (queue.empty()) return std::nullopt;

    struct Candidate {
        std::size_t robot_index;
        std::optional<double> seconds = std::nullopt;
        std::optional<routing::Route> route = std::nullopt;
        double nominal_seconds = 0;
        bool clear = false;
        bool require_exit = false;
    };

    // Один прогноз на карту на проход. Явные назначения и служебные
    // переезды исключают робота из прогноза для автоматической заявки.
    std::unordered_set<std::string> requested;
    for (const auto* job : queue)
        if (!job->requested_robot_id.empty()) requested.insert(job->requested_robot_id);
    using Incoming = std::unordered_map<std::uint32_t, MissionRunner::Finishing>;
    std::unordered_map<std::string, Incoming> finishing;
    std::map<std::string, traffic::AssignmentTraffic> traffic_by_map;
    const auto assign_idle = [&](Mission& mission, Candidate candidate, const Graph& graph) {
        if (auto wait = arrivals_.find(mission.id); wait != arrivals_.end()) {
            spdlog::info("[assigner] arrival wait ended for {} expected={} selected={}",
                         mission.id, wait->second.robot, free[candidate.robot_index].robot_id);
            arrivals_.erase(wait);
        }
        // Первый робот начинает сразу. Ждать группу имеет смысл, только
        // если после этого назначения останется выбор исполнителей.
        if (!scoped && free.size() >= 3 && candidate.clear && candidate.route &&
            !candidate.route->edges.empty() && !turns_.protected_job(mission))
            batches_.started(mission, Clock::now(), now_ms());
        // При отказе dispatch заявка может вернуться до следующего прохода.
        turns_.keep_next(mission);
        mission.state = "ASSIGNED";
        mission.assigned_at_ms = now_ms();
        const auto& robot = free[candidate.robot_index];
        const auto start_node = robot.last_node_id;
        mission.robot_id = robot.robot_id;
        free_since_.erase(robot.robot_id);
        free.erase(free.begin() + static_cast<std::ptrdiff_t>(candidate.robot_index));

        const auto reason = candidate.seconds ? std::format("{:.1f} s to the first step", *candidate.seconds)
                                             : std::string("traffic wait is unknown");
        spdlog::info("[assigner] mission {} → robot {} ({})", mission.id, mission.robot_id, reason);
        missions_.changed(mission, reason);
        std::optional<MissionRunner::InitialRoute> initial;
        if (candidate.route) {
            auto& path = *candidate.route;
            traffic_by_map.at(mission.map_id).note_intent(mission.robot_id, path, 1);
            const bool detour = path.seconds > candidate.nominal_seconds + 0.001;
            initial.emplace(MissionRunner::InitialRoute{graph.version, std::move(path), detour, candidate.require_exit});
        }
        runner_.start_mission(mission, start_node, scoped, std::move(initial));
    };

    std::unordered_set<std::string> working_maps;
    if (!scoped && !free.empty() && queue.size() >= 2) {
        for (const auto* mission : missions_.active()) {
            if (mission->state == "RUNNING" && !mission->robot_id.empty()) working_maps.insert(mission->map_id);
        }
    }
    std::unordered_set<std::string> checked_maps;
    std::unordered_set<std::string> deferred_maps;
    std::optional<Clock::time_point> next_deadline;
    for (auto cursor = queue.begin(); cursor != queue.end(); ++cursor) {
        if (free.empty()) break;
        auto& oldest = **cursor;
        if ((scoped && !MissionRunner::recovery_move(oldest)) || deferred_maps.contains(oldest.map_id)) continue;

        const auto* graph = maps_.find(oldest.map_id);
        if (!graph) {
            fail_no_route(missions_, oldest, "map " + oldest.map_id + " no longer exists");
            continue;
        }
        if (oldest.steps.empty()) {
            fail_no_route(missions_, oldest, "mission has no steps");
            continue;
        }
        if (!graph->find_node(oldest.steps.front().node_id)) {
            fail_no_route(missions_, oldest,
                "node " + oldest.steps.front().node_id + " is no longer on map " + oldest.map_id);
            continue;
        }
        auto& router = *maps_.router(oldest.map_id);

        // Общие условия допуска для одиночного и совместного назначения.
        // Для каждой заявки группы достаточно одного прохода по парку.
        struct Eligible {
            std::vector<std::size_t> indices;
            std::vector<std::uint32_t> nodes;
        };
        const auto eligible = [&](const Mission& mission, std::span<const std::uint32_t> targets,
                                  std::optional<std::size_t> only = {}) {
            Eligible result;
            if (only && *only >= free.size()) return result;
            const bool simple = work_point::simple_move(mission);
            if (simple && !work_point::can_assign_move(mission, missions_.active())) return result;
            const auto one = only && !simple;
            const std::size_t begin = one ? *only : 0;
            const std::size_t end = one ? begin + 1 : free.size();
            for (std::size_t i = begin; i < end; ++i) {
                const auto& robot = free[i];
                if (robot.map_id != mission.map_id ||
                    (mission.yield_from.empty() && leaving.contains(robot.robot_id)) ||
                    (!mission.requested_robot_id.empty() && robot.robot_id != mission.requested_robot_id))
                    continue;
                const auto node = graph->find_node(robot.last_node_id);
                if (!node || !runner_.work_point_assignment(mission, *graph, robot.robot_id, *node))
                    continue;
                // При поездке в одну точку сохраняем приоритет робота на месте.
                if (simple && std::ranges::contains(targets, *node)) {
                    if (only && i != *only) return Eligible{};
                    return Eligible{{i}, {*node}};
                }
                if (only && i != *only) continue;
                result.indices.push_back(i);
                result.nodes.push_back(*node);
            }
            return result;
        };

        // Один снимок на карту и для сравнения, и для проверки перед отправкой.
        const auto snapshot_for_map = [&]() -> traffic::AssignmentTraffic& {
            auto it = traffic_by_map.find(oldest.map_id);
            if (it == traffic_by_map.end())
                it = traffic_by_map.emplace(oldest.map_id, runner_.assignment_traffic(*graph)).first;
            return it->second;
        };

        // ETA победителя ограничивает поиск.
        const auto evaluate = [&](const Mission& mission, double limit, bool clear_only,
                                  std::optional<std::size_t> only = std::nullopt) -> std::optional<Candidate> {
            if (mission.steps.empty()) return {};
            const auto first = graph->find_node(mission.steps.front().node_id);
            if (!first) return {};
            const auto targets = graph->arrival_nodes(*first);
            const auto [free_candidates, free_nodes] = eligible(mission, targets, only);

            std::optional<Candidate> best;
            std::optional<Candidate> waiting;
            double best_time = limit;
            if (!free_nodes.empty()) {
                const auto nominal = router.times_to(targets, free_nodes, free_nodes.size(), limit);
                std::vector<std::pair<double, std::size_t>> ranked;
                for (std::size_t i = 0; i < nominal.size(); ++i) {
                    if (nominal[i] < limit) ranked.emplace_back(nominal[i], i);
                }
                std::ranges::sort(ranked);

                auto* traffic = !scoped && !ranked.empty() ? &snapshot_for_map() : nullptr;

                for (const auto& [lower_bound, i] : ranked) {
                    if (lower_bound >= best_time) break;
                    const auto index = free_candidates[i];
                    const auto& robot = free[index].robot_id;
                    if (scoped) {
                        if (!runner_.assess_route(mission.id, robot).route.granted) continue;
                        return Candidate{.robot_index = index, .seconds = lower_bound};
                    }

                    if (!mission.requested_robot_id.empty()) {
                        auto path = mission.transit_yield
                            ? runner_.transit_yield_route(mission, *graph, robot, free_nodes[i])
                            : traffic->route(router, robot, free_nodes[i], targets);
                        if (!path) continue;
                        best_time = path->seconds;
                        best = Candidate{.robot_index = index, .seconds = best_time,
                                         .route = std::move(path), .nominal_seconds = lower_bound};
                        break;
                    }

                    auto choice = traffic->assess(router, robot, free_nodes[i], targets, clear_only);
                    if (!choice) continue;
                    if (!choice->seconds) {
                        // Неизвестный срок оставляем запасным вариантом для старшей задачи.
                        if (limit == kInf && (!waiting || choice->route.seconds < waiting->route->seconds)) {
                            waiting = Candidate{.robot_index = index, .route = std::move(choice->route),
                                                .nominal_seconds = lower_bound};
                        }
                        continue;
                    }
                    if (*choice->seconds >= best_time) continue;
                    best_time = *choice->seconds;
                    best = Candidate{.robot_index = index, .seconds = best_time,
                                     .route = std::move(choice->route), .nominal_seconds = lower_bound,
                                     .clear = choice->clear};
                }
            }

            if (best || clear_only || mission.transit_yield) return best;
            return waiting;
        };

        std::span<Mission* const> remaining(cursor, queue.end());
        const auto cohort = assignment::ready_pair_cohort(remaining);
        const auto turn = turns_.get(oldest);
        if (!scoped && checked_maps.insert(oldest.map_id).second) {
            std::vector<std::size_t> on_map;
            for (std::size_t i = 0; i < free.size(); ++i) {
                if (free[i].map_id == oldest.map_id && !leaving.contains(free[i].robot_id) &&
                    graph->find_node(free[i].last_node_id)) on_map.push_back(i);
            }
            const auto open_approach = [&](const Mission& mission, std::size_t robot, double limit) {
                return evaluate(mission, limit, true, robot);
            };
            // Сравниваем только старшие заявки по порядку. Все строки
            // соответствуют свободным роботам. Прогнозные старты сюда не входят.
            const auto count = std::min(on_map.size(), cohort.size());
            const auto jobs = cohort.first(count);
            const auto deadline = batches_.until(oldest, Clock::now(), cohort.size(), on_map.size());
            std::vector<std::string> joint;
            if (count >= 2 || deadline) {
                std::vector<assignment::Start> starts;
                starts.reserve(on_map.size());
                for (auto i : on_map)
                    starts.push_back({free[i].robot_id, *graph->find_node(free[i].last_node_id)});
                if (assignment::can_group(*graph, cohort, starts, turns_)) {
                    // Не задерживаем другие типы заявок, в том числе ручную.
                    if (deadline && cohort.size() == remaining.size()) {
                        deferred_maps.insert(oldest.map_id);
                        next_deadline = next_deadline ? std::min(*next_deadline, *deadline) : *deadline;
                        continue;
                    }
                    std::ranges::sort(starts, {}, &assignment::Start::robot);
                    const auto plan = assignment::plan_group(*graph, router, snapshot_for_map(), jobs, starts,
                        [&](const Mission& m, const assignment::Start& s) {
                            return runner_.work_point_assignment(m, *graph, s.robot, s.node);
                        });
                    if (plan) {
                        for (std::size_t j = 0; j < count; ++j)
                            joint.push_back(starts[plan->jobs.robot[j]].robot);
                        spdlog::info("[assigner] group from {} count={} finish_s={:.3f} approach_m={:.3f}",
                                     oldest.id, count, plan->seconds, plan->jobs.metres);
                    }
                }
            }

            if (cohort.size() >= 2 && on_map.size() == 1) {
                const auto deadline = assignment::ready_pair_deadline(
                    free_since_.at(free[on_map[0]].robot_id), Clock::now(), working_maps.contains(oldest.map_id), turn);
                if (deadline && open_approach(oldest, on_map[0], kInf)) {
                    deferred_maps.insert(oldest.map_id);
                    next_deadline = next_deadline ? std::min(*next_deadline, *deadline) : *deadline;
                    continue;
                }
            }

            // Не ждём завершения чужой поездки. Для единственного IDLE
            // прогноз нужен только при решении о дополнительном пропуске.
            const auto local_group = [&]() -> std::vector<std::string> {
                if (cohort.size() < 2 || !assignment::may_compare(turn, on_map.size()) ||
                    !assignment::comparable_move(oldest) || !assignment::comparable_move(*cohort[1]) ||
                    turns_.protected_job(*cohort[1]) || cohort[1]->steps.size() < 2) return {};
                const auto target = graph->find_node(cohort[1]->steps.front().node_id);
                if (!target) return {};
                const auto arrivals = graph->arrival_nodes(*target);
                const auto local = [&](std::size_t row) {
                    const auto from = graph->find_node(free[row].last_node_id);
                    return from && std::ranges::find(arrivals, *from) != arrivals.end();
                };
                if (std::ranges::none_of(on_map, local)) return {};
                const auto head = evaluate(oldest, kInf, true);
                if (!head || !head->clear || !head->route || head->route->edges.empty() ||
                    !local(head->robot_index)) return {};
                const auto& here = free[head->robot_index];
                const auto start = graph->find_node(here.last_node_id);
                std::optional<routing::Route> departure;
                if (!start || !runner_.work_point_assignment(*cohort[1], *graph,
                        here.robot_id, *start, &departure, true) || !departure) return {};

                auto robots = on_map;
                const auto first = std::ranges::find(robots, head->robot_index);
                if (first == robots.end()) return {};
                std::iter_swap(robots.begin(), first);
                std::vector<MissionRunner::Finishing> forecast;
                if (robots.size() == 1) {
                    forecast = runner_.finishing_moves(*graph, router);
                    std::erase_if(forecast, [&](const auto& peer) {
                        return peer.robot_id == here.robot_id || requested.contains(peer.robot_id);
                    });
                }
                std::size_t count = 2;
                const auto size = robots.size() + forecast.size();
                if (size < 2) return {};
                while (count < std::min(cohort.size(), size) && !turns_.protected_job(*cohort[count]) &&
                       assignment::comparable_move(*cohort[count])) ++count;
                std::vector<assignment::Start> starts;
                starts.reserve(size);
                for (auto index : robots) {
                    const auto from = graph->find_node(free[index].last_node_id);
                    if (!from) return {};
                    starts.push_back({free[index].robot_id, *from});
                }
                for (const auto& peer : forecast)
                    starts.push_back({peer.robot_id, peer.end_node, peer.edge_seconds});
                // Сначала проверяем допуск. Затем оцениваем каждую пару один раз.
                // Для готовой местной заявки выезд уже проверен выше.
                std::vector<std::array<bool, assignment::kReadyMissionWindow>> admitted(free.size());
                for (std::size_t j = 0; j < count; ++j) {
                    if (j == 1 || robots.size() == 1) continue;
                    const auto goal = graph->find_node(cohort[j]->steps.front().node_id);
                    if (!goal) return {};
                    const auto candidates = eligible(*cohort[j], graph->arrival_nodes(*goal));
                    for (auto index : candidates.indices) admitted[index][j] = true;
                }
                const auto& snapshot = traffic_by_map.at(oldest.map_id);
                return assignment::choose_starts(*graph, router, snapshot,
                    cohort.first(count), starts, robots.size(), turn,
                    [&](std::size_t r, std::size_t j) -> std::optional<assignment::ApproachCost> {
                        if (!r && !j) return assignment::cost(*graph, *head->route);
                        if (j != 1 && !admitted[robots[r]][j]) return {};
                        return assignment::projected_cost(*graph, router, snapshot, starts[r].robot,
                                                          starts[r].node, 0, *cohort[j]);
                    },
                    [&](const auto& normal, const auto& local, auto costs) {
                        // Нужен также остаток очереди после сравниваемой группы.
                        return runner_.allows_local_start(*graph, router,
                            {snapshot, remaining, starts, *head->route, *departure, normal, local, costs});
                    });
            };

            const bool local_start = joint.empty();
            const auto group = local_start ? local_group() : std::move(joint);
            if (!group.empty()) {
                // После каждого назначения индексы free меняются. Перепроверяем
                // маршрут по имени, с учётом уже записанных намерений.
                std::size_t sent = 0;
                for (const auto& id : group) {
                    const auto pos = std::ranges::find(free, id, &AvailabilityTracker::IdleRobot::robot_id);
                    if (pos == free.end()) break;
                    const bool postpone = group.size() == 1;
                    auto selected = cursor + (postpone ? 1 : sent);
                    auto candidate = evaluate(**selected, kInf, local_start, pos - free.begin());
                    if (!candidate || !candidate->clear || !candidate->route) break;
                    if (local_start && (postpone || sent == 1)) {
                        const auto from = graph->find_node(pos->last_node_id);
                        if (!from || !candidate->route->edges.empty() ||
                            !runner_.work_point_assignment(**selected, *graph, id, *from, nullptr, true)) break;
                        candidate->require_exit = true;
                    }
                    if (postpone) {
                        turns_.keep_next(oldest);
                        spdlog::info("[assigner] local start {} on {}, next clear assignment for {}",
                                     (*selected)->id, id, oldest.id);
                        std::iter_swap(cursor, selected);
                        selected = cursor;
                    }
                    assign_idle(**selected, std::move(*candidate), *graph);
                    ++sent;
                }
                if (sent) {
                    // Следующая полная группа использует оставшихся свободных роботов.
                    if (sent > 1 && sent == group.size()) checked_maps.erase(oldest.map_id);
                    cursor += sent - 1;
                    continue;
                }
            }
            if (on_map.size() == 2) {
                auto pair = assignment::select_ready_pair(cohort, {on_map[0], on_map[1]},
                                                          open_approach, turns_);
                if (pair) {
                    const auto first_id = oldest.id;
                    auto second_robot = pair->second_robot;
                    if (pair->first.robot_index < second_robot) --second_robot;
                    assign_idle(oldest, std::move(pair->first), *graph);

                    // Сначала зафиксировали выбор старшей. Повторно проверяем
                    // вторую заявку с учётом уже записанного намерения первого.
                    const auto tail = cohort.subspan(1);
                    auto second = assignment::select_ready_partner(tail, second_robot, open_approach, turns_);
                    if (second && 1 + second->offset == pair->second_offset) {
                        if (second->overtaken) turns_.overtaken(*tail[*second->overtaken]);
                        const auto selected = cursor + 1 + static_cast<std::ptrdiff_t>(second->offset);
                        spdlog::info("[assigner] joint assignment {} and {}", first_id, (*selected)->id);
                        assign_idle(**selected, std::move(second->candidate), *graph);
                        std::rotate(cursor + 1, selected, selected + 1);
                        ++cursor;
                    }
                    continue;
                }
            }
        }
        if (scoped) remaining = remaining.first(1);
        auto [offset, candidate, counted_overtake] =
            assignment::select_ready_mission(remaining, turns_, evaluate);
        if (!candidate) continue;

        // Второй робот не нужен, если заявка может начаться на месте.
        // Решение откладываем только для этой заявки. Группу и пары не меняем.
        if (!scoped && !offset && !candidate->clear && candidate->route &&
            !candidate->route->edges.empty() && !turns_.protected_job(oldest) &&
            assignment::ArrivalWait::eligible(oldest)) {
            const auto target = candidate->route->nodes.back();
            auto [entry, fresh] = finishing.try_emplace(oldest.map_id);
            if (fresh) {
                for (auto& peer : runner_.finishing_moves(*graph, router))
                    entry->second.emplace(peer.end_node, std::move(peer));
            }
            const auto& peers = entry->second;
            const auto peer = peers.find(target);
            if (auto until = arrival_deadline(oldest, *graph, router, candidate->nominal_seconds,
                    peer == peers.end() ? nullptr : &peer->second, requested)) {
                next_deadline = next_deadline ? std::min(*next_deadline, *until) : *until;
                continue;
            }
        }

        if (offset > 0) {
            const auto selected = cursor + static_cast<std::ptrdiff_t>(offset);
            spdlog::info("[assigner] mission {} chosen before {} (same priority, {:.1f} s to the first step, counted overtake={})",
                         (*selected)->id, oldest.id, *candidate->seconds, counted_overtake);
            if (counted_overtake) turns_.overtaken(oldest);
            // Убираем из очереди выбора только победителя, остальные остаются
            // в прежнем порядке и оцениваются заново для оставшихся роботов.
            std::rotate(cursor, selected, selected + 1);
        } else if (turns_.protected_job(oldest) && candidate->clear) {
            spdlog::info("[assigner] mission {} gets priority after an overtake with a clear approach", oldest.id);
        }

        assign_idle(**cursor, std::move(*candidate), *graph);
        if (scoped) return std::nullopt;
    }
    return next_deadline;
}
