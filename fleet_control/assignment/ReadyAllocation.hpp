#pragma once

#include "assignment/ReadyMissionPair.hpp"
#include "assignment/ReadyTurns.hpp"
#include "missions/WorkPoint.hpp"
#include "traffic/AssignmentTraffic.hpp"

#include <array>
#include <bit>
#include <cmath>
#include <functional>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <tuple>
#include <unordered_set>
#include <vector>

namespace assignment {

// Заявки в столбцах, роботы в строках. Пустая ячейка запрещает сочетание.
struct ApproachCost {
    double seconds, metres;
    bool local = false;
};
using Costs = std::array<std::optional<ApproachCost>, kReadyMissionWindow>;

inline ApproachCost cost(const Graph& graph, const routing::Route& route) {
    double metres = 0;
    for (auto edge : route.edges) metres += graph.edges.at(edge).length;
    return {route.seconds, metres, route.nodes.size() == 1 && route.edges.empty()};
}

struct Allocation {
    std::array<std::size_t, kReadyMissionWindow> robot{};
    double seconds = 0, metres = 0;
    std::size_t trips = 0;
    auto rank(bool distance_first = false) const {
        return std::tie(distance_first ? metres : seconds, distance_first ? seconds : metres, trips, robot);
    }
};

// Бит j означает, что заявка j уже получила робота. Варианты с одинаковым
// набором заявок отличаются ценой и исполнителями. Храним лучший из них.
// Если задан fixed_job, робот 0 должен взять именно эту заявку.
template<class Value, class Relax>
inline std::optional<Value> match_rows(std::span<const Costs> rows, std::size_t count,
                                       std::optional<std::size_t> fixed_job, Relax relax) {
    if (!count || count > kReadyMissionWindow || count > rows.size() ||
        (fixed_job && *fixed_job >= count)) return {};
    std::array<std::optional<Value>, 1u << kReadyMissionWindow> best{};
    best[0].emplace();
    const unsigned full = (1u << count) - 1;
    for (std::size_t r = 0; r < rows.size(); ++r) {
        unsigned allowed = 0;
        for (std::size_t j = 0; j < count; ++j) {
            if (fixed_job && ((r == 0) != (j == *fixed_job))) continue;
            const auto& c = rows[r][j];
            if (c && std::isfinite(c->seconds) && std::isfinite(c->metres) &&
                c->seconds >= 0 && c->metres >= 0) allowed |= 1u << j;
        }
        if (!allowed) continue;

        // Удаление бита уменьшает маску. Обход сверху вниз гарантирует,
        // что предыдущий вариант ещё не использовал текущего робота.
        for (unsigned mask = full; mask > 0; --mask) {
            for (unsigned bits = mask & allowed; bits; bits &= bits - 1) {
                const auto j = std::countr_zero(bits);
                const auto& prev = best[mask ^ (1u << j)];
                if (!prev) continue;
                relax(best[mask], *prev, *rows[r][j], r, static_cast<std::size_t>(j));
            }
        }
    }
    return best[full];
}

inline std::optional<Allocation> allocate(std::span<const Costs> rows, std::size_t count,
                                          std::optional<std::size_t> fixed_job = {},
                                          bool distance_first = false) {
    return match_rows<Allocation>(rows, count, fixed_job,
        [distance_first](auto& target, const Allocation& prev, const ApproachCost& c,
                         std::size_t r, std::size_t j) {
            if (!distance_first && target && prev.seconds + c.seconds > target->seconds) return;
            auto next = prev;
            next.robot[j] = r;
            next.seconds += c.seconds;
            next.metres += c.metres;
            next.trips += !c.local;
            if (!target || next.rank(distance_first) < target->rank(distance_first)) target = next;
        });
}

// В группе только обычные поездки. Действия, зависимости и ручные
// назначения сохраняют свои правила обслуживания.
inline bool comparable_move(const Mission& m) {
    return m.state == "QUEUED" && m.robot_id.empty() && m.requested_robot_id.empty() &&
        work_point::move_only(m) && !m.transit_yield && !m.error &&
        std::ranges::all_of(m.steps, [](const auto& step) {
            return work_point::drop_source(step).empty();
        });
}

inline bool may_compare(Turn turn, std::size_t idle) {
    return turn != Turn::Next && (idle > 1 || (idle == 1 && turn == Turn::Protected));
}

// Только для одного IDLE. Вызываем дорогую проверку после расчёта выгоды.
using ForecastCheck = std::function<bool(const Allocation&, const Allocation&, std::span<const Costs>)>;

// Строка 0 — лучший свободный робот для старшей. В альтернативе он
// начинает вторую заявку на месте. Число заявок в расчётах одинаково.
inline std::optional<Allocation> local_gain(std::span<const Costs> rows, std::size_t count,
                                            Turn turn, std::size_t idle,
                                            const ForecastCheck& check = {}) {
    if (!may_compare(turn, idle) || count < 2 || count > kReadyMissionWindow ||
        count > rows.size() || (idle != 1 && idle != rows.size()) ||
        !rows[0][0] || rows[0][0]->local || !rows[0][1] || !rows[0][1]->local)
        return {};
    const auto normal = allocate(rows, count, 0);
    if (!normal) return {};
    const auto other = allocate(rows, count, 1);
    if (!other || other->trips >= normal->trips || other->seconds + 0.001 >= normal->seconds ||
        other->metres + 0.001 >= normal->metres) return {};
    if (idle == 1 && check && !check(*normal, *other, rows)) return {};
    return other;
}

// В обычном варианте робот уедет с первой точки младшей заявки.
// Считаем цену подхода к ней оптимистично, как к уже свободной.
// Этот путь используется только для сравнения и никогда не выдаётся.
inline std::optional<ApproachCost> nominal_cost(const Graph& graph, routing::Router& router,
                                                std::uint32_t from, const Mission& job) {
    if (job.steps.empty() || from >= graph.nodes.size()) return {};
    const auto goal = graph.find_node(job.steps.front().node_id);
    if (!goal) return {};
    auto route = router.route(from, graph.arrival_nodes(*goal));
    if (!route) return {};
    return cost(graph, *route);
}

// Прогноз для старшей требует свободного пути от конца принятой base.
// Считаем время на все оставшиеся рёбра от последнего подтверждённого узла.
inline std::optional<ApproachCost> projected_cost(const Graph& graph, routing::Router& router,
    const traffic::AssignmentTraffic& traffic, std::string_view robot, std::uint32_t from,
    double edge_seconds, const Mission& job) {
    if (job.steps.empty() || from >= graph.nodes.size()) return {};
    const auto goal = graph.find_node(job.steps.front().node_id);
    if (!goal || !std::isfinite(edge_seconds) || edge_seconds < 0) return {};
    const auto path = traffic.assess(router, robot, from, graph.arrival_nodes(*goal), true);
    if (!path || !path->clear || !path->seconds) return {};
    auto result = cost(graph, path->route);
    result.seconds += edge_seconds;
    return result;
}

struct Start {
    std::string robot;
    std::uint32_t node;
    double edge_seconds = 0;
};

// Реальные старты идут первыми. Номера прогнозных строк не покидают
// расчёт. Единственное имя в ответе означает старт второй заявки на месте.
template<class OpenCost>
std::vector<std::string> choose_starts(const Graph& graph, routing::Router& router,
    const traffic::AssignmentTraffic& traffic, std::span<Mission* const> jobs,
    std::span<const Start> starts, std::size_t idle, Turn turn, OpenCost&& open_cost,
    const ForecastCheck& check = {}) {
    if (!may_compare(turn, idle) || jobs.size() < 2 || jobs.size() > kReadyMissionWindow ||
        jobs.size() > starts.size() || (idle != 1 && idle != starts.size()) ||
        jobs[1]->steps.size() < 2 || ready_pair_cohort(jobs).size() != jobs.size() ||
        !std::ranges::all_of(jobs, [](const auto* m) { return comparable_move(*m); })) return {};
    std::unordered_set<std::string_view> seen;
    seen.reserve(starts.size());
    std::vector<Costs> rows(starts.size());
    for (std::size_t r = 0; r < starts.size(); ++r) {
        const auto& start = starts[r];
        if (start.node >= graph.nodes.size() || start.robot.empty()) return {};
        if (!seen.insert(start.robot).second) return {};
        for (std::size_t j = 0; j < jobs.size(); ++j) {
            // Робот 0 в обоих вариантах получает одну из первых двух заявок.
            if (!r && j > 1) continue;
            if (r && j == 1) {
                rows[r][j] = nominal_cost(graph, router, start.node, *jobs[j]);
            } else if (r < idle) {
                rows[r][j] = open_cost(r, j);
            } else {
                rows[r][j] = projected_cost(graph, router, traffic, start.robot, start.node,
                                             j == 0 ? start.edge_seconds : 0, *jobs[j]);
            }
        }
    }
    const auto plan = local_gain(rows, jobs.size(), turn, idle, check);
    if (!plan) return {};
    if (idle == 1) return {starts[0].robot};
    std::vector<std::string> ids;
    for (std::size_t j = 0; j < jobs.size(); ++j) ids.push_back(starts[plan->robot[j]].robot);
    return ids;
}
} // namespace assignment
