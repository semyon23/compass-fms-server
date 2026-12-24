#pragma once

#include "traffic/GrantWait.hpp"
#include "traffic/GrantWindow.hpp"
#include "traffic/PointPassage.hpp"
#include "traffic/ReservationTable.hpp"

#include <algorithm>
#include <array>
#include <functional>
#include <map>
#include <numeric>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

namespace traffic {

struct PassageTiming {
    Time entry; // От текущего кадра до первого общего узла.
    Time crossing; // От входа до границы, на которой можно остановиться.
    GrantRank rank;
    bool can_go_first; // Проверка выданных резервов и выезда на текущем снимке.
    std::optional<PassageCredit> credit{}; // Только у остановившегося участника.
    Time saved_wait = 0; // Для встречной пары известна задержка при обратном порядке.
};

inline constexpr std::size_t max_passage_group = 6;
inline constexpr std::size_t opposing_entry_edges = 2;
inline constexpr Time passage_margin = 3'000;
inline constexpr Time passage_tie = 1'000;

// Встречный въезд или следующее ребро уже относятся к этому проезду.
inline bool reverse_at_entry(std::span<const std::string> path,
                             std::string_view from, std::string_view to) {
    const auto entry = path.first(std::min(path.size(), opposing_entry_edges + 1));
    return std::ranges::adjacent_find(entry, [&](const auto& a, const auto& b) {
        return a == to && b == from;
    }) != entry.end();
}

using PassageScore = std::pair<Time, Time>; // Время выхода последнего и суммарный простой.

// Прежний порядок разрешения ничьей общий для подъездов и готовых выездов.
inline std::optional<std::size_t> rank_passage_orders(
    std::span<const PassageTiming> group, const auto& score_order,
    std::vector<std::size_t>* selected = nullptr) {
    if (selected) selected->clear();
    if (group.empty() || group.size() > max_passage_group) return std::nullopt;

    constexpr Time close_result = passage_tie;
    using Score = PassageScore;
    constexpr Score impossible{kForever, kForever};
    std::array<Score, max_passage_group> best;
    best.fill(impossible);
    std::array<std::size_t, max_passage_group> order;
    std::array<decltype(order), max_passage_group> sequences;
    const auto permutation = std::span(order).first(group.size());
    std::iota(permutation.begin(), permutation.end(), std::size_t{0});
    do {
        if (!group[order[0]].can_go_first) continue;
        const auto cost = score_order(permutation);
        if (cost < best[order[0]]) {
            best[order[0]] = cost;
            if (selected) std::ranges::copy(permutation, sequences[order[0]].begin());
        }
    } while (std::next_permutation(permutation.begin(), permutation.end()));

    const auto fastest = std::ranges::min_element(best)->first;
    if (fastest == kForever) return std::nullopt;
    const auto competitive = [&](const Score& score) {
        return score.first != kForever && score.first - fastest <= close_result;
    };
    Time least_wait = kForever;
    for (const auto& score : best)
        if (competitive(score)) least_wait = std::min(least_wait, score.second);

    std::optional<std::size_t> first;
    for (std::size_t i = 0; i < group.size(); ++i) {
        if (!competitive(best[i]) || best[i].second - least_wait > close_result) continue;
        if (!first || group[i].rank > group[*first].rank ||
            (group[i].rank == group[*first].rank && best[i] < best[*first])) first = i;
    }
    // Сравниваем с исходным победителем. Последовательные замены не
    // должны накапливать потери времени. Невозможные очереди исключены.
    if (first && group[*first].credit) {
        const auto lead = *first;
        const auto& base = group[lead];
        const auto seniority = [](const PassageTiming& p) {
            return std::tuple{p.credit->passed, p.credit->returning, p.rank.wait_ms};
        };
        for (std::size_t i = 0; i < group.size(); ++i) {
            const auto& p = group[i];
            if (!p.credit || !p.credit->passed || best[i].first >= kForever ||
                p.rank.score != base.rank.score || p.credit->priority != base.credit->priority ||
                p.rank.wait_ms <= base.rank.wait_ms || seniority(p) <= seniority(group[*first])) continue;
            // Цена смены порядка ограничена разницей уже накопленного ожидания.
            // Для пары учитываем и расчётную экономию ожидания,
            // если суммарный простой при этом не растёт.
            const auto age = static_cast<Time>(std::min<std::uint64_t>(
                p.rank.wait_ms - base.rank.wait_ms, kForever));
            const auto extra = best[i].first - best[lead].first;
            if (best[i].second - best[lead].second > age ||
                (extra > age && (best[i].second > best[lead].second || extra > p.saved_wait))) continue;
            first = i;
        }
    }
    if (first && selected) {
        const auto& winner = sequences[*first];
        selected->assign(winner.begin(), winner.begin() + group.size());
    }
    return first;
}

// Для подъезжающих сохраняем прогноз от первого общего узла.
inline std::optional<std::size_t> first_passage(std::span<const PassageTiming> group) {
    return rank_passage_orders(group, [&](std::span<const std::size_t> permutation) {
        Time free_at = 0;
        Time wait = 0;
        for (const auto index : permutation) {
            const auto& request = group[index];
            const auto entry = std::max(free_at, request.entry);
            if (request.crossing >= kForever - passage_margin - entry) {
                free_at = kForever;
                break;
            }
            const auto delay = entry - request.entry;
            wait += std::min(delay, kForever - wait);
            free_at = entry + request.crossing + passage_margin;
        }
        return PassageScore{free_at, wait};
    });
}

// Оба робота уже подтвердили остановку на встречных входах. Высший балл
// за приоритет или длительное ожидание действует только при свободном выезде.
inline std::optional<std::size_t> first_stopped_pair(std::span<const PassageTiming, 2> pair) {
    if (pair[0].rank.score != pair[1].rank.score) {
        const std::size_t senior = pair[0].rank.score > pair[1].rank.score ? 0 : 1;
        if (pair[senior].can_go_first) {
            std::array eligible{pair[0], pair[1]};
            eligible[1 - senior].can_go_first = false;
            if (const auto first = first_passage(eligible)) return first;
        }
    }
    return first_passage(pair);
}

struct StoppedPassage {
    std::span<const std::uint32_t> nodes;
    GrantRank rank;
    GrantWindow::PassageEdges shared;
    bool ready;
    bool checked_exit_after_lookahead = false;
    // У обычной очереди путь может заканчиваться на границе обзора.
    // Номер первого общего узла тот же, что и при расчёте времени входа.
    std::span<const std::uint32_t> edges{};
    std::size_t first_common = 0;
    bool ends_step = true;
    std::string_view robot{};
};

// Если встречная полоса дошла до границы расчёта, проверяем
// только выход с неё. Следующий конфликт завершает этот поиск.
inline std::size_t opposing_exit_after_lookahead(std::size_t route_edges,
    const GrantWindow::PassageEdges& shared,
    const std::function<bool(std::size_t)>& can_extend,
    const std::function<bool(std::size_t)>& can_stop) {
    constexpr auto horizon = GrantWindow::intersection_lookahead;
    if (!shared[horizon - 1] || shared[horizon]) return 0;
    std::size_t first = 0;
    while (!shared[first]) ++first;
    // У двух раздельных участков остаётся обычная проверка первого выезда.
    for (auto edge = first; edge < horizon; ++edge)
        if (!shared[edge]) return 0;
    for (auto edge = horizon; edge < route_edges && can_extend(edge); ++edge) {
        if (can_stop(edge + 1)) return edge + 1;
    }
    return 0;
}

inline bool matches_opposing_exit_after_lookahead(const GrantWindow& window,
    std::span<const std::uint32_t> issued, std::span<const std::uint32_t> path,
    const GrantWindow::PassageEdges& shared) {
    constexpr auto horizon = GrantWindow::intersection_lookahead;
    return issued.size() == 1 && path.size() > horizon + 1 && issued.front() == path.front() &&
        shared[horizon - 1] && !shared[horizon] &&
        std::ranges::none_of(path.subspan(horizon + 1), [&](auto node) { return window.is_junction(node); });
}

// Сопоставляем фактические подходы. Встречная заявка учитывает тот же
// ограниченный горизонт, что и индекс заявок в MissionRunner.
template<class Node>
inline GrantWindow::PassageEdges opposing_edges_for(
    std::span<const Node> path, std::span<const Node> peer) {
    GrantWindow::PassageEdges shared;
    for (std::size_t i = 0; i + 1 < path.size() && i < shared.size(); ++i) {
        for (std::size_t j = 0; j + 1 < peer.size() && j < GrantWindow::intersection_lookahead; ++j) {
            if (path[i] == peer[j + 1] && path[i + 1] == peer[j]) {
                shared.set(i);
                break;
            }
        }
    }
    return shared;
}

inline GrantWindow::PassageEdges opposing_passage_edges(
    std::span<const std::string> path, std::span<const std::string> peer) {
    return opposing_edges_for(path, peer);
}

// Прогноз возврата важен только на том же въезде и для уже пропущенного робота.
inline bool returning_at_entry(const GrantWait& wait, const std::string& robot,
                               std::span<const std::uint32_t> path,
                               std::span<const std::uint32_t> next_step) {
    if (!wait.passed(robot)) return false;
    const auto near = path.first(std::min(path.size(), opposing_entry_edges + 1));
    return opposing_edges_for(near, next_step).any();
}

struct PassageExit {
    std::size_t member;
    std::size_t edges;
    GrantWindow::PassageEdges shared{};
    // Длина проверенного пути каждого участника. Ноль оставляем для прогноза.
    std::array<std::size_t, max_passage_group> checked_edges{};
};

struct OpposingApproachWindow {
    std::size_t waiting;
    std::span<const std::uint32_t> edges;
    std::optional<Time> peer_at_base_end;
    // У будущего шага конец текущей base может быть далеко от места встречи.
    std::optional<std::uint32_t> next_start{};

    static std::optional<OpposingApproachWindow> observed(const GrantWindow& window,
        std::size_t waiting, std::span<const std::uint32_t> remaining,
        const ForecastProgress& motion, Time now, std::optional<std::uint32_t> next_start) {
        auto arrival = window.confirmed_approach_time(remaining, motion, now);
        if (!arrival) return {};
        // Для поиска от следующего шага удаляем округление рёбер вверх.
        if (next_start) *arrival -= static_cast<Time>(remaining.size() + 1);
        if (*arrival <= 0) return {};
        return OpposingApproachWindow{waiting, {}, arrival, next_start};
    }
};

// Первые места занимают проверенные выезды. Остальные нужны только для прогноза.
struct DepartureSchedule {
    using Times = std::array<Time, max_passage_group>;
    Times drive{};
    std::array<Times, max_passage_group> release{};
    Times available{};
    // У прогнозируемого соседа часть подъезда можно пройти до освобождения.
    std::array<Times, max_passage_group> approach{};

    PassageScore evaluate(std::span<const std::size_t> order, Times& start) const {
        start = available;
        Time finish = 0, wait = 0;
        const auto add = [](Time a, Time b) { return a + std::min(b, kForever - a); };
        while (!order.empty()) {
            const auto i = order.front();
            order = order.subspan(1);
            finish = std::max(finish, add(start[i], drive[i]));
            // Движение до границы и уже существующую задержку не считаем простоем очереди.
            wait = add(wait, start[i] - available[i]);
            // Ждём всех предшественников, которые перекрывают этот выезд.
            // Независимые части пути можно пройти одновременно.
            for (auto j : order) {
                if (!release[i][j]) continue;
                const auto clear = add(start[i], release[i][j]);
                if (clear == kForever) return {kForever, kForever};
                start[j] = std::max(start[j], clear - approach[i][j]);
            }
        }
        return {finish, wait};
    }

    PassageScore operator()(std::span<const std::size_t> order) const {
        Times start;
        return evaluate(order, start);
    }
};

inline Time departure_release(const GrantWindow& window, const DepartureGeometry& scene,
    const StoppedPassage& leader, std::string_view peer, std::span<const std::uint32_t> path) {
    const auto clear = scene.clear_after(leader.robot, leader.nodes, peer, path);
    if (!clear) return kForever;
    if (!*clear) return 0;
    const auto drive = window.remaining_time(leader.edges.first(*clear), {0, 1.0});
    return drive + std::min(passage_margin, kForever - drive);
}

// При выдаче сравниваем только близкие въезды. Для анализа уже проверенных
// выездов допускаем отдельный подъезд к встречной полосе.
enum class DepartureScope { AtEntry, CheckedPath };

// В расчёт попадают только проверенные префиксы. Дальние части horizon
// не должны удлинять ожидание или добавлять новые пересечения.
inline std::optional<DepartureSchedule> departure_schedule(
    const GrantWindow& window, const DepartureGeometry& scene, std::span<const StoppedPassage> paths,
    DepartureScope scope = DepartureScope::AtEntry) {
    if (paths.size() < 2 || paths.size() > max_passage_group) return {};
    for (const auto& a : paths)
        if (!a.ready || a.edges.empty() || a.nodes.size() != a.edges.size() + 1) return {};

    DepartureSchedule schedule;
    for (std::size_t i = 0; i < paths.size(); ++i) {
        const auto& a = paths[i];
        schedule.drive[i] = window.remaining_time(a.edges, {0, 1.0});
        bool opposed = false;
        for (std::size_t j = 0; j < paths.size(); ++j) {
            if (i == j) continue;
            const auto& b = paths[j];
            // Обе заявки могут спорить с третьим роботом, но не друг с другом.
            const auto limit = scope == DepartureScope::AtEntry
                ? std::min(opposing_entry_edges, a.edges.size()) : a.edges.size();
            for (std::size_t e = 0; e < limit; ++e) {
                if (std::ranges::adjacent_find(b.nodes, [&](auto from, auto to) {
                        return from == a.nodes[e + 1] && to == a.nodes[e];
                    }) != b.nodes.end()) opposed = true;
            }
            schedule.release[i][j] = departure_release(window, scene, a, b.robot, b.nodes);
        }
        if (!opposed) return {};
    }
    return schedule;
}

// Время до начала пути соседа по текущему State. Нет подтверждения — нет прогноза.
using ApproachEstimate = std::function<std::optional<Time>(std::size_t)>;

// Сосед ждёт чужую base перед первым ребром. Прогнозируем только тот
// выезд, на который робот уже подтвердил разрешение в State.
inline std::optional<Time> approach_after_clearance(
    const GrantWindow& window, const DepartureGeometry& scene, const StoppedPassage& peer,
    std::string_view owner, std::span<const std::uint32_t> nodes,
    std::span<const std::uint32_t> edges, ForecastProgress motion, Time now) {
    if (peer.nodes.size() < 2 || nodes.size() != edges.size() + 1) return {};
    const auto clear = scene.clear_after(owner, nodes, peer.robot, peer.nodes.first(2));
    if (!clear || !*clear || *clear > motion.confirmed_edges) return {};
    motion.confirmed_edges = *clear;
    return window.confirmed_approach_time(edges.first(*clear), motion, now);
}

// Сосед может подойти к общей дороге, пока по ней едет первый робот.
// Для каждого ребра учитываем время пути до начала ребра. Одновременные
// ограничения не складываем. Хвост после последнего пересечения отбрасываем.
inline std::size_t departure_gap(const GrantWindow& window, const DepartureGeometry& scene,
    const StoppedPassage& leader, const StoppedPassage& peer, Time& release, Time& approach) {
    std::size_t end = 0;
    release = approach = 0;
    for (std::size_t i = 0; i < peer.edges.size(); ++i) {
        const auto out = departure_release(window, scene, leader, peer.robot, peer.nodes.subspan(i, 2));
        if (!out) continue;
        end = i + 1;
        const auto in = window.remaining_time(peer.edges.first(i), {0, 1.0});
        if (release == kForever || out == kForever || in == kForever) {
            release = kForever;
            // Обратному порядку нужен весь путь до выхода из конфликта.
            continue;
        }
        if (!release || out - in > release - approach) {
            release = out;
            approach = in;
        }
    }
    return end;
}

inline bool include_neighbour(const GrantWindow& window, const DepartureGeometry& scene,
    DepartureSchedule& plan, std::span<const StoppedPassage> paths, std::size_t checked,
    StoppedPassage& peer, Time available) {
    const auto j = paths.size();
    if (!checked || checked > j || j >= max_passage_group || available < 0 || available >= kForever ||
        peer.edges.empty() || peer.edges.size() > GrantWindow::intersection_lookahead ||
        peer.nodes.size() != peer.edges.size() + 1) return false;
    // Если даже по очереди все успеют проехать до подхода соседа,
    // его дальний маршрут не должен менять результат сравнения.
    Time latest = 0;
    for (std::size_t i = 0; i < checked; ++i) {
        latest += std::min(plan.drive[i], kForever - latest);
        latest += std::min(passage_margin, kForever - latest);
    }
    if (available >= latest) return false;
    // Учитываем только соседей, пересекающих проверенные варианты.
    std::size_t end = 0;
    for (std::size_t i = 0; i < checked; ++i) {
        end = std::max(end, departure_gap(window, scene, paths[i], peer,
                                         plan.release[i][j], plan.approach[i][j]));
        // Если конец одной base закрывает проезд, обратная очередь
        // ещё может сработать. Без геометрии обе оценки недоступны.
        if (plan.release[i][j] == kForever &&
            !scene.clear_after(peer.robot, peer.nodes, paths[i].robot, paths[i].nodes)) return false;
    }
    if (!end) return false;
    peer.nodes = peer.nodes.first(end + 1);
    peer.edges = peer.edges.first(end);
    plan.available[j] = available;
    plan.drive[j] = window.remaining_time(peer.edges, {0, 1.0});
    for (std::size_t i = 0; i < j; ++i) {
        if (i < checked) {
            // Готовому роботу нужен весь проверенный участок до выдачи.
            plan.release[j][i] = departure_release(window, scene, peer, paths[i].robot, paths[i].nodes);
        } else {
            departure_gap(window, scene, paths[i], peer, plan.release[i][j], plan.approach[i][j]);
            departure_gap(window, scene, peer, paths[i], plan.release[j][i], plan.approach[j][i]);
        }
    }
    return true;
}

inline std::optional<std::size_t> first_checked_departure(
    const GrantWindow& window, const DepartureGeometry& scene, std::span<const PassageTiming> bids,
    std::span<const StoppedPassage> stopped, std::span<const std::size_t> exits,
    const ApproachEstimate& estimate = {}, std::vector<std::size_t>* selected = nullptr) {
    if (selected) selected->clear();
    if (bids.size() > max_passage_group || stopped.size() != bids.size() || exits.size() != bids.size())
        return {};
    std::array<std::size_t, max_passage_group> member{};
    std::array<PassageTiming, max_passage_group> ready{};
    std::array<StoppedPassage, max_passage_group> paths{};
    std::size_t count = 0;
    for (std::size_t i = 0; i < bids.size(); ++i) {
        if (!bids[i].can_go_first) continue;
        const auto& a = stopped[i];
        // Сравниваем только проверенные выезды с одинаковым баллом.
        if (!exits[i] || exits[i] > a.edges.size() || a.nodes.size() != a.edges.size() + 1 ||
            (count && ready[0].rank.score != bids[i].rank.score)) return {};
        member[count] = i;
        paths[count] = a;
        paths[count].nodes = a.nodes.first(exits[i] + 1);
        paths[count].edges = a.edges.first(exits[i]);
        ready[count++] = bids[i];
    }
    const auto checked = count;
    const auto schedule = departure_schedule(window, scene, std::span(paths).first(checked));
    if (!schedule) return {};
    if (estimate && count < bids.size()) {
        auto forecast = *schedule;
        for (std::size_t i = 0; i < bids.size(); ++i) {
            if (bids[i].can_go_first) continue;
            const auto eta = estimate(i);
            paths[count] = stopped[i];
            if (!eta || !include_neighbour(window, scene, forecast, std::span(paths).first(count),
                                           checked, paths[count], *eta)) continue;
            member[count] = i;
            ready[count++] = bids[i]; // can_go_first == false.
        }
        if (count > checked) {
            const auto first = rank_passage_orders(std::span(ready).first(count), forecast, selected);
            // Снаружи нужны индексы входной группы, а не временной таблицы.
            if (selected) for (auto& i : *selected) i = member[i];
            if (first) return member[*first];
        }
    }
    // Если все готовы, индексы совпадают с исходной группой. Не сохраняем
    // усечённый порядок, когда не смогли учесть одного из соседей.
    const auto first = rank_passage_orders(std::span(ready).first(checked), *schedule,
        checked == bids.size() ? selected : nullptr);
    if (!first) return {};
    return member[*first];
}

// Когда нет проезда до цели шага, ищем первый ход, который освобождает
// ближайший общий участок. Выдачу и пригодность остановки проверяет can_stop.
inline std::optional<PassageExit> first_stopped_exit(const GrantWindow& window,
    std::span<const StoppedPassage> group,
    const std::function<bool(std::size_t, std::size_t)>& can_stop) {
    std::optional<PassageExit> first;
    std::tuple<std::size_t, GrantRank> best{};
    for (std::size_t i = 0; i < group.size(); ++i) {
        const auto& member = group[i];
        if (!member.ready || member.nodes.size() < 2) continue;
        const auto end = window.shared_exit(member.nodes, member.nodes.size() - 1,
            member.shared, [&](auto at) { return can_stop(i, at); });
        if (!end) continue;

        // Ставим вперёд того, кто освобождает свой узел для других заявок.
        // Новый конец выдачи должен оставить этот путь открытым.
        const auto released = std::ranges::count_if(group, [&](const auto& peer) {
            return &peer != &member &&
                std::ranges::find(peer.nodes, member.nodes.front()) != peer.nodes.end() &&
                std::ranges::find(peer.nodes, member.nodes[end]) == peer.nodes.end();
        });
        const auto score = std::tuple{static_cast<std::size_t>(released), member.rank};
        if (!first || score > best) {
            first = PassageExit{i, end, member.shared};
            best = score;
        }
    }
    return first;
}

inline std::optional<PassageExit> plan_opposing_passage(const GrantWindow& window,
    std::span<const PassageTiming> timings, std::span<const StoppedPassage> stopped,
    const std::function<bool(std::size_t, std::size_t)>& can_stop,
    const std::optional<OpposingApproachWindow>& approach = std::nullopt,
    const std::optional<DepartureGeometry>& scene = std::nullopt,
    const ApproachEstimate& estimate = {}, std::vector<std::size_t>* selected = nullptr) {
    if (selected) selected->clear();
    if (approach) {
        const auto& waiting = stopped[approach->waiting];
        if (!waiting.ready || !approach->peer_at_base_end || *approach->peer_at_base_end <= 0 ||
            *approach->peer_at_base_end >= kForever ||
            approach->edges.size() + 1 != waiting.nodes.size()) return std::nullopt;

        // Берём только проезд с проверенной остановкой за общей дорогой.
        // Встречный получает свой проезд после подтверждённого освобождения.
        const auto exit = window.shared_exit(waiting.nodes, approach->edges.size(), waiting.shared, [&](auto end) {
            const auto edges = approach->edges.first(end);
            if (!approach->next_start)
                return window.clears_before_arrival(edges, *approach->peer_at_base_end) &&
                    can_stop(approach->waiting, end);
            // Считаем самый ранний подход по любой дороге, даже если сосед
            // сменит маршрут. Проверка выхода и всех резервов остаётся обязательной.
            const GrantWindow::PeerApproach peer{*approach->next_start, *approach->peer_at_base_end};
            return can_stop(approach->waiting, end) &&
                window.clears_before_peers(waiting.nodes.first(end + 1), edges, std::span(&peer, 1));
        });
        if (!exit) return std::nullopt;
        return PassageExit{approach->waiting, exit, waiting.shared};
    }
    if (timings.empty()) return first_stopped_exit(window, stopped, can_stop);
    if (timings.size() != stopped.size() || timings.size() > max_passage_group) return std::nullopt;

    // До выбора очереди проверяем, где каждый уже остановившийся робот
    // может целиком освободить встречную полосу. Остаток пути остаётся в horizon.
    std::array<PassageTiming, max_passage_group> scores;
    std::array<std::size_t, max_passage_group> exits{};
    auto bids = std::span(scores).first(timings.size());
    std::ranges::copy(timings, bids.begin());
    const auto admitted = [&](std::size_t i, std::size_t end) {
        const auto& path = stopped[i];
        // Допуск к цели включает очередь станции и проверку парковки.
        // Отказ у цели не запрещает более раннюю остановку за общей полосой.
        if (path.ends_step && end == path.edges.size() && !timings[i].can_go_first) return false;
        return can_stop(i, end);
    };
    for (std::size_t i = 0; i < bids.size(); ++i) {
        const auto& member = stopped[i];
        if (!member.ready || member.checked_exit_after_lookahead || member.edges.empty()) continue;
        const auto count = member.edges.size();
        if (member.nodes.size() != count + 1 || member.first_common >= count) return std::nullopt;
        const auto exit = window.shared_exit(member.nodes, count, member.shared,
            [&](auto end) { return admitted(i, end); });
        if (!exit || exit <= member.first_common) continue;
        const auto crossing = member.edges.subspan(member.first_common, exit - member.first_common);
        bids[i].crossing = window.remaining_time(crossing, {0, 1.0});
        bids[i].can_go_first = true;
        exits[i] = exit;
    }
    // Учитываем все заявки при поиске выездов. Сравниваем только те base,
    // которые можно выдать сейчас. Второму роботу разрешения здесь не даём.
    auto first = scene ? first_checked_departure(window, *scene, bids, stopped,
        std::span(exits).first(bids.size()), estimate, selected) : std::nullopt;
    if (!first) first = bids.size() == 2 ? first_stopped_pair(bids.first<2>()) : first_passage(bids);
    if (!first) return first_stopped_exit(window, stopped, admitted);

    const auto& leader = stopped[*first];
    // Выдаём ровно тот выход, по которому сравнивали время проезда.
    if (exits[*first]) return PassageExit{*first, exits[*first], leader.shared, exits};
    const auto edges = leader.nodes.size() - 1;
    // У такого кандидата узлы уже обрезаны по проверенному выходу.
    // Сохраняем защиту общей полосы для следующего прохода планировщика.
    if (leader.checked_exit_after_lookahead) return PassageExit{*first, edges, leader.shared};
    if (leader.ready) {
        // Сохраняем встречную полосу и ближайшую безопасную остановку, даже если свободен весь путь.
        const auto exit = window.shared_exit(leader.nodes, edges, leader.shared,
            [&](auto at) { return admitted(*first, at); });
        if (exit) return PassageExit{*first, exit, leader.shared};
    }
    return PassageExit{*first, edges};
}

struct JunctionVisit {
    std::uint32_t node;
    Time entry;
};

struct JunctionBid {
    std::string_view map;
    std::vector<JunctionVisit> junctions;
    Time stop_at;
    GrantRank rank;
    bool can_go_first;
};

inline JunctionBid junction_bid(const GrantWindow& window, std::string_view map,
    const IntersectionApproach& route, GrantRank rank, bool ready, bool shared_entry = false) {
    const auto arrival = [&](std::size_t edges) {
        const auto drive = window.remaining_time(route.edges.first(edges), {0, 1.0});
        return route.to_boundary + std::min(drive, kForever - route.to_boundary);
    };
    JunctionBid bid{map, {}, arrival(route.edges.size()), rank, ready};
    // Учитываем и дальние пересечения уже проверенной выдачи. До них
    // робот доберётся позже, чем до первого перекрёстка в этом же base.
    for (std::size_t i = 1; i < route.nodes.size() && i <= GrantWindow::intersection_lookahead; ++i) {
        if (window.is_junction(route.nodes[i]) || (i == 1 && shared_entry))
            bid.junctions.push_back({route.nodes[i], arrival(i)});
    }
    return bid;
}

// Вход уже упорядочен по приоритету и возрасту. Меняем только порядок
// кандидатов с общим пересечением. Фактический резерв проверяет вызывающий.
inline std::vector<std::size_t> junction_order(std::span<const JunctionBid> bids,
    const std::function<bool(std::size_t, std::size_t)>& prefer_exit = {},
    const std::function<std::optional<std::size_t>(std::size_t)>& review_after = {}) {
    using Key = std::pair<std::string_view, std::uint32_t>;
    using Visit = std::pair<std::size_t, Time>;
    std::map<Key, std::vector<Visit>> at;
    std::vector<std::size_t> order(bids.size());
    std::iota(order.begin(), order.end(), std::size_t{0});
    for (auto i : order)
        for (const auto& visit : bids[i].junctions) at[{bids[i].map, visit.node}].emplace_back(i, visit.entry);

    std::vector<Time> entry(bids.size(), kForever);
    std::vector<bool> clears(bids.size(), true);
    for (const auto& [key, peers] : at) {
        // Повторный проезд того же робота через узел не образует очередь.
        if (peers.front().first == peers.back().first) continue;
        for (const auto& [i, arrival] : peers) {
            entry[i] = std::min(entry[i], arrival);
            if (arrival >= bids[i].stop_at) clears[i] = false;
        }
    }

    std::vector<bool> seen(bids.size());
    for (std::size_t i = 0; i < bids.size(); ++i) {
        if (seen[i] || bids[i].junctions.empty()) continue;
        std::vector<std::size_t> group{i};
        seen[i] = true;
        for (std::size_t j = 0; j < group.size(); ++j) {
            const auto& bid = bids[group[j]];
            for (const auto& visit : bid.junctions) {
                auto peers = at.extract(Key{bid.map, visit.node});
                if (!peers) continue;
                for (const auto& [peer, arrival] : peers.mapped()) {
                    if (seen[peer]) continue;
                    seen[peer] = true;
                    group.push_back(peer);
                }
            }
        }
        if (group.size() < 2 || group.size() > max_passage_group) continue;
        std::ranges::sort(group);
        std::vector<PassageTiming> timing;
        for (auto index : group) {
            const auto& bid = bids[index];
            // Считаем от первого общего узла до проверенной остановки.
            // Стоянка на общем узле не освобождает его следующим роботам.
            timing.push_back({entry[index], bid.stop_at - entry[index], bid.rank, bid.can_go_first && clears[index]});
        }
        if (auto first = first_passage(timing)) {
            // Сравниваем два порядка только внутри одной готовой пары.
            // Третьего участника и преимущество за долгое ожидание не обходим.
            if (prefer_exit && group.size() == 2 && timing[1 - *first].can_go_first &&
                timing[0].rank.score == timing[1].rank.score &&
                prefer_exit(group[*first], group[1 - *first]))
                *first = 1 - *first;
            for (auto j = *first; j > 0; --j) order[group[j]] = group[j - 1];
            order[group.front()] = group[*first];
        }
    }
    // У независимого объезда может быть общая с продлением цель за пределом
    // текущей выдачи. Переносим только его, сохраняя порядок всех спорных проездов.
    if (review_after) {
        std::vector<std::pair<std::size_t, bool>> place(order.size());
        for (std::size_t i = 0; i < order.size(); ++i) place[order[i]] = {i, false};
        bool changed = false;
        for (auto i : order) {
            if (entry[i] != kForever) continue;
            const auto leader = review_after(i);
            if (leader && place[i] < place[*leader]) {
                place[i] = {place[*leader].first, true};
                changed = true;
            }
        }
        if (changed) std::ranges::stable_sort(order, {}, [&](auto i) { return place[i]; });
    }
    return order;
}

// Обе заявки уже могут проехать за слияние. Прогноз определяет только
// порядок, а следующий робот ждёт подтверждённого освобождения.
inline std::optional<std::size_t> first_following_approach(
    const GrantWindow& window, const std::array<IntersectionApproach, 2>& routes,
    const std::array<GrantRank, 2>& ranks) {
    const auto& a = routes[0].nodes;
    const auto& b = routes[1].nodes;
    const auto shared = std::ranges::find_first_of(a, b);
    if (shared == a.end()) return std::nullopt;
    const auto other = std::ranges::find(b, *shared);
    const std::array entry{static_cast<std::size_t>(shared - a.begin()),
                           static_cast<std::size_t>(other - b.begin())};
    if (!entry[0] || !entry[1] || entry[0] >= routes[0].edges.size() ||
        entry[1] >= routes[1].edges.size() || a[entry[0] + 1] != b[entry[1] + 1]) return std::nullopt;

    std::array<PassageTiming, 2> timing;
    for (std::size_t i = 0; i < timing.size(); ++i) {
        const auto edges = routes[i].edges;
        timing[i] = {window.remaining_time(edges.first(entry[i]), {0, 1.0}),
                     window.remaining_time(edges.subspan(entry[i]), {0, 1.0}), ranks[i], true};
    }
    return first_passage(timing);
}

} // namespace traffic
