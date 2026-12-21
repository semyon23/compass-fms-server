#include "GrantWindow.hpp"
#include "TravelTime.hpp"

#include <algorithm>
#include <cmath>
#include <queue>
#include <ranges>
#include <stdexcept>

namespace traffic {

namespace {
constexpr Time crossing_margin = 3'000;
}

GrantWindow::GrantWindow(const Graph& graph, double default_speed)
    : outgoing_(graph.nodes.size()), incoming_time_(graph.nodes.size()), corridor_nodes_(graph.nodes.size()),
      single_access_nodes_(graph.nodes.size()), junctions_(graph.nodes.size()) {
    durations_.reserve(graph.edges.size());
    for (const auto& edge : graph.edges) {
        durations_.push_back(travel_time(edge, default_speed));
        incoming_time_.at(edge.to).emplace_back(edge.from, durations_.back() - 1);
        outgoing_.at(edge.from).push_back(edge.to);
    }
    // Несколько параллельных рёбер к одному соседу считаются одним выездом.
    std::vector<std::size_t> incoming(graph.nodes.size());
    for (auto& neighbors : outgoing_) {
        std::ranges::sort(neighbors);
        neighbors.erase(std::unique(neighbors.begin(), neighbors.end()), neighbors.end());
        for (auto to : neighbors) ++incoming.at(to);
    }
    // Въезд с односторонней ветки тоже образует перекрёсток. Два направления
    // одной дороги и параллельные рёбра к соседу считаем одной веткой.
    std::vector<std::size_t> arms(graph.nodes.size());
    for (std::size_t from = 0; from < outgoing_.size(); ++from) {
        for (auto to : outgoing_[from]) {
            if (from == to) continue;
            ++arms[from];
            if (!std::ranges::binary_search(outgoing_[to], from)) ++arms[to];
        }
    }
    // Считаем один раз на версию карты, чтобы каждый допуск смотрел готовый признак.
    for (std::uint32_t node = 0; node < outgoing_.size(); ++node) {
        junctions_[node] = arms[node] >= 3;
        const auto& neighbors = outgoing_[node];
        corridor_nodes_[node] = neighbors.size() == 2 &&
            std::ranges::all_of(neighbors, [&](auto peer) {
                return std::ranges::binary_search(outgoing_.at(peer), node);
            });
        single_access_nodes_[node] = neighbors.size() == 1 && incoming[node] == 1 &&
            neighbors.front() != node && std::ranges::binary_search(outgoing_.at(neighbors.front()), node);
    }
}

bool GrantWindow::inside_corridor(std::uint32_t node) const {
    return corridor_nodes_.at(node);
}

std::optional<std::uint32_t> GrantWindow::single_access(std::uint32_t node) const {
    if (!single_access_nodes_.at(node)) return std::nullopt;
    return outgoing_.at(node).front();
}

bool GrantWindow::at_entry(std::uint32_t node, std::uint32_t crossing) const {
    return node == crossing || std::ranges::binary_search(outgoing_.at(node), crossing);
}

bool GrantWindow::access_before_junction(std::uint32_t from, std::uint32_t stop,
    std::uint32_t crossing, const std::function<bool(std::uint32_t)>& vacant) const {
    if (from == crossing || from == stop || stop == crossing ||
        !is_junction(stop) || !is_junction(crossing)) return false;
    const auto& out = outgoing_.at(stop);
    if (!std::ranges::binary_search(out, crossing)) return false;
    bool entered = false, side = false;
    for (const auto& [node, duration] : incoming_time_.at(stop)) {
        if (node == from) entered = true;
        // Односторонний въезд с боковой дороги тоже требует свободного X.
        if (node != from && node != crossing && !std::ranges::binary_search(out, node)) return false;
    }
    for (auto node : out) {
        if (node == from || node == crossing) continue;
        if (single_access(node) != stop || !vacant(node)) return false;
        side = true;
    }
    return entered && side;
}

bool GrantWindow::exit_from_spur(std::uint32_t from, std::uint32_t stop,
    std::uint32_t crossing, const std::function<bool(std::uint32_t)>& vacant) const {
    // P — тупик, X — развилка, Y — единственное продолжение за X в коридоре.
    if (single_access(from) != stop || !is_junction(stop) ||
        is_junction(crossing) || !inside_corridor(crossing)) return false;
    const auto& out = outgoing_.at(stop);
    if (!std::ranges::binary_search(out, crossing)) return false;
    for (const auto& [node, duration] : incoming_time_.at(stop))
        if (!std::ranges::binary_search(out, node)) return false; // Односторонний въезд.
    for (auto side : out) {
        if (side == from || side == crossing) continue;
        // Даже после остановки в X нужен свободный путь от каждой боковой точки.
        if (!vacant(side) || !std::ranges::any_of(outgoing_.at(side), [&](auto next) {
                return next != side && next != stop && next != crossing && vacant(next);
            })) return false;
    }
    return true;
}

std::optional<std::size_t> GrantWindow::approach_end(std::span<const std::uint32_t> path) const {
    for (std::size_t i = 1; i < path.size(); ++i) {
        if (!junctions_.at(path[i])) continue;
        if (i == 1) break; // Робот уже стоит перед въездом.
        return i - 1;
    }
    return std::nullopt;
}

std::size_t GrantWindow::last_usable_stop(std::size_t end, const std::function<bool(std::size_t)>& can_stop) {
    while (end && !can_stop(end)) --end;
    return end;
}

std::optional<std::size_t> GrantWindow::junction_end(std::span<const std::uint32_t> issued,
    std::span<const std::uint32_t> path, std::size_t clear, bool ends_step,
    const std::function<bool(std::size_t)>& safe_stop, const PassageEdges& shared) const {
    if (issued.empty() || path.empty() || issued.back() != path.front() || clear >= path.size())
        throw std::invalid_argument("invalid junction approach");
    const auto junction = [this](auto node) { return is_junction(node); };
    // У выбранного робота вход в общую полосу может лежать перед развилкой.
    // Первое смежное встречное ребро и свободный выход подтверждены на этом снимке.
    if (issued.size() == 1 && clear && !junction(path[1]) && (shared[0] || shared[1]))
        return shared_exit(path, clear, shared, safe_stop);
    const auto first = std::ranges::find_if(path.subspan(1), junction);
    if (first == path.end()) return std::nullopt;
    const auto entry = static_cast<std::size_t>(first - path.begin());

    // Сначала выдаём подъезд. Пока state оставляет прошлое пересечение внутри
    // действующей base, можно приблизиться к следующему, но нельзя занять его.
    if (entry > 1 || std::ranges::any_of(issued.first(issued.size() - 1), junction))
        return last_usable_stop(std::min(clear, entry - 1), safe_stop);

    // Соседние пересечения без точки ожидания проходим одной командой.
    auto exit = entry;
    while (exit < path.size() && junction(path[exit])) ++exit;
    if (exit == path.size())
        return ends_step && clear == path.size() - 1 && safe_stop(clear) ? clear : 0;
    for (; exit <= clear && !junction(path[exit]); ++exit)
        if (safe_stop(exit)) return exit;
    return issued.size() == 1 ? shared_exit(path, clear, shared, safe_stop) : 0;
}

std::size_t GrantWindow::rolling_junction_end(std::span<const std::uint32_t> issued,
    std::span<const std::uint32_t> path, std::size_t clear,
    const std::function<bool(std::size_t)>& safe_stop,
    const std::function<bool(std::size_t)>& uncontested,
    const std::function<bool(std::size_t)>& opposing_edge,
    const std::function<bool(std::size_t)>& only_followers) const {
    if (issued.size() < 2 || path.size() < 2 || !is_junction(issued.front()) ||
        !is_junction(path[1])) return 0;
    // В действующей base остаётся одно пересечение, подтверждённое State.
    // Пока впереди ещё одно выданное пересечение, следующую выдачу не наращиваем.
    if (std::ranges::any_of(issued.subspan(1), [this](auto node) { return is_junction(node); })) return 0;

    // Считаем границу от подхода. Весь ранее выданный участок остаётся в резерве.
    // Требуем точку за перекрёстком даже при завершении шага.
    const auto end = junction_end(issued.last(1), path, std::min(clear, intersection_lookahead),
                                  false, safe_stop);
    if (!end || !*end) {
        // P → X → Y → Q. Встречная заявка начинается на Y ↔ Q.
        // До X можно доехать отдельно, если проход через Y физически свободен.
        // Не занимаем ни Y, ни его выход и не разрешаем попутное ожидание в X.
        if (clear < 3 || !is_junction(path[2]) || !opposing_edge ||
            !opposing_edge(2) || opposing_edge(0) || opposing_edge(1)) return 0;
        return uncontested(0) && uncontested(1) && safe_stop(1) ? 1 : 0;
    }
    // Попутная очередь начинается на уже выданном подходе. После расхождения
    // маршрутов новая заявка означает отдельный конфликт. Выход нужен свободный.
    bool common = true;
    for (std::size_t i = 0; i <= *end; ++i) {
        if (i && opposing_edge && opposing_edge(i - 1)) return 0;
        if (uncontested(i)) {
            common = false;
        } else if (!common || i == *end || !opposing_edge || !only_followers || !only_followers(i)) {
            return 0;
        }
    }
    return *end;
}

std::size_t GrantWindow::shared_exit(std::span<const std::uint32_t> path, std::size_t clear,
    const PassageEdges& shared, const std::function<bool(std::size_t)>& safe_exit) const {
    if (path.empty() || clear >= path.size()) throw std::invalid_argument("invalid passage");
    if (shared.none() || !clear) return 0;
    // Первая пригодная точка за одним непрерывным общим участком.
    const auto bound = std::min(clear, intersection_lookahead);
    std::size_t edge = 0;
    while (edge < bound && !shared[edge]) {
        const auto next = edge + 1;
        if (!is_junction(path[next])) {
            // После перекрёстков точка P может быть входом в общую полосу.
            // Если после P есть отдельный подход, оставляем его обычной выдаче.
            if (next >= bound || !shared[next]) return 0;
            // Въезд через P не должен возвращать робота на тот же подход.
            if (edge != 0 && std::ranges::contains(path.first(next), path[next + 1])) return 0;
        }
        ++edge;
    }
    while (edge < bound && shared[edge]) ++edge;
    for (auto i = edge + 1; i <= bound; ++i) {
        if (shared[i - 1] || shared[i]) return 0; // До следующего общего участка нужен свой выход.
        if (!is_junction(path[i]) && safe_exit(i)) return i;
    }
    return 0;
}

std::optional<GrantWindow::Passage> GrantWindow::following_passage(
    std::span<const std::uint32_t> path, std::size_t clear,
    const std::function<bool(std::size_t)>& shared_node,
    const std::function<bool(std::size_t)>& opposing_edge,
    const std::function<bool(std::size_t)>& safe_exit) const {
    if (path.empty() || clear >= path.size()) throw std::invalid_argument("invalid following approach");
    const auto bound = std::min(clear, intersection_lookahead);
    std::size_t free = 0;
    while (free < bound && !opposing_edge(free)) ++free;
    PassageEdges shared;
    for (std::size_t i = 1; i < free; ++i) {
        if (shared_node(i)) {
            shared.set(i - 1); // Совпали оба ребра, а не только точка слияния.
            shared.set(i);
        }
    }
    const auto end = shared_exit(path, free, shared, safe_exit);
    if (!end || (end + 1 < path.size() && opposing_edge(end))) return std::nullopt;
    return Passage{end, shared};
}

std::optional<GrantWindow::Passage> GrantWindow::through_passage(
    std::span<const std::uint32_t> path, std::size_t clear,
    const std::function<bool(std::size_t)>& opposing_edge,
    const std::function<bool(std::size_t)>& safe_exit) const {
    if (path.empty() || clear >= path.size()) throw std::invalid_argument("invalid passage");
    if (clear < 4 || !is_junction(path[1])) return {};

    // X → P → J → K. До K не пересекаем встречную заявку и не заходим в петлю.
    const auto bound = std::min(clear, intersection_lookahead);
    std::size_t blocked = 0;
    bool past_junction = false;
    for (std::size_t i = 1; i <= bound; ++i) {
        if (opposing_edge(i - 1) || std::ranges::contains(path.first(i), path[i])) return {};
        if (is_junction(path[i])) {
            if (blocked) past_junction = true;
            continue;
        }
        if (!safe_exit(i)) {
            if (!blocked) blocked = i;
            continue;
        }
        // Более близкую остановку оставляем обычной выдаче.
        if (!past_junction || (i + 1 < path.size() && opposing_edge(i))) return {};

        // Участок до последнего ребра неделим. Перед журналом shared_exit
        // проверит выход ещё раз. Обрезать выдачу посередине нельзя.
        PassageEdges section;
        for (auto edge = blocked - 1; edge + 1 < i; ++edge) section.set(edge);
        return Passage{i, section};
    }
    return {};
}

std::size_t GrantWindow::stage_before_group(std::span<const std::uint32_t> issued,
    std::span<const std::uint32_t> path, std::size_t clear, std::size_t before_conflict,
    const std::function<bool(std::size_t)>& can_hold) const {
    if (issued.size() != 1 || path.size() < 2 || issued.back() != path.front()) return 0;
    // Доходим до первой развилки или останавливаемся раньше общего участка.
    const auto last = std::min({clear, before_conflict, path.size() - 1});
    for (std::size_t i = 1; i <= last; ++i)
        if (is_junction(path[i])) return last_usable_stop(i, can_hold);
    return last_usable_stop(last, can_hold);
}

Time GrantWindow::remaining_time(std::span<const std::uint32_t> edges,
                                const ForecastProgress& progress) const {
    if (edges.empty()) return 0;
    if (!(progress.remaining_fraction >= 0.0 && progress.remaining_fraction <= 1.0) ||
        progress.incoming_remaining < 0) {
        throw std::invalid_argument("invalid grant window progress");
    }

    // Учитываем геометрию первого ребра. За счёт этого не ждём следующего lastNodeId,
    // чтобы начать продление внутри длинного проезда.
    long double remaining = progress.incoming_remaining + std::ceil(
        static_cast<long double>(durations_.at(edges.front())) * progress.remaining_fraction);
    for (const auto edge : edges.subspan(1)) remaining += durations_.at(edge);
    return remaining < static_cast<long double>(kForever) ? static_cast<Time>(remaining) : kForever;
}

std::optional<Time> GrantWindow::confirmed_approach_time(std::span<const std::uint32_t> edges,
    const ForecastProgress& progress, Time now) const {
    if (edges.empty() || progress.confirmed_edges != edges.size() ||
        progress.observed_at < 0 || progress.observed_at > now) return std::nullopt;
    const auto remaining = remaining_time(edges, progress);
    if (remaining == kForever) return std::nullopt;
    // Встречный мог продолжить движение за время между State и расчётом.
    return std::max<Time>(0, remaining - (now - progress.observed_at));
}

std::optional<Time> GrantWindow::state_renewal_time(std::span<const std::uint32_t> edges,
                                                   bool base_requested) const {
    if (edges.empty()) return std::nullopt;

    // Берём полную длину рёбер от последнего узла в State. Расчёт определяет
    // момент проверки и размер выдачи. Защиту снимает подтверждённый прогресс.
    const auto remaining = remaining_time(edges, {.observed_at = 0, .remaining_fraction = 1.0});
    if (!base_requested && edges.size() > 1 && remaining > renew_before) return std::nullopt;
    return remaining;
}

bool GrantWindow::clears_before_arrival(std::span<const std::uint32_t> edges, Time peer_arrival) const {
    return !edges.empty() && peer_arrival >= crossing_margin && peer_arrival < kForever &&
        remaining_time(edges, {0, 1.0}) <= peer_arrival - crossing_margin;
}

bool GrantWindow::clears_before_peers(std::span<const std::uint32_t> path,
    std::span<const std::uint32_t> edges, std::span<const PeerApproach> peers) const {
    if (peers.empty() || edges.empty() || path.size() != edges.size() + 1) return false;
    const auto crossing = remaining_time(edges, {0, 1.0});
    if (crossing >= kForever - crossing_margin) return false;
    const auto deadline = crossing + crossing_margin;
    // Одна обратная волна до ближайшего узла проезда для всех соседей.
    // Вес ребра не включает штрафы маршрутизации и округлён вниз.
    using Visit = std::pair<Time, std::uint32_t>;
    std::priority_queue<Visit, std::vector<Visit>, std::greater<>> queue;
    std::vector<Time> distance(incoming_time_.size(), kForever);
    for (auto node : path) {
        distance.at(node) = 0;
        queue.emplace(0, node);
    }
    while (!queue.empty()) {
        const auto [time, node] = queue.top();
        queue.pop();
        if (time != distance[node]) continue;
        for (const auto& peer : peers)
            if (peer.base_end == node && peer.to_base_end < deadline - time) return false;
        for (const auto& [from, duration] : incoming_time_[node]) {
            if (duration >= deadline - time || time + duration >= distance[from]) continue;
            distance[from] = time + duration;
            queue.emplace(distance[from], from);
        }
    }
    return true;
}

std::optional<IntersectionOrder> GrantWindow::intersection_order(
    const IntersectionApproach& first, const IntersectionApproach& other,
    const std::function<bool(std::size_t)>& can_clear, bool following_merge) const {
    const auto valid = [](const IntersectionApproach& route) {
        return route.nodes.size() == route.edges.size() + 1 &&
            !route.edges.empty() && route.edges.size() <= intersection_lookahead && route.to_boundary >= 0;
    };
    if (!valid(first) || !valid(other)) return std::nullopt;

    const auto shared = std::ranges::find_first_of(first.nodes, other.nodes);
    if (shared == first.nodes.end() || shared == first.nodes.begin()) return std::nullopt;
    const auto junction_index = static_cast<std::size_t>(shared - first.nodes.begin());
    const auto other_end = static_cast<std::size_t>(std::ranges::find(other.nodes, *shared) - other.nodes.begin());
    if (other_end == 0) return std::nullopt;

    if (following_merge) {
        // Ближний уже на входе. У дальней заявки есть отдельный подход,
        // а после слияния обе машины направлены по одному ребру.
        if (junction_index <= 1 || other_end != 1 || !is_junction(*shared) ||
            junction_index + 1 >= first.nodes.size() || other.nodes.size() <= 2 ||
            first.nodes[junction_index + 1] != other.nodes[2] || other.to_boundary != 0)
            return std::nullopt;
        const auto drive = remaining_time(first.edges.first(junction_index), {0, 1.0});
        if (drive >= kForever - first.to_boundary) return std::nullopt;
        const auto arrival = first.to_boundary + drive;
        const auto exit = junction_end(other.nodes.first(1), other.nodes, other.edges.size(), true,
            [&](auto index) {
                return clears_before_arrival(other.edges.first(index), arrival) && can_clear(index);
            });
        if (!exit || !*exit) return std::nullopt;
        return IntersectionOrder{junction_index, junction_index, *exit, arrival,
            remaining_time(other.edges.first(*exit), {0, 1.0})};
    }

    // От входа первого робота идём вперёд по его пути и назад по чужому.
    // Команда победителю должна дойти за дальнюю границу общего участка.
    std::size_t common = 1;
    while (common <= other_end && junction_index + common < first.nodes.size() &&
           first.nodes[junction_index + common] == other.nodes[other_end - common]) ++common;
    const auto last_shared = junction_index + common - 1;
    const bool opposing = common > 1;
    if (opposing ? last_shared == first.edges.size() : !is_junction(*shared))
        return std::nullopt;
    const auto common_nodes = first.nodes.subspan(junction_index, common);
    if (std::ranges::any_of(common_nodes, [&](auto node) { return std::ranges::count(other.nodes, node) != 1; }) ||
        std::ranges::find_first_of(first.nodes.subspan(last_shared + 1), other.nodes) != first.nodes.end())
        return std::nullopt;

    constexpr Time horizon = 45'000;
    constexpr ForecastProgress full_edge{0, 1.0};
    const auto entry = remaining_time(first.edges.first(junction_index), full_edge);
    if (first.to_boundary > horizon || other.to_boundary > horizon || entry > horizon - first.to_boundary)
        return std::nullopt;
    const auto arrival = first.to_boundary + entry;
    // Для одного узла сохраняем прежний запас. На встречном участке
    // уступающий остаётся перед входом, поэтому сравниваем оба ожидания.
    const auto budget = (opposing ? horizon : arrival - crossing_margin) - other.to_boundary;

    for (auto index = other_end + 1; index < other.nodes.size(); ++index) {
        const auto drive = remaining_time(other.edges.first(index), full_edge);
        if (drive > budget) break;
        if (can_clear(index))
            return IntersectionOrder{junction_index, last_shared, index, arrival, other.to_boundary + drive};
    }
    return std::nullopt;
}

IntersectionWait GrantWindow::intersection_wait(
    const IntersectionApproach& first, const IntersectionOrder& order,
    std::size_t wait_at, Time other_to_boundary,
    std::span<const IntersectionDependency> dependents) const {
    if (wait_at >= order.junction_index || order.last_shared_index < order.junction_index ||
        order.last_shared_index > first.edges.size())
        throw std::invalid_argument("invalid intersection wait position");

    const auto add = [](Time a, Time b) {
        return b >= kForever - a ? kForever : a + b;
    };
    const auto wait = [](Time release, Time arrival) {
        return std::max<Time>(0, release - arrival);
    };
    const auto arrival_at = [&](std::size_t index) {
        return add(first.to_boundary, remaining_time(first.edges.first(index), {0, 1.0}));
    };

    // Для встречного проезда считаем ход до первого узла за всем участком.
    // Одиночный перекрёсток может оставаться концом выдачи.
    const auto after_crossing = std::min(order.last_shared_index + 1, first.edges.size());
    const auto keep_order = wait(arrival_at(after_crossing), other_to_boundary);
    const auto delay = wait(order.clearance, arrival_at(wait_at));
    auto give_way = delay;

    // Учитываем только добавленное ожидание. Если робот подъедет уже
    // после освобождения, он проедет одинаково в обоих вариантах.
    for (const auto& dependent : dependents) {
        const auto before = wait(dependent.release, dependent.arrival);
        const auto after = wait(add(dependent.release, delay), dependent.arrival);
        give_way = add(give_way, after - before);
    }
    return {keep_order, give_way};
}

std::size_t GrantWindow::limit(std::span<const std::uint32_t> nodes,
                              std::span<const std::uint32_t> edges,
                              Time already_issued,
                              const std::function<bool(std::uint32_t)>& can_wait,
                              const std::function<bool(std::size_t)>& can_stop) const {
    if (nodes.empty() || nodes.size() - 1 != edges.size() || already_issued < 0)
        throw std::invalid_argument("invalid grant window route");

    std::size_t before_target = 0;
    // Нужен только ответ, превышен ли ориентир. Дальше сумму не наращиваем.
    auto travel = std::min(already_issued, target + 1);
    for (std::size_t i = 0; i < edges.size(); ++i) {
        travel += std::min(durations_.at(edges[i]), target + 1 - travel);
        if (travel > target && before_target) return before_target;
        const auto count = i + 1;
        if (count == edges.size()) {
            return (!can_stop || can_stop(count)) ? count : before_target;
        }

        const auto node = nodes[count];
        if (inside_corridor(node)) continue;
        // Ставим промежуточную границу там, где есть боковой выезд.
        // Встречное ребро в коридоре и ребро следующего шага по тому же пути не подходят.
        const auto& exits = outgoing_.at(node);
        const bool has_exit = std::ranges::any_of(exits, [&](auto to) {
            return to != nodes[count - 1] && to != nodes[count + 1];
        });
        if (!has_exit || !can_wait(node) || (can_stop && !can_stop(count))) continue;
        if (travel > target) return count;
        before_target = count;
    }
    return 0;
}

} // namespace traffic
