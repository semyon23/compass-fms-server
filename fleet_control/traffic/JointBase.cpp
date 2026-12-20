#include "JointBase.hpp"

#include <algorithm>
#include <set>

namespace traffic {

std::optional<JointBaseIssue> joint_base_issue(
    const Graph& graph, routing::Router& router, std::span<const TrafficOccupant> fleet,
    const std::map<std::string, ProtectedRoute>& held,
    std::span<const ProtectedRoute> extensions, std::span<const RequiredDeparture> departures) {
    using Issue = JointBaseIssue;
    // Проверяем индексы до обращения к графу и к окну выдачи.
    const auto valid = [&](const ProtectedRoute& r) {
        if (r.key.empty() || r.map != graph.map_id || r.version != graph.version ||
            r.reached >= r.nodes.size() || r.nodes.size() != r.edges.size() + 1 ||
            r.nodes.front() >= graph.nodes.size()) return false;
        for (std::size_t i = 0; i < r.edges.size(); ++i) {
            if (r.edges[i] >= graph.edges.size()) return false;
            const auto& edge = graph.edges[r.edges[i]];
            if (edge.from != r.nodes[i] || edge.to != r.nodes[i + 1]) return false;
        }
        return true;
    };
    const auto keeps = [](const auto& base, const auto& old) {
        return base.size() >= old.size() && std::equal(old.begin(), old.end(), base.begin());
    };
    auto projected = held;
    std::set<std::string_view> changed;
    for (const auto& base : extensions) {
        const auto it = projected.find(base.robot);
        if (!valid(base) || it == projected.end() || !changed.insert(base.robot).second)
            return Issue{Issue::Invalid, base.robot};

        // Продление не меняет пройденный путь и не подтверждает движение.
        auto& old = it->second;
        if (!valid(old) || old.robot != base.robot || old.key != base.key || old.reached != base.reached ||
            old.terminal_parking || !keeps(base.nodes, old.nodes) || !keeps(base.edges, old.edges))
            return Issue{Issue::Invalid, base.robot};
        old = base;
    }

    // Каждое продление проверяем с учётом всех предложений соседей.
    std::vector<ProtectedRoute> routes;
    for (const auto& [id, base] : projected) {
        if (base.map != graph.map_id) continue;
        if (base.robot != id || id.empty() || !valid(base)) return Issue{Issue::Invalid, id};
        routes.push_back(base);
    }
    for (const auto& base : extensions)
        if (!FixedRouteGate{}.check(graph, fleet, routes, base).granted)
            return Issue{Issue::Conflict, base.robot};

    // После въезда нужен хотя бы один допустимый выезд.
    // Расчёт выезда сам по себе не разрешает движение.
    for (const auto& exit : departures) {
        const auto& next = exit.next;
        const auto it = projected.find(next.robot);
        if (!valid(next) || next.nodes.size() < 2 || next.reached != 0 ||
            it == projected.end() || it->second.map != graph.map_id ||
            it->second.nodes.back() != next.nodes.front())
            return Issue{Issue::Invalid, next.robot};
        // Между шагами ключ меняется. Защита действует и для нового
        // заказа в той же точке, пока ему не выдали первое ребро.
        const auto& base = it->second;
        const bool at_start = base.key == next.key && base.edges.empty() && !base.terminal_parking;
        if (base.key != exit.arrival_key && !at_start)
            return Issue{Issue::Invalid, next.robot};
        const auto access = exit.limits.window.single_access(next.nodes.front());
        // Если выезд идёт до промежуточной остановки, проверяем и путь дальше.
        // Новая парковка и новые начала маршрутов ещё не попали в снимок.
        auto limits = exit.limits;
        std::vector<std::uint32_t> parked;
        std::vector<ParkingContinuation> paths;
        if (limits.can_wait && !extensions.empty()) {
            parked.assign(limits.parked.begin(), limits.parked.end());
            for (const auto& base : extensions)
                if (base.terminal_parking) parked.push_back(base.nodes.back());
            for (auto path : limits.continuations) {
                if (changed.contains(path.robot)) {
                    path.from = projected.at(std::string(path.robot)).nodes.back();
                    if (path.from == path.goal) continue;
                }
                paths.push_back(path);
            }
            limits.parked = parked;
            limits.continuations = paths;
        }
        if (!service_departure_route(graph, router, next, access, fleet, projected,
                                     exit.allow_detour, &limits))
            return Issue{Issue::NoExit, next.robot};
    }
    return std::nullopt;
}

std::optional<ProtectedRoute> longest_safe_base(
    const Graph& graph, routing::Router& router, std::span<const TrafficOccupant> fleet,
    const std::map<std::string, ProtectedRoute>& held,
    std::span<const ProtectedRoute> fixed, const ProtectedRoute& wanted,
    std::span<const RequiredDeparture> departures, const std::function<bool(std::size_t)>& can_hold) {
    const auto it = held.find(wanted.robot);
    if (it == held.end()) return std::nullopt;
    const auto& old = it->second;
    if (wanted.edges.size() == old.edges.size() && wanted.terminal_parking != old.terminal_parking)
        return std::nullopt;
    std::vector<ProtectedRoute> group(fixed.begin(), fixed.end());
    group.push_back(wanted);
    auto& trial = group.back();

    // Сначала проверяем всю выдачу. Ошибку в маршруте нельзя скрыть обрезкой.
    for (;;) {
        const auto issue = joint_base_issue(graph, router, fleet, held, group, departures);
        if (!issue) return std::move(trial);
        if (issue->kind == JointBaseIssue::Invalid || trial.edges.size() <= old.edges.size())
            return std::nullopt;

        // Перебираем от дальней точки к ближней. Граница уже выданной
        // base остаётся в силе, даже если робот ещё до неё не доехал.
        do {
            trial.edges.pop_back();
            trial.nodes.pop_back();
            trial.terminal_parking = false;
        } while (trial.edges.size() > old.edges.size() &&
                 (!can_hold || !can_hold(trial.edges.size())));
    }
}

bool fit_joint_grant(const Graph& graph, routing::Router& router, std::span<const TrafficOccupant> fleet,
    const std::map<std::string, ProtectedRoute>& held, std::span<const RequiredDeparture> exits,
    ProtectedRoute& grant, const std::function<bool(std::size_t)>& can_hold,
    std::vector<std::string>& protected_arrivals) {
    std::vector<RequiredDeparture> available;
    for (const auto& exit : exits) {
        // Если выезда уже не было, не останавливаем весь парк.
        // Новая выдача может как раз увести робота с занятого участка.
        const auto issue = joint_base_issue(graph, router, fleet, held, {}, std::span(&exit, 1));
        if (!issue) available.push_back(exit);
        else if (issue->kind != JointBaseIssue::NoExit) return false;
    }
    if (available.empty()) {
        protected_arrivals.clear();
        return true;
    }

    // Предыдущие заявки уже вошли в held. Второй раз их не добавляем.
    auto best = longest_safe_base(graph, router, fleet, held, {}, grant, available, can_hold);
    if (!best || best->edges.size() <= held.at(grant.robot).edges.size()) return false;
    protected_arrivals.clear();
    for (const auto& exit : available) protected_arrivals.push_back(exit.arrival_key);
    grant = std::move(*best);
    return true;
}

bool joint_grant_clear(const Graph& graph, routing::Router& router, std::span<const TrafficOccupant> fleet,
    const std::map<std::string, ProtectedRoute>& held, std::span<const RequiredDeparture> exits,
    std::span<const std::string> protected_arrivals) {
    // Завершившийся визит не блокирует новый шаг. Пока ключ есть в резерве,
    // отсутствие данных о выезде не даёт разрешения на отправку.
    for (const auto& key : protected_arrivals) {
        const auto exit = std::ranges::find(exits, key, &RequiredDeparture::arrival_key);
        if (exit == exits.end()) {
            if (std::ranges::any_of(held, [&](const auto& p) { return p.second.key == key; })) return false;
        } else if (joint_base_issue(graph, router, fleet, held, {}, std::span(&*exit, 1))) return false;
    }
    return true;
}

} // namespace traffic
