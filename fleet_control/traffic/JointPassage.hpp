#pragma once

#include "traffic/FixedRouteGate.hpp"
#include "traffic/GroupPassage.hpp"
#include "traffic/PointPassage.hpp"
#include "traffic/TrafficPassages.hpp"
#include <algorithm>
#include <functional>

namespace traffic {

// Ключ включает миссию, попытку Add и шаг. Смена встречного робота
// не даёт ещё один цикл ожидания на той же границе.
struct JointBoundary {
    std::string key;
    std::uint32_t version{}, revision{};
    bool operator==(const JointBoundary&) const = default;

    bool defer_once(const JointBoundary& at) {
        if (*this == at) return false;
        *this = at;
        return true;
    }
};

// Намерение на один проход планировщика. Не попадает в base и журнал команд.
class JointCycle {
    struct Approach {
        std::string map, robot;
        std::uint32_t version;
        std::vector<std::uint32_t> nodes;
    };
    std::vector<Approach> approaches_;

public:
    bool empty() const { return approaches_.empty(); }
    void clear() { approaches_.clear(); }

    // Копируем только проверенный подъезд. Остальной horizon остаётся свободным.
    void hold(const ProtectedRoute& base, std::span<const std::uint32_t> path) {
        approaches_.push_back({base.map, base.robot, base.version, {path.begin(), path.end()}});
    }

    const std::string* blocker(const DepartureGeometry& geometry, std::string_view robot,
                               std::span<const std::uint32_t> path) const {
        for (const auto& a : approaches_) {
            if (a.map != geometry.graph.map_id || a.version != geometry.graph.version || a.robot == robot)
                continue;
            // Ноль означает независимые пути с учётом габаритов обоих роботов.
            if (geometry.clear_after(a.robot, a.nodes, robot, path) != 0) return &a.robot;
        }
        return nullptr;
    }
};

// Подъезд ждёт подтверждения до плановой проверки. Он не разрешает движение.
struct JointApproach {
    JointBoundary owner;
    std::uint64_t epoch;
    std::string peer, key;
    std::uint32_t revision;
    routing::Approach approach;
    std::string owner_robot, peer_robot;

    bool same_pair(const JointBoundary& now, std::uint64_t stream, const ProtectedRoute& exit) const {
        return owner == now && epoch == stream && key == exit.key && exit.version == owner.version;
    }

    bool matches(const JointBoundary& now, std::uint64_t stream, const ProtectedRoute& exit,
                 std::uint32_t confirmed) const {
        return same_pair(now, stream, exit) && confirmed == revision;
    }
};

// В группе может быть несколько маршрутов. На выбранном участке
// допускаем только один встречный путь. Остальные заявки сохраняем.
inline std::optional<std::size_t> joint_opponent(
    std::span<const StoppedPassage> group, const PassageExit& far) {
    if (far.member >= group.size() || far.shared.none()) return {};
    const auto& leader = group[far.member];
    if (!leader.ready || far.edges >= leader.nodes.size() || far.edges > far.shared.size()) return {};
    const auto lane = leader.nodes.first(far.edges + 1);
    std::optional<std::size_t> peer;
    for (std::size_t i = 0; i < group.size(); ++i) {
        if (i == far.member) continue;
        const auto& other = group[i];
        if (other.rank.score > leader.rank.score &&
            std::ranges::find_first_of(other.nodes, lane) != other.nodes.end()) return {};
        const auto reverse = opposing_edges_for(lane, other.nodes);
        if (reverse.none()) continue;
        if (peer || other.rank.score != leader.rank.score) return {};
        // Участок за границей выдачи пока не участвует в выборе.
        for (std::size_t e = 0; e < far.edges; ++e)
            if (reverse[e] != far.shared[e]) return {};
        peer = i;
    }
    return peer;
}

struct JointPassage {
    routing::Route side;
    std::size_t approach;
    static constexpr std::size_t exit_edges = 2; // вход и боковой выезд
};

// Оба вызова проверяют полный префикс на одном снимке без изменения резервов.
using JointAdmission = std::function<bool(std::span<const ProtectedRoute>)>;

[[nodiscard]] std::optional<JointPassage> joint_passage(
    const Graph& g, routing::Router& router, const GrantWindow& window,
    const TrafficPassages& claims, const ProtectedRoute& far, const routing::Route& route,
    std::size_t grant, const ProtectedRoute& near, std::span<const std::string> planned,
    const JointAdmission& admit);

} // namespace traffic
