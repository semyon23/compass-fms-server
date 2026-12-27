#pragma once

#include "missions/following/RouteRequest.hpp"
#include <chrono>

namespace traffic {

// Один экземпляр на план миссии. Сохраняет срок пересмотра, без права на проезд.
class FollowingReview {
public:
    using Tick = std::chrono::steady_clock::time_point;
    // Результат проверки. Даже выигравший объезд ещё не разрешён к выдаче.
    enum class Action {
        NotApplicable, // Нет основания для попутного движения.
        OutOfSync,     // Данные разошлись. Основания начать сверку нет.
        Unconfirmed,   // Срок вышел, но сообщения о выезде всё ещё расходятся.
        Expired,       // Исходный срок ожидания или сверки истёк.
        Detour,        // Объезд прошёл сравнение с альтернативой.
        Wait, Approach, Sync
    };
    struct Input {
        const Graph& graph;
        const GrantWindow& window;
        const ProtectedRoute& wanted; // Робот подтвердил остановку в wanted.reached.
        const routing::Route& detour;
        std::span<const FollowingQueue::Link> chain;
        Tick now;
        std::optional<Tick> deadline;
        bool safe_here;
        bool safe_approach;
        std::size_t released_edges{}; // Проверенная свободная часть исходного пути.
        bool detour_available = true; // Есть разрешимая граница на объезде.
        RouteRequest::Check request{}; // Дополнительное основание отложить разворот, без выдачи.
    };
    struct Choice {
        Action action = Action::NotApplicable;
        Time direct_ms{}, detour_ms{};
        Tick until{};
        std::string peer;
        std::size_t edges{};
    };

    // До расчёта границы edges == 0. Тогда проверяем только подъезд по прямому пути.
    template<class Passage>
    [[nodiscard]] static bool allows_review(const std::optional<Passage>& group, std::size_t edges) {
        if (!group) return true;
        // Согласованный проезд рассматривает вся группа.
        if (group->first || !group->lead_robot.empty() || group->shared.any() ||
            group->peer || group->joint || group->merge || group->peer_stop ||
            group->order || group->retained_order) return false;

        // Встречная заявка без выбранного лидера ограничивает длину объезда.
        // Сравнить его с ожиданием можно только до входа на встречное ребро.
        if (!edges) return true;
        return edges <= group->edge_limit &&
               (!group->contested_edge || edges < *group->contested_edge);
    }

    // Будущий шаг ограничивает объезд. Он не меняет очередь на основном пути.
    // При встрече на текущем шаге сохраняем обычный выбор проезда группы.
    template<class Passage>
    [[nodiscard]] static bool allows_queue_review(const std::optional<Passage>& group, std::size_t edges) {
        return !group || (group->edge_limit > 0 && !group->contested_edge && allows_review(group, edges));
    }

    [[nodiscard]] Choice choose(const Input& input);
    // Даже общий префикс проверяем по актуальным резервам и габаритам.
    [[nodiscard]] static GateResult approach(const Graph& graph, std::span<const TrafficOccupant> fleet,
        std::span<const ProtectedRoute> held, const ProtectedRoute& path, std::size_t count = 1);
    // Один срок на границе для попутного движения и встречной очереди.
    Tick limit_wait(const ProtectedRoute& path, Tick until);
    [[nodiscard]] bool expired(const ProtectedRoute& path, Tick now) const;
    [[nodiscard]] std::optional<Tick> deadline(const ProtectedRoute& path) const;
    // Предложение без изменения срока. Группа сначала сравнит все выезды.
    [[nodiscard]] std::optional<Choice> group_option(const Input&, const ProtectedRoute& leader) const;
    [[nodiscard]] std::optional<Tick> group_deadline(const Input&, const ProtectedRoute& leader) const;

private:
    struct PendingExit {
        std::string robot, key;
        std::uint32_t edge;
    };
    // Держим только срок и идентификаторы. Разрешение проезда сюда не попадает.
    struct Limit {
        std::string key;
        std::uint32_t version;
        std::size_t boundary;
        Tick until;
        std::optional<Tick> sync_until;
        std::string leader;
        std::string waiting_node;
        std::uint32_t revision{};
        std::string moving_node;
        std::optional<RouteRequest::Passage> crossing;
        std::size_t released{}; // Размер подтверждённой base ведущего.
        std::optional<PendingExit> pending_exit;
    };
    std::optional<Limit> limit_;
    bool missing_boundary_state(const Input& in);
    Tick sync_deadline(Tick now);
    Choice boundary_choice(const Input& in, Choice costs);
    Choice timed_choice(const Input& in, Choice costs, bool following, std::size_t approach);
    void remember_leader(const Input& in, bool following);
    bool handover(const Input& in) const;
    bool same_crossing(const Input& in) const;
    bool same_boundary(const ProtectedRoute& route) const;
};

} // namespace traffic
