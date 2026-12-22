#pragma once

#include "traffic/RouteEvaluation.hpp"

namespace traffic {

struct ContinuationRequest {
    // Locked сохраняет обязательные действия и принятую очередь.
    // Confirmed требует подтверждения остановки для текущего заказа и ревизии.
    enum class Tail { Locked, Review, Confirmed };
    const ProtectedRoute& plan;
    Tail tail;
    Time to_boundary; // мс до конца выданной base, только для прогноза
    Time wait_left;   // мс от снимка до прежнего срока. Повтор State его не продлевает.
    // Возвращает данные того же снимка для переданного шага и ревизии.
    std::function<DetourObservation(const ProtectedRoute&)> observe{};
    // Дополнительная остановка разрешена только при совместимых попутных заявках.
    std::function<bool(const ProtectedRoute&, std::size_t)> can_follow{};
};

struct RouteContinuation {
    enum class Action { Recheck, Continue, Follow, Approach, WaitForExit, WaitForBoundary, ReplaceTail };
    Action action = Action::Recheck;
    // Число новых рёбер от конца base. Только ReplaceTail использует новый путь.
    std::size_t edges = 0;
    std::optional<routing::Route> shortcut;
    // Время от конца base до той же цели. Нет оценки при неизвестном сроке освобождения.
    std::array<std::optional<RouteScore>, 2> scores{}; // текущий путь, короткая ветвь
    // Владелец занятого участка короткого пути. Его State нужен для пересмотра.
    std::string waiting_for;
};

// Сохраняем только геометрию. State, очереди и резервы проверяем на каждом снимке.
class ShortcutSearch {
public:
    const std::optional<routing::Route>& find(routing::Router&, std::uint32_t from, std::uint32_t goal);
private:
    struct Key {
        std::uint64_t network;
        std::uint32_t from, goal;
        bool operator==(const Key&) const = default;
    };
    std::optional<Key> key_;
    std::optional<routing::Route> path_;
};

// Один снимок. Результат не меняет заказ и не создаёт резервов.
[[nodiscard]] RouteContinuation review_continuation(const RouteScene&, const ContinuationRequest&,
                                                   ShortcutSearch* search = nullptr);

} // namespace traffic
