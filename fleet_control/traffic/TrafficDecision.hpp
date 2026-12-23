#pragma once

#include "traffic/RouteReview.hpp"
#include <functional>
#include <map>

namespace traffic {

// Предложение для одного робота. Полный путь остаётся у владельца плана или в gate.detour.
// Только после проверки очереди и места остановки предложение может стать новой base.
struct TrafficDecision {
    enum class Action { Extend, Detour, Approach, Wait, Recheck, RequestYield };
    enum class Reason { ClearPath, ShorterPath, Obstacle, Following, Junction, Boundary, PeerExit, ChangedInput };

    Action action;
    Reason reason;
    std::size_t edges = 0; // Новые рёбра от конца выданной base.
    bool replace_tail = false;
    std::string peer{};
    std::optional<RouteReview::Clock::time_point> until{};
};

// Один экземпляр на кандидата. Не хранит ссылок на MissionRunner и не выдаёт команд.
class ContinuationPlanner {
public:
    using Tail = ContinuationRequest::Tail;
    using Routes = std::map<std::string, ProtectedRoute>;
    // Обращаемся к данным сцены только тогда, когда требуется сравнение.
    using Evaluate = std::function<RouteContinuation(Tail, const routing::Route*)>;
    enum class Check { Physical, Compare, Recheck };

    struct Input {
        const ProtectedRoute& base;
        const ProtectedRoute& wanted;
        const Routes& routes;
        const DetourTiming& timing;
        bool independent; // Очередь и служебное движение допускают самостоятельный выбор.
        bool at_boundary; // Подтверждение остановки на текущем шаге и ревизии.
        bool on_detour;
        bool local_departure;
    };

    explicit ContinuationPlanner(Input input) : input_(input) {}

    // На ходу проверяем развилку до поиска очередного объезда.
    [[nodiscard]] Check prepare(const Evaluate&);
    // После физической проверки выбираем продолжение. При потере входных данных нужен новый проход.
    [[nodiscard]] bool review(GateResult&, bool grouped, const Evaluate&);
    void keep_group_route(GateResult&);
    void discard_turn() { applied_ = false; }

    const RouteContinuation& choice() const { return choice_; }
    const GateResult& original() const { return original_; }
    bool applied() const { return applied_; }

    // Ожидание у развилки запрещает попытку проехать по другому правилу в том же проходе.
    [[nodiscard]] std::optional<TrafficDecision> stop(std::optional<RouteReview::Clock::time_point> deadline) const;
    [[nodiscard]] TrafficDecision decide(const GateResult&) const;
    // Если соседу некуда отъехать, используем ранее проверенный путь.
    [[nodiscard]] TrafficDecision travel(const GateResult&) const;
    [[nodiscard]] bool request_yield(const GateResult&, std::optional<std::size_t> window_edges = {}) const;
    [[nodiscard]] std::size_t following_edges(const GateResult&) const;

private:
    bool changed_path() const;
    std::optional<Tail> review_mode(const GateResult&, bool grouped) const;
    Input input_;
    RouteContinuation choice_;
    GateResult original_;
    bool checked_ = false;
    bool contested_ = false;
    bool applied_ = false;
};

} // namespace traffic
