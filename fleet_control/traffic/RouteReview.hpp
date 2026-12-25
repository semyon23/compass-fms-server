#pragma once

#include "traffic/RouteContinuation.hpp"
#include <chrono>
#include <string_view>

namespace traffic {

[[nodiscard]] std::string_view action_name(RouteContinuation::Action action);

// Частичное разрешение может защищать выезд. Сравниваем только полный объезд
// или продолжение ранее изменённого пути.
[[nodiscard]] bool can_review_passage(const GateResult&, std::size_t issued_nodes, bool on_detour);

// На один план миссии. Решение и разрешения не переживают снимок.
// Храним геометрию поиска и срок первого ожидания на выбранной развилке.
class RouteReview {
public:
    using Clock = std::chrono::steady_clock;
    [[nodiscard]] RouteContinuation evaluate(const RouteScene&, ContinuationRequest, Clock::time_point now);
    // Срок нужен только для пробуждения. Право проезда зависит от нового снимка.
    [[nodiscard]] std::optional<Clock::time_point> deadline() const {
        return wait_ ? std::optional(wait_->until) : std::nullopt;
    }
    [[nodiscard]] std::optional<Clock::time_point> deadline_for(const ProtectedRoute& path) const {
        if (!wait_ || wait_->key != path.key || wait_->version != path.version ||
            path.reached > wait_->fork) return {};
        return wait_->until;
    }
private:
    ShortcutSearch search_;
    struct Wait {
        std::string key;
        std::uint32_t version;
        std::size_t fork; // Абсолютный индекс. Подъезд по общим рёбрам его не меняет.
        Clock::time_point until;
    };
    std::optional<Wait> wait_;
};

// Накладываем выбор на результат проверки резервов до формирования заявки.
// Возвращает true только при изменении предложения. Реальная base остаётся прежней.
[[nodiscard]] bool apply_continuation(const RouteContinuation&, const ProtectedRoute& base,
    const ProtectedRoute& plan, GateResult& gate);

// Для короткого пути действуют те же правила встречного движения и остановки.
[[nodiscard]] bool usable_turn(const GrantWindow&, const ProtectedRoute& base, const routing::Route& path,
    std::size_t clear, Time remaining, const FixedRouteGate::CanWait& can_wait,
    const std::function<bool(std::size_t)>& opposing, const std::function<bool(std::size_t)>& admitted);

} // namespace traffic
