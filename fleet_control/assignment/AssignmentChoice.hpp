#pragma once

#include "assignment/CandidateEvaluation.hpp"
#include "assignment/StartForecast.hpp"

#include <cstddef>
#include <optional>
#include <span>

namespace assignment {

// Одна проверенная пара из текущего прохода. Допуск к рабочей точке проверяет вызывающий код.
struct AssignmentOffer {
    const Mission& job;
    Start start;
    CandidateEvaluation evaluation;
    const fms::v1::RobotStatus* state = nullptr; // Только для прогноза завершения.
};

// У текущего ожидания может ещё не быть нового MoveProgress.
// Владелец срока передаёт последний State даже в этом промежутке.
struct PendingArrival {
    const Mission& job;
    const ArrivalWait& wait;
    const fms::v1::RobotStatus* state;
};

struct AssignmentChoice {
    enum class Action { Recheck, StartHead, WaitForArrival, StartOther };
    // Владелец очереди может записать причину без повторного расчёта.
    enum class Reason {
        Ineligible, IncompleteSnapshot, NoIdleCandidate, BlockedDeparture, QueueOrder,
        UnknownTime, ProtectedTurn, FinishOnSite, FinishNearby, ClearAlternative
    };
    Action action = Action::Recheck;
    Reason reason = Reason::Ineligible;
    std::optional<std::size_t> selected; // Индекс предложения IDLE. При ожидании индекса нет.
    std::optional<ArrivalWait> wait;      // Копия срока для старшей заявки.
    bool counted_overtake = false;        // Учесть только после фактического выбора робота.
};

// Прерываем сравнение перед первой заявкой со специальными правилами.
[[nodiscard]] std::span<Mission* const> automatic_cohort(std::span<Mission* const> queue);

// Не задерживаем открытый выезд старшей заявки ради прогноза, если
// освобождённого исполнителя может забрать другая заявка той же карты.
[[nodiscard]] bool may_wait_nearby(std::span<Mission* const> queue);

// Очередь отсортирована MissionStore. previous относится только к её первой заявке.
// Сравнение не меняет очередь, действующий срок, задания и резервы.
[[nodiscard]] AssignmentChoice choose_assignment(
    const Graph&, routing::Router&, std::span<Mission* const> queue, const ReadyTurns&,
    std::span<const AssignmentOffer> offers, ArrivalWait::Time now,
    std::optional<PendingArrival> previous = {});

} // namespace assignment
