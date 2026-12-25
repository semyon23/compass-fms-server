#pragma once

#include "assignment/ReadyAllocation.hpp"
#include "traffic/PassageChoice.hpp"

#include <optional>
#include <span>

namespace assignment {

// Назначить можно только Idle. Для прогноза с последующим подъездом
// требуем ровно одно подтверждённое ребро до конца текущего заказа.
enum class Availability { Idle, Finishing, LastEdge };

// Одна пара «робот — заявка». Прогноз не даёт права запустить следующий заказ.
struct CandidateEvaluation {
    Availability availability;
    routing::Route approach; // От места освобождения до первой точки новой миссии.
    double empty_metres;
    std::optional<double> arrival_seconds; // От снимка. Неизвестное ожидание не равно нулю.
    traffic::PassageNeighbors same_goal;   // У кого здесь заканчивается текущий шаг.
    std::optional<traffic::PassageOption> departure; // Только для выезда свободного робота.
};

// Один расчёт на карту и проход назначения. Данные снимка, планы и планировщик
// остаются действительными до конца расчёта.
class CandidateEvaluator {
public:
    CandidateEvaluator(const traffic::RouteScene&, std::span<const traffic::PassageRoute>,
                       const traffic::AssignmentTraffic& traffic,
                       std::span<const traffic::ProtectedRoute> earlier = {});

    // Вход — допустимый IDLE или прогноз из finishing_moves с того же снимка.
    // Снимок хранит подтверждённый State и намерения предыдущих назначений.
    [[nodiscard]] std::optional<CandidateEvaluation> evaluate(
        const Mission&, const Start&, Availability) const;

private:
    bool matches(const Start&, Availability) const;
    std::optional<traffic::PassageOption> preview(
        const Mission&, const Start&, const routing::Route&) const;

    traffic::RouteScene scene_;
    std::span<const traffic::PassageRoute> routes_;
    const traffic::AssignmentTraffic& traffic_;
    std::span<const traffic::ProtectedRoute> earlier_;
    bool valid_ = false;
};

} // namespace assignment
