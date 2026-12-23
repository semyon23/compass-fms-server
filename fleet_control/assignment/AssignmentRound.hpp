#pragma once

#include "assignment/AssignmentChoice.hpp"

#include <string_view>
#include <variant>

namespace assignment {

// Допуск к рабочей точке зависит и от заявки, и от свободного робота.
struct AdmittedStart {
    const Mission& job;
    Start start;
};

struct FinishingStart {
    Start start;
    const fms::v1::RobotStatus* state;
};

// После сравнения передаём выбранный путь. Повторный поиск может дать другой путь.
// Индекс в списке свободных роботов недействителен после каждого назначения.
struct SelectedStart {
    std::size_t offset;
    std::string mission;
    Start start;
    routing::Route route;
    double nominal_seconds;
    std::optional<double> seconds;
    bool clear;
    bool counted_overtake;
};

struct AssignmentPlan {
    AssignmentChoice::Reason reason = AssignmentChoice::Reason::Ineligible;
    std::variant<std::monostate, ArrivalWait, SelectedStart> result;
};

[[nodiscard]] AssignmentPlan plan_assignment(
    const Graph&, routing::Router&, const CandidateEvaluator&, std::span<Mission* const> queue,
    const ReadyTurns&, std::span<const AdmittedStart>, std::span<const FinishingStart>,
    ArrivalWait::Time now, std::optional<PendingArrival> previous = {});

[[nodiscard]] std::string_view assignment_reason(AssignmentChoice::Reason);

} // namespace assignment
