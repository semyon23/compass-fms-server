#pragma once

#include "traffic/RouteEvaluation.hpp"
#include <string_view>

namespace traffic {

struct ContinuationRequest;

// Оценка от подтверждённой границы base до одной и той же цели.
struct PassageOption {
    enum class Result {
        Invalid, Wait, Approach, Drive, NoStop, UnknownExit, Deadline, PriorGrant, LostExit, NoGain
    };
    Result result = Result::Invalid;
    std::size_t clear{}, edges{}; // Свободные рёбра и проверенный подъезд от границы.
    double metres{};
    std::string blocker;
    std::optional<Time> release; // Прогноз в мс. Пустое значение не означает свободный путь.
    std::optional<RouteScore> score;
    PassageGroup group;
    PassageNeighbors neighbors;
    std::set<std::string> at_stop; // Чьи маршруты проходят через место остановки.
    std::set<std::string> delayed; // Кто потеряет доступный сейчас выезд.
};

struct PassageChoice {
    // Индекс 0 — текущий план. Далее варианты в порядке входных путей.
    std::vector<PassageOption> options;
    std::optional<std::size_t> selected; // Нет выбора — повторить расчёт по новым данным.
};

[[nodiscard]] std::string_view passage_result_name(PassageOption::Result);

// earlier — проверенные предложения для тех, кого очередь уже пропустила первым.
// Это расчёт. Он не меняет ни порядок, ни фактически выданные разрешения.
[[nodiscard]] PassageChoice compare_passage_routes(
    const RouteScene&, const ContinuationRequest&, std::span<const PassageRoute> routes,
    std::span<const routing::Route> alternatives, std::span<const ProtectedRoute> earlier = {});

} // namespace traffic
