#pragma once

#include "ReadyMissionSelection.hpp"

#include <array>
#include <chrono>
#include <optional>
#include <tuple>

namespace assignment {

using ReadyPairClock = std::chrono::steady_clock;
inline constexpr auto kReadyPairWait = std::chrono::milliseconds(500);

inline std::optional<ReadyPairClock::time_point> ready_pair_deadline(
    ReadyPairClock::time_point first_free, ReadyPairClock::time_point now, bool peer_working,
    Turn turn = Turn::Normal) {
    if (turn == Turn::Next) return std::nullopt;
    // Новые сигналы пробуждения не сдвигают срок первого освобождения.
    const auto deadline = first_free + kReadyPairWait;
    if (peer_working && now < deadline) return deadline;
    return std::nullopt;
}

inline std::span<Mission* const> ready_pair_cohort(std::span<Mission* const> queue) {
    if (queue.empty()) return queue;
    const auto& oldest = *queue.front();
    if (!oldest.requested_robot_id.empty()) return queue.first(1);

    const auto limit = std::min(queue.size(), kReadyMissionWindow);
    std::size_t count = 1;
    for (; count < limit; ++count) {
        const auto& mission = *queue[count];
        if (mission.map_id != oldest.map_id || mission.priority != oldest.priority ||
            !mission.requested_robot_id.empty() ||
            mission.created_at_ms - oldest.created_at_ms > kReadyMissionAgeGapMs) break;
    }
    return queue.first(count);
}

// Вторая машина выбирает из оставшихся заявок по действующему старшинству.
// Для пары сравниваем только подтверждённо свободные подходы с известным ETA.
template <typename Evaluate>
auto select_ready_partner(std::span<Mission* const> queue, std::size_t robot,
                          Evaluate&& evaluate, const ReadyTurns& turns) {
    const auto clear = [&](const Mission& mission, double limit, bool) {
        auto candidate = evaluate(mission, robot, limit);
        if (candidate && (!candidate->clear || !candidate->seconds)) candidate.reset();
        return candidate;
    };
    using Candidate = typename decltype(clear(std::declval<const Mission&>(), 0, true))::value_type;
    struct Partner {
        std::size_t offset;
        std::optional<std::size_t> overtaken;
        Candidate candidate;
    };

    for (std::size_t head = 0; head < queue.size(); ++head) {
        auto choice = select_ready_mission(queue.subspan(head), turns, clear);
        if (!choice.candidate) continue;
        return std::optional<Partner>{Partner{
            head + choice.offset, choice.counted_overtake ? std::optional{head} : std::nullopt,
            std::move(*choice.candidate)}};
    }
    return std::optional<Partner>{};
}

template <typename Evaluate>
auto select_ready_pair(std::span<Mission* const> cohort, std::array<std::size_t, 2> robots,
                       Evaluate&& evaluate, const ReadyTurns& turns) {
    constexpr double infinity = std::numeric_limits<double>::infinity();
    using Candidate = typename decltype(evaluate(std::declval<const Mission&>(), robots[0], infinity))::value_type;
    struct Pair {
        Candidate first;
        std::size_t second_robot;
        std::size_t second_offset;
    };
    std::optional<Pair> best;
    if (cohort.size() < 2 || robots[0] == robots[1]) return best;

    // Старейшая получает первое назначение. Сравниваем два распределения
    // по времени более поздней погрузки, затем по суммарному времени подходов.
    auto score = std::tuple{infinity, infinity, infinity};
    for (std::size_t i = 0; i < robots.size(); ++i) {
        auto first = evaluate(*cohort.front(), robots[i], infinity);
        if (!first || !first->seconds || !first->clear) continue;
        const auto other = robots[1 - i];
        auto second = select_ready_partner(cohort.subspan(1), other, evaluate, turns);
        if (!second) continue;
        const auto a = *first->seconds;
        const auto b = *second->candidate.seconds;
        const auto rank = std::tuple{std::max(a, b), a + b, a};
        if (rank < score) {
            score = rank;
            best = Pair{std::move(*first), other, 1 + second->offset};
        }
    }
    return best;
}

}  // namespace assignment
