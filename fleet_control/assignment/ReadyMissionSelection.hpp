#pragma once

#include "assignment/ReadyTurns.hpp"
#include "missions/Mission.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <utility>

namespace assignment {

inline constexpr std::size_t kReadyMissionWindow = 8;
inline constexpr std::int64_t kReadyMissionAgeGapMs = 5'000;

// На входе непустой остаток очереди MissionStore, отсортированный по приоритету
// и времени создания. evaluate возвращает лучшего робота для миссии вместе с
// необязательным ETA и признаком свободного пути. Последний аргумент evaluate
// требует полностью свободный путь. Оценка ничего не назначает.
template <typename Evaluate>
auto select_ready_mission(std::span<Mission* const> queue, const ReadyTurns& turns, Evaluate&& evaluate) {
    constexpr double infinity = std::numeric_limits<double>::infinity();
    const Mission& oldest = *queue.front();
    const bool protect_oldest = turns.protected_job(oldest);
    auto first = evaluate(oldest, infinity, false);
    struct Selection {
        std::size_t offset;
        decltype(first) candidate;
        bool counted_overtake;
    };
    if (!first || queue.size() == 1 || !oldest.requested_robot_id.empty() ||
        (protect_oldest && first->clear)) {
        return Selection{0, std::move(first), false};
    }

    decltype(first) best;
    std::size_t selected = 0;
    double limit = first->seconds.value_or(infinity);
    const auto count = std::min(queue.size(), kReadyMissionWindow);
    for (std::size_t i = 1; i < count; ++i) {
        const Mission& candidate = *queue[i];
        // Сохраняем старшинство между партиями и порядок ручных назначений.
        if (candidate.priority != oldest.priority || !candidate.requested_robot_id.empty() ||
            candidate.created_at_ms - oldest.created_at_ms > kReadyMissionAgeGapMs) break;
        if (candidate.map_id != oldest.map_id) continue;

        if (limit == 0) break;
        // После возврата более старой заявки защищённая может стоять
        // в середине. Даже медленный свободный подход закрывает обгон.
        if (turns.protected_job(candidate)) {
            auto open = evaluate(candidate, infinity, true);
            if (open && open->clear) {
                if (open->seconds && *open->seconds < limit) {
                    selected = i;
                    best = std::move(open);
                }
                break;
            }
        }
        auto next = evaluate(candidate, limit, false);
        // Равный ETA и неизвестное ожидание сохраняют позицию в очереди.
        if (next && next->seconds && *next->seconds < limit) {
            limit = *next->seconds;
            best = std::move(next);
            selected = i;
        }
    }
    if (!best) return Selection{0, std::move(first), false};
    if (first->clear) return Selection{selected, std::move(best), true};

    // Быстрый путь с ожиданием может выиграть оценку. При обгоне отдельно
    // проверяем возможность отправить старшую сейчас по свободному пути.
    auto clear = evaluate(oldest, infinity, true);
    if (protect_oldest && clear) return Selection{0, std::move(clear), false};
    return Selection{selected, std::move(best), clear.has_value()};
}

}  // namespace assignment
