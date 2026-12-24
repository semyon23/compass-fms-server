#pragma once

#include "traffic/GrantWindow.hpp"
#include <cstddef>
#include <functional>
#include <optional>
#include <span>

namespace traffic::passage {

// Граница первого подхода. Пустой результат означает, что пути не пересекаются.
// Ноль означает, что пересечение есть, но подъехать ближе нельзя.
std::optional<std::size_t> approach_limit(std::span<const std::uint32_t> path,
                                          std::span<const std::uint32_t> lead);

enum class Lead { Ordinary, Peer, Detour, Merge };
enum class Reply { Deferred, Refused, Reserved };
enum class Next { Compare, CheckApproach, CheckMerge, Finished };

struct Group {
    bool peer;
    bool detour_exit;
    bool merge_ready;

    // Для слияния нужны два места в этом проходе. Иначе сохраняем одиночный выбор.
    [[nodiscard]] Lead select(std::size_t slots) const;
};

// Выбираем следующий расчёт после ответа допуска. Сам расчёт резервов не меняет.
Next after_group(Lead lead, Reply reply, bool has_approach);

// Для группового выезда видим только перекрёстки в прежнем окне.
std::size_t scan_edges(std::size_t edges, bool group_exit);

// Если отказали, продолжаем поиск. Отсрочка задаёт порядок только для встречных.
// Попутный подъезд к общему узлу требует реального резерва лидера.
bool yields_to(Reply reply, bool following_merge);

struct Approach {
    const GrantWindow& window;
    std::span<const std::uint32_t> issued;
    std::span<const std::uint32_t> path;
    std::size_t clear;
    using Check = std::function<bool(std::size_t)>;
    Check opposing;
    Check can_wait;
    Check can_stop;
    Check can_stage;

    [[nodiscard]] std::optional<std::size_t> stop_before(std::size_t junction, bool following_merge) const;
};

} // namespace traffic::passage
