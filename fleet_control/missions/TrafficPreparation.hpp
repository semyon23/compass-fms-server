#pragma once

#include "missions/Mission.hpp"
#include "traffic/TrafficSnapshot.hpp"

#include <set>
#include <span>
#include <string>

namespace traffic {

// При неполных данных восстанавливаем не более одной команды за проход.
// Сохранённая очередь защищает конкретный шаг, включая попытку назначения.
inline void recover_one(std::span<Mission* const> active, const TrafficSnapshot::Bases& bases,
                        const std::set<std::string>& held_keys, const auto& queue) {
    for (const auto* mission : active) {
        const auto base = bases.find(mission->robot_id);
        if (base != bases.end() && held_keys.contains(base->second.key)) continue;
        if (queue(*mission)) break;
    }
}

} // namespace traffic
