#include "traffic/DeadlockPlanner.hpp"
#include "traffic/Deadlock.hpp"

#include <algorithm>

namespace traffic {

DeadlockReview DeadlockPlanner::review(std::span<const WaitEdge> waits, GrantTime now) {
    std::erase_if(retry_, [now](const auto& entry) { return entry.second <= now; });
    std::vector<TrafficDependency> dependencies;
    dependencies.reserve(waits.size());
    for (const auto& wait : waits) dependencies.push_back({wait.robot, wait.blocker});

    DeadlockReview result;
    result.cyclic.resize(waits.size());
    for (const auto& cycle : waiting_cycles(dependencies)) {
        // Выдача одному участнику разрывает зависимость для всей цепочки.
        if (std::ranges::any_of(cycle, [&](auto i) { return waits[i].handled; })) continue;
        for (auto i : cycle) result.cyclic[i] = true;

        // Один поиск за проход. Более длинные циклы остаются видны оператору.
        if (result.pair || cycle.size() != 2) continue;
        const auto& a = waits[cycle[0]];
        const auto& b = waits[cycle[1]];
        if (!a.can_replace_tail || !b.can_replace_tail || a.map != b.map) continue;

        // Перестановка роботов не должна обнулять паузу после неудачного поиска.
        const auto ids = std::minmax(a.robot, b.robot);
        if (!retry_.try_emplace({std::string(ids.first), std::string(ids.second)},
                                now + std::chrono::seconds(2)).second) continue;
        result.pair = DeadlockPair{{cycle[0], cycle[1]}, a.opposing_stop || b.opposing_stop};
    }
    return result;
}

} // namespace traffic
