#include "missions/PassHistory.hpp"

#include <utility>

namespace traffic {

PassHistory::Approaches PassHistory::begin(const Check& running, bool early, const Check& pending) {
    // Ключом служит ожидающая миссия. Завершение лидера проверяется отдельно.
    const auto inactive = [&](const auto& entry) { return !running(entry.first); };
    std::erase_if(confirmations, inactive);
    std::erase_if(deferred_, inactive);
    if (!early) awaiting_.clear();
    std::erase_if(approaches_, inactive);
    auto ready = std::exchange(approaches_, {});
    if (early && pending) {
        for (auto it = ready.begin(); it != ready.end();) {
            if (pending(it->second.peer)) approaches_.insert(ready.extract(it++));
            else ++it;
        }
    }
    return ready;
}

void PassHistory::pause() {
    // При неполном снимке прежние доказательства выезда больше не пригодны.
    // Разовая отсрочка на той же границе остаётся использованной.
    continuity = {};
    route_search = {};
    confirmations.clear();
    awaiting_.clear();
    approaches_.clear();
}

TrafficSnapshot PassHistory::start_snapshot(
    std::uint64_t epoch, std::int64_t now_ms, std::vector<TrafficOccupant> fleet,
    const TrafficSnapshot::Bases& bases, const TrafficSnapshot::ReadState& live) {
    TrafficSnapshot snapshot(now_ms, std::move(fleet), bases, live);
    continuity.begin(epoch, snapshot.held(), snapshot.occupants());
    return snapshot;
}

bool PassHistory::defer_once(const std::string& mission, const JointBoundary& boundary) {
    // Пришла новость о другом роботе. На том же рубеже всё ещё ждём
    // нужный State, но только до ранее назначенной проверки.
    if (deferred_[mission].defer_once(boundary)) awaiting_.insert(mission);
    return awaiting_.contains(mission);
}

void PassHistory::expect_approach(const std::string& mission, JointApproach approach) {
    approaches_.emplace(mission, std::move(approach));
}

} // namespace traffic
