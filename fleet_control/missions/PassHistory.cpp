#include "missions/PassHistory.hpp"

#include <utility>

namespace traffic {

PassHistory::Approaches PassHistory::begin(const std::function<bool(const std::string&)>& running) {
    // Ключом служит ожидающая миссия. Завершение лидера проверяется отдельно.
    const auto inactive = [&](const auto& entry) { return !running(entry.first); };
    std::erase_if(confirmations, inactive);
    std::erase_if(deferred_, inactive);
    return std::exchange(approaches_, {});
}

void PassHistory::pause() {
    // При неполном снимке прежние доказательства выезда больше не пригодны.
    // Разовая отсрочка на той же границе остаётся использованной.
    continuity = {};
    route_search = {};
    confirmations.clear();
}

TrafficSnapshot PassHistory::start_snapshot(
    std::uint64_t epoch, std::int64_t now_ms, std::vector<TrafficOccupant> fleet,
    const TrafficSnapshot::Bases& bases, const TrafficSnapshot::ReadState& live) {
    TrafficSnapshot snapshot(now_ms, std::move(fleet), bases, live);
    continuity.begin(epoch, snapshot.held(), snapshot.occupants());
    return snapshot;
}

bool PassHistory::defer_once(const std::string& mission, const JointBoundary& boundary) {
    return deferred_[mission].defer_once(boundary);
}

void PassHistory::expect_approach(const std::string& mission, JointApproach approach) {
    approaches_.emplace(mission, std::move(approach));
}

} // namespace traffic
