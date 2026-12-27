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

namespace {

bool same_exit(const JointProgress& peer, std::uint32_t expected) {
    // Пока dispatch записывает команду, прогресс может отставать на одну ревизию.
    if (!peer.pending) return peer.revision == expected && peer.confirmed == expected;
    return *peer.pending == expected && peer.confirmed <= peer.revision &&
        peer.revision <= expected && expected - peer.confirmed <= 1;
}

bool same_approach(const JointApproach& hint, std::uint64_t epoch,
                   const JointProgress& owner, const JointProgress& peer) {
    if (!owner.at_boundary || owner.pending || owner.revision != owner.confirmed ||
        !same_exit(peer, hint.revision)) return false;

    const auto& base = owner.base;
    const auto& exit = peer.base;
    const JointBoundary here{base.key, base.version, owner.revision};
    if (base.robot != hint.owner_robot || exit.robot != hint.peer_robot || base.map != exit.map ||
        exit.edges.size() != JointPassage::exit_edges || !hint.same_pair(here, epoch, exit)) return false;

    const auto& [route, count] = hint.approach;
    return count && count < route.edges.size() && route.nodes.size() == route.edges.size() + 1 &&
        !base.nodes.empty() && base.reached == base.nodes.size() - 1 && base.nodes.back() == route.nodes.front();
}

void restore_current(PassHistory::Approaches& approaches, const ApproachReview& review) {
    for (auto it = approaches.begin(); it != approaches.end();) {
        const auto& [mission, hint] = *it;
        const auto owner = review.read(mission);
        const auto peer = review.read(hint.peer);
        if (!owner || !peer || !same_approach(hint, review.epoch, *owner, *peer)) {
            it = approaches.erase(it);
            continue;
        }

        // Защищаем только путь до точки ожидания. После ответа владелец проходит
        // обычную проверку безопасности с учётом уже выданных base.
        const auto& [route, count] = hint.approach;
        review.cycle.hold(owner->base, std::span(route.nodes).first(count + 1));
        if (peer->pending) review.postpone(mission);
        ++it;
    }
}

} // namespace

void PassHistory::restore_approaches(Approaches& ready, const ApproachReview& review) {
    restore_current(approaches_, review);
    // В ready попадают только решения для однократной повторной проверки.
    restore_current(ready, review);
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
