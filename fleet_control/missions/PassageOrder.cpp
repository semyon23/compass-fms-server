#include "missions/PassageOrder.hpp"

#include <algorithm>
#include <utility>

namespace traffic {

void PassageOrder::begin(std::uint64_t epoch, const std::function<bool(const std::string&)>& running) {
    epoch_ = epoch;
    waits_.clear();
    std::erase_if(turns_, [&](const auto& entry) { return !running(entry.first); });
}

void PassageOrder::sync(const Bases& bases) {
    // Подсказка относится к конкретной выданной base лидера и сеансу dispatch.
    std::erase_if(departures_, [&](const auto& entry) {
        const auto leader = bases.find(entry.first);
        return entry.second.epoch != epoch_ || leader == bases.end() || !entry.second.issued(leader->second);
    });

    // Не удаляем истёкший срок, пока робот остаётся на прежней границе.
    // Иначе через один проход он снова начнёт ждать с начала.
    std::erase_if(turns_, [&](const auto& entry) {
        const auto& route = entry.second.route;
        const auto owner = bases.find(route.robot);
        return owner == bases.end() || owner->second.key != route.key ||
               owner->second.edges.size() != route.reached;
    });
}

const DepartureOrder* PassageOrder::issued(DepartureOrder proposal, const ProtectedRoute& base,
                                           std::uint32_t revision) {
    // Укороченная выдача не подтверждает выезд всей группы.
    if (proposal.epoch != epoch_ || !proposal.issued(base)) return nullptr;
    proposal.revision = revision;
    return &departures_.insert_or_assign(base.robot, std::move(proposal)).first->second;
}

void PassageOrder::resume(const Review& review, const std::function<bool()>& full) {
    for (auto& [mission, turn] : turns_) {
        if (!turn.active) continue;
        if (full()) break; // Не теряем ещё не проверенные решения.
        turn.active = turn.epoch == epoch_ && review(mission, turn) == GroupTurn::Next::Hold;
    }
}

const GroupTurn* PassageOrder::consider(const std::string& mission, std::optional<GroupTurn> proposal,
                                       const Review& review) {
    if (!proposal) return nullptr;
    proposal->epoch = epoch_;
    if (review(mission, *proposal) != GroupTurn::Next::Hold) return nullptr;
    return &turns_.insert_or_assign(mission, std::move(*proposal)).first->second;
}

std::optional<PassageOrder::TimePoint> PassageOrder::pair_limit(
    const std::string& mission, const ProtectedRoute& path,
    const std::optional<DetourReview>& previous) const {
    auto limit = TimePoint::max();
    if (const auto it = turns_.find(mission); it != turns_.end()) {
        if (!it->second.pair || it->second.active) return {};
        limit = it->second.until;
    }
    if (previous && previous->route == path.key && previous->reached == path.reached)
        limit = std::min(limit, previous->until);
    return limit;
}

void PassageOrder::postpone(const std::string& mission, Wait reason) {
    // Подъезд не может ослабить уже установленный запрет группы.
    if (reason == Wait::Group) waits_.insert_or_assign(mission, reason);
    else waits_.try_emplace(mission, reason);
}

bool PassageOrder::held(const std::string& mission) const {
    const auto it = waits_.find(mission);
    return it != waits_.end() && it->second == Wait::Group;
}

} // namespace traffic
