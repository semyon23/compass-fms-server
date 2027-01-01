#include "alarms/MovementWarnings.hpp"

#include <format>
#include <string_view>
#include <tuple>
#include <utility>

namespace fleet_control::alarms {
namespace {

std::string_view describe(traffic_planning_core::WaitReason reason) {
    using enum traffic_planning_core::WaitReason;
    switch (reason) {
    case Occupied: return "occupied";
    case Committed: return "released route";
    case Pending: return "command pending";
    case RequiredExit: return "exit protected";
    case Section: return "passage occupied";
    case Spacing: return "clearance";
    }
    return "blocked";
}

} // namespace

std::vector<TrafficWarning> MovementWarnings::update(const planning::movement::Status& status) {
    if (!status.source || status.source->environment.map_id != status.map_id) return current();
    auto& previous = floors_[status.map_id];
    const auto& before = previous.source.environment;
    const auto& after = status.source->environment;
    if (previous.at > status.at ||
        std::tie(before.map_version, before.revision, previous.source.sequence) >=
            std::tie(after.map_version, after.revision, status.source->sequence)) return current();

    Floor next{*status.source, status.at, {}};
    for (const auto& cause : status.blocked) {
        auto since = status.at;
        const auto old = previous.waits.find(cause.mission);
        if (previous.source.environment == status.source->environment && old != previous.waits.end() &&
            old->second.cause.robot == cause.robot && old->second.cause.node == cause.node)
            since = old->second.since;
        auto [it, first] = next.waits.try_emplace(cause.mission, Wait{cause, since});
        if (!first && (cause.cyclic || (cause.owner_idle && !it->second.cause.cyclic)))
            it->second.cause = cause;
    }
    previous = std::move(next);
    return current();
}

std::vector<TrafficWarning> MovementWarnings::remove(const std::string& map) {
    floors_.erase(map);
    return current();
}

std::vector<TrafficWarning> MovementWarnings::current() const {
    std::vector<TrafficWarning> result;
    for (const auto& [id, floor] : floors_) {
        for (const auto& [mission, wait] : floor.waits) {
            const auto& item = wait.cause;
            const auto detail = std::format("{} at {}: {}{} ({})", item.robot, item.node,
                item.cyclic ? "mutual wait; " : "", describe(item.reason), item.owner);
            result.push_back({mission, item.robot, detail, warn_after(floor.at - wait.since, item.cyclic, item.owner_idle)});
        }
    }
    return result;
}

} // namespace fleet_control::alarms
