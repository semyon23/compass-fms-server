#include "reservations/Resources.hpp"

#include <algorithm>

namespace traffic_planning_core {
namespace reservations {

Relation relation(const ResourceUse& a, const ResourceUse& b) {
    if (const auto* first = std::get_if<SectionUse>(&a)) {
        const auto* second = std::get_if<SectionUse>(&b);
        if (!second || first->index != second->index) return Relation::Separate;
        if (first->exclusive || second->exclusive) return Relation::Exclusive;
        return first->forward == second->forward ? Relation::Following : Relation::Opposing;
    }
    return a == b ? Relation::Shared : Relation::Separate;
}

static bool shared_resource(const ReservationSpace& a, const ReservationSpace& b) {
    for (const auto& first : a.resources) {
        for (const auto& second : b.resources) {
            const auto match = relation(first, second);
            if (match != Relation::Separate && match != Relation::Following) return true;
        }
    }
    return false;
}

bool intersects(const ReservationSpace& a, const ReservationSpace& b) {
    return shared_resource(a, b) || a.area.overlaps(b.area, std::max(a.minimum_gap_m, b.minimum_gap_m));
}

// Только для уже обнаруженного конфликта. Не подменяем занятость нехваткой зазора.
bool spacing_only(const ReservationSpace& a, const ReservationSpace& b) {
    if (a.minimum_gap_m == 0 && b.minimum_gap_m == 0) return false;
    return !shared_resource(a, b) && !a.area.overlaps(b.area);
}

} // namespace reservations

using reservations::intersects;

bool TimeWindow::valid() const {
    return begin.count() >= 0 && (!end || begin < *end);
}

bool TimeWindow::overlaps(const TimeWindow& other) const {
    return valid() && other.valid() && (!end || other.begin < *end) && (!other.end || begin < *other.end);
}

std::optional<ReservationConflict> ReservationTable::blocker(const std::string& robot_id,
                                                             const ReservationSpace& space) const {
    if (robot_id.empty() || space.area.empty()) return ReservationConflict{robot_id, 0, space.visit, Protection::Unknown};
    for (const auto& [owner, records] : robots) {
        if (records.unbounded) return ReservationConflict{owner, 0, space.visit, Protection::Unknown};
        if (owner == robot_id) continue;
        if (records.occupancy && intersects(space, records.occupancy->space)) {
            return ReservationConflict{owner, records.occupancy->space.visit, space.visit, Protection::Occupied,
                                       reservations::spacing_only(space, records.occupancy->space)};
        }
        for (const auto& claim : records.committed) {
            if (intersects(space, claim.space)) {
                const auto reason = claim.pending_command ? Protection::Pending : Protection::Committed;
                return ReservationConflict{owner, claim.space.visit, space.visit, reason,
                                           reservations::spacing_only(space, claim.space)};
            }
        }
    }
    return std::nullopt;
}

std::vector<ReservationConflict> ReservationTable::forecasts(const std::string& robot_id,
    const ReservationSpace& space, const TimeWindow& window) const {
    std::vector<ReservationConflict> conflicts;
    if (!window.valid() || robot_id.empty() || space.area.empty()) {
        return {{robot_id, 0, space.visit, Protection::Unknown}};
    }
    for (const auto& [owner, records] : robots) {
        if (owner == robot_id) continue;
        for (const auto& plan : records.planned) {
            if (plan.interval && !window.overlaps(*plan.interval)) continue;
            if (intersects(space, plan.space)) {
                conflicts.push_back({owner, plan.space.visit, space.visit, Protection::Forecast,
                                     reservations::spacing_only(space, plan.space)});
            }
        }
    }
    return conflicts;
}

std::optional<reservations::BatchConflict> reservations::first_conflict(
    const ReservationTable& live, std::span<const SpaceRequest> requests) {
    for (std::size_t i = 0; i < requests.size(); ++i) {
        const auto& request = requests[i];
        if (auto conflict = live.blocker(request.robot_id, request.space)) return BatchConflict{i, *conflict};
        for (const auto& earlier : requests.first(i)) {
            if (earlier.robot_id != request.robot_id && intersects(earlier.space, request.space)) {
                return BatchConflict{i, {earlier.robot_id, earlier.space.visit, request.space.visit, Protection::Requested,
                                         spacing_only(earlier.space, request.space)}};
            }
        }
    }
    return std::nullopt;
}

std::optional<ReservationConflict> ReservationTable::check_batch(std::span<const SpaceRequest> requests) const {
    if (const auto blocked = reservations::first_conflict(*this, requests)) return blocked->conflict;
    return {};
}

} // namespace traffic_planning_core
