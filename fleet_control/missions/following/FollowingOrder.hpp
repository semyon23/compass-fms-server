#pragma once

#include "missions/following/FollowingReview.hpp"
#include "traffic/GroupDetour.hpp"

namespace traffic {

// Лидер уже получил base. Сравнение может только отложить объезд ведомого.
struct FollowingOrder {
    const DepartureOrder& order;
    const ProtectedRoute& leader;
    const DetourObservation& motion;
    std::span<const TrafficOccupant> fleet;
    std::span<const ReadyPassage> waiting; // Все остальные, в сохранённом порядке.

    struct Decision {
        GroupTurn::Cost queued, following, detour;
        enum class Best { Queued, Following, Detour } best;
        FollowingReview::Choice choice;
    };

    [[nodiscard]] std::optional<Decision> compare(FollowingReview& review,
        const FollowingReview::Input& request, std::size_t detour_edges) const;
};

} // namespace traffic
