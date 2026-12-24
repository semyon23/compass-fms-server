#include "traffic/GrantQueue.hpp"

namespace traffic::grant_queue {

Check Review::select(bool changed, const LinkedTurns& linked,
                     std::span<const ForkReview::Growth> since_link,
                     const ProtectedRoute& proposed) const {
    // Исключение действует только для той же пары и точной границы первого резерва.
    if (changed && order_sensitive) {
        if (!linked_approach || since_link.size() != 1 ||
            !linked_approach_after(linked, *since_link.front().route, proposed))
            return Check::Replan;
    }
    if (dependent) return Check::Approach;
    if (changed || linked_first || linked_approach) return Check::Route;
    return Check::Current;
}

} // namespace traffic::grant_queue
