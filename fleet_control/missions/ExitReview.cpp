#include "missions/ExitReview.hpp"
#include "traffic/TrafficSnapshot.hpp"

namespace traffic {

ExitReview::Result ExitReview::check(const ExitConfirmation& saved, const Peer& peer,
    const std::function<bool(std::uint32_t)>& can_wait,
    const std::function<bool(const ProtectedRoute&)>& clear_after) const {
    const auto* job = peer.mission;
    const auto* state = peer.state;
    if (!at_boundary || !job || job->state != "RUNNING" || job->robot_id != saved.robot ||
        job->current_step != static_cast<int>(saved.step) || !peer.base || !peer.progress ||
        !state || !state->localized() || !state->has_pose() || state->pose().map_id() != map_id ||
        (!saved.extended_from && !can_wait(waiting.nodes.back()))) return Result::Replan;

    if (!TrafficSnapshot::fresh_state_time(*state, now_ms)) return Result::Replan;

    const auto result = saved.check(tick, waiting, revision, epoch, *peer.base, peer.attempt,
                                    *peer.progress, peer.command, *state);
    // Новый резерв третьего робота может закрыть выезд ещё до ответа лидера.
    if (result == Result::Pending && !clear_after(*peer.base)) return Result::Replan;
    return result;
}

ExitReview::Result ExitReview::apply(const ExitConfirmation& saved, Result result,
    const ProtectedRoute* peer, const std::string& mission, std::map<std::string, DetourWait>& waits) {
    if (saved.extended_from) {
        // Продление меняет ревизию прежнего ожидания. Его срок остаётся прежним.
        const auto prior = waits.find(mission);
        return prior == waits.end() ? Result::Replan : saved.continue_wait(prior->second, result);
    }
    // У встречной группы уже есть очередь. Не заменяем её ожиданием одной пары.
    if (!saved.queued_exit && (result == Result::Confirmed || result == Result::Expired)) {
        if (!peer) return Result::Replan;
        waits.insert_or_assign(mission, saved.handoff(*peer, result));
    }
    return result;
}

} // namespace traffic
