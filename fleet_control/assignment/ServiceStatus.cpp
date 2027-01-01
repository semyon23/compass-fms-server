#include "assignment/ServiceSchedule.hpp"

namespace fleet_control::planning::service {
namespace {

const Mission& current_job(const MissionCatalog& catalog, const Mission& saved) {
    if (const auto* job = catalog.latest(saved.id)) return *job;
    if (const auto* job = catalog.last_service(saved.requested_robot_id, saved.id)) return *job;
    return saved;
}

bool at_place(const MapPlanningContext& map, const Mission& job, const Space& space,
              const snapshots::Observation& seen) {
    const auto& robots = map.state().reservations.robots;
    const auto found = robots.find(job.requested_robot_id);
    if (found == robots.end() || found->second.unbounded) return false;
    const auto& actual = found->second.occupancy;
    const auto& facts = seen.state.facts;
    return actual && actual->confirmed && actual->observed_at == seen.observed_at &&
           (!actual->stationary || actual->stationary->sequence == seen.sequence) &&
           !facts.driving && !facts.route_pending && !facts.next_edge &&
           facts.node_id == job.service->approach && overlaps_stop(space, actual->space);
}

} // namespace

bool ServiceSchedule::same_registration(const Mission& job) const {
    return !registration_ || (!job.trace.registration.empty() &&
           registration_(job.requested_robot_id) == job.trace.registration);
}

void ServiceSchedule::stop_result(const StopCharging& stop, StopOutcome outcome) {
    const auto found = reservations_.find(stop.robot);
    if (found == reservations_.end()) return;
    auto& held = found->second;
    if (held.job.id == stop.mission && held.session == stop.session && held.stop == StopOutcome::Requested)
        held.stop = outcome;
}

void ServiceSchedule::remember_evaluation(const Input& input, const Result& result) {
    const auto& frame = input.frame;
    Evaluation evaluation{frame.revision, input.catalog_revision, frame.settings.clock,
                          frame.settings.state_timeout, result.partial, {}, result.evaluated};
    for (const auto& [id, reason] : result.waiting) {
        if (reason == Reason::Work || reason == Reason::AlreadyParked || reason == Reason::Reserved) continue;
        ServiceWait row{reason, {}, {}};
        if (const auto need = input.needs.find(id); need != input.needs.end()) row.type = need->second.type;
        else if (reason == Reason::IdleTimer) row.type = mission_planning_core::MissionType::Parking;
        else if (reason == Reason::NoExit) row.type = mission_planning_core::MissionType::ClearPath;
        else if (reason != Reason::MissingPower) row.type = mission_planning_core::MissionType::Charging;
        row.session = frame.readings.at(id).session;
        evaluation.waiting.emplace(id, std::move(row));
    }
    evaluation_ = std::move(evaluation);
}

Board ServiceSchedule::status(const MapPlanningContext& map, const MissionCatalog& catalog,
                              snapshots::ClockSample now) const {
    Board board;
    board.policy = policy_;
    const auto& env = map.environment().id;
    board.reconciled = map.inventory_ready() && map.inputs_available() && !map.has_replacement() &&
                       !map.needs_review() && !map.running() && map.state().unreconciled.empty() &&
                       map.state().connection_losses.empty();
    // A traffic right can block an approach without identifying an occupant of the station.
    const auto protect = [&](const traffic_planning_core::ReservationSpace& space) {
        for (const auto& resource : space.resources) {
            if (const auto* node = std::get_if<traffic_planning_core::NodeUse>(&resource))
                board.protected_nodes.insert(node->id);
            if (const auto* station = std::get_if<traffic_planning_core::StationUse>(&resource))
                board.protected_stations.insert(station->id);
        }
    };
    for (const auto& [id, record] : map.state().reservations.robots) {
        if (record.unbounded || !record.occupancy || !record.occupancy->confirmed) board.reconciled = false;
        if (record.occupancy) protect(record.occupancy->space);
        for (const auto& right : record.committed) protect(right.space);
    }
    for (const auto* job : catalog.services_on(env.map_id)) {
        const auto it = reservations_.find(job->requested_robot_id);
        if (it == reservations_.end() || it->second.job.id != job->id) board.reconciled = false;
    }
    const auto add = [&](const Mission& saved, const Space& space, snapshots::Milliseconds timeout,
                         bool occupied, bool charged, StopOutcome stop) {
        const auto& job = current_job(catalog, saved);
        const auto& id = job.requested_robot_id;
        const auto* seen = map.observation(id);
        if (!same_registration(job) || job.map_id != env.map_id || !job.service ||
            job.service->map_version != env.map_version || job.steps.size() != 1) {
            board.reconciled = false;
            return;
        }
        const bool current = seen && now.elapsed >= seen->observed_at && now.elapsed - seen->observed_at < timeout;
        if (!current) board.reconciled = false;
        const bool arrived = current && at_place(map, job, space, *seen);
        const bool active = job.state != "QUEUED" && job.state != "ASSIGNED";
        const bool leaving = occupied && current && (seen->state.facts.driving ||
                              seen->state.facts.node_id != job.service->approach);
        const auto state = !current ? PlaceState::Unknown :
            occupied || (active && arrived) ? PlaceState::Occupied : PlaceState::Reserved;
        if (!board.places.emplace(job.steps.front().node_id, ClaimStatus{job, state, leaving, charged, stop}).second)
            board.reconciled = false;
    };
    for (const auto& [id, held] : reservations_) {
        const auto* seen = map.observation(id);
        if (!seen || held.session != seen->state.stamp.session || held.environment != env) board.reconciled = false;
        add(held.job, held.space, held.timeout, false, held.charging_observed, held.stop);
    }
    for (const auto& [id, held] : occupied_)
        add(held.job, held.place, held.timeout, true, held.charging_observed, held.stop);

    if (evaluation_ && board.reconciled && evaluation_->inputs == map.input_revision() &&
        evaluation_->catalog == catalog.revision(env.map_id) && now.elapsed >= evaluation_->at.elapsed &&
        now.elapsed - evaluation_->at.elapsed < evaluation_->timeout) {
        board.waiting_current = true;
        board.evaluated_at = evaluation_->at.wall;
        board.partial = evaluation_->partial;
        board.waiting = evaluation_->waiting;
        for (const auto& pair : evaluation_->evaluated)
            board.evaluated[{pair.target_id, pair.arrival_node_id}].insert(pair.robot_id);
    }
    return board;
}

} // namespace fleet_control::planning::service
