#include "planning/MapPlanningContext.hpp"

#include <cmath>
#include <utility>

namespace fleet_control::planning {

MapResult<> MapPlanningContext::synchronize_step(const assignment::Binding& binding, std::uint32_t add_attempt,
                                                 snapshots::ConfirmedMove move, snapshots::Milliseconds now,
                                                 snapshots::Milliseconds state_timeout) {
    const auto& id = move.issued.id.robot_id;
    auto entry = verified_robot(id);
    if (!entry) return std::unexpected(entry.error());
    auto& robot = **entry;
    const auto invalid = std::unexpected(PlanningFailure{MapFailure::WrongExecution, id});
    if (!inputs_available_ || replacement_ || robot.expired || robot.pending || robot.retired ||
        robot.binding_stopped || !robot.binding || !robot.move ||
        robot.add_attempt != add_attempt || (robot.settled && robot.settled->rejected()) ||
        binding.source != robot.binding->source || binding.assignment.candidate != robot.binding->assignment.candidate ||
        binding.source.environment != environment_->id || !binding.matches(move)) return invalid;
    const auto& seen = *robot.history.latest();
    const auto& facts = seen.state.facts;
    if (now < seen.observed_at || now - seen.observed_at > state_timeout || facts.interrupted ||
        !snapshots::confirms_boundary(*environment_, seen.state, move)) return invalid;

    const auto& before = *robot.move;
    if (binding.step == robot.binding->step) {
        if (move.issued.id != before.issued.id || move.order_update != before.order_update ||
            move.issued.edges != before.issued.edges || move.issued.base_end != before.issued.base_end ||
            !snapshots::continues(before, move)) return invalid;
        move.issued = before.issued;
        return record_move(std::move(move));
    }

    auto next = *robot.binding;
    next.step = binding.step;
    if (!snapshots::at_reported_node(*environment_, seen.state, move.issued, move.confirmed_visit) ||
        seen.sequence <= robot.move_sequence || facts.operating || facts.driving ||
        facts.speed_mps.value_or(0.) != 0. || facts.angular_speed.value_or(0.) != 0. ||
        !next.follows(*robot.binding, before, move) || !may_move(next)) return invalid;
    if (robot.load || !next.cargo_confirmed(seen.state))
        return std::unexpected(PlanningFailure{MapFailure::UnconfirmedLoad, id});

    // Перед следующим продлением ядро должно принять новую защиту и снять старую в одном расчёте.
    robot.retired = before.issued.id;
    if (next.step.index != robot.binding->step.index)
        robot.remember_arrival(before.issued, before.issued.base_end);
    robot.wait.interrupt(observations_.waits());
    robot.settled.reset();
    robot.diagnostics = {};
    robot.binding = std::move(next);
    robot.move = std::move(move);
    robot.move_sequence = seen.sequence;
    ++robot.revision;
    inputs_changed();
    return {};
}

} // namespace fleet_control::planning
