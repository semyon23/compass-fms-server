#include "planning/snapshots/ObservationHistory.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <tuple>
#include <utility>

namespace fleet_control::planning::snapshots {
namespace {

bool same_inventory(const mission_planning_core::Load& left, const mission_planning_core::Load& right) {
    const auto fields = [](const auto& load) {
        return std::tie(load.load_id, load.load_type, load.mass_kg, load.position, load.dimensions);
    };
    return fields(left) == fields(right);
}

bool same_facts(const LiveState& a, const LiveState& b) {
    if (a.facts != b.facts || a.robot.assignment.has_value() != b.robot.assignment.has_value()) return false;
    const auto& left = *a.robot.motion.geometry;
    const auto& right = *b.robot.motion.geometry;
    if (a.robot.motion.max_speed_mps != b.robot.motion.max_speed_mps ||
        left.device_height_m != right.device_height_m ||
        left.profile_id != right.profile_id || left.heading_rad != right.heading_rad ||
        left.loads != right.loads || a.robot.motion.load_speed_limit_mps != b.robot.motion.load_speed_limit_mps)
        return false;
    return !a.robot.assignment || std::ranges::equal(a.robot.assignment->current_loads,
                                                     b.robot.assignment->current_loads, same_inventory);
}

} // namespace

bool LiveState::valid_reading() const {
    const auto& geometry = robot.motion.geometry;
    return !facts.map_id.empty() && !facts.node_id.empty() &&
           std::isfinite(facts.position.x) && std::isfinite(facts.position.y) &&
           (!facts.speed_mps || (std::isfinite(*facts.speed_mps) && *facts.speed_mps >= 0.)) &&
           (!facts.angular_speed || std::isfinite(*facts.angular_speed)) &&
           geometry && !geometry->profile_id.empty() && geometry->heading_rad && std::isfinite(*geometry->heading_rad);
}

ObservationHistory::ObservationHistory(std::string robot_id, Session session, std::uint64_t last_sequence)
    : robot_id_(std::move(robot_id)), session_(std::move(session)), sequence_(last_sequence) {}

std::expected<Change, Problem> ObservationHistory::accept(LiveState state, ClockSample arrival,
                                                          Milliseconds max_age) {
    const auto& stamp = state.stamp;
    if (robot_id_.empty() || state.robot.motion.robot_id != robot_id_ ||
        (state.robot.assignment && state.robot.assignment->robot_id != robot_id_))
        return std::unexpected(Problem{Issue::WrongRobot, robot_id_});
    if (session_.dispatch_instance.empty() || stamp.session != session_)
        return std::unexpected(Problem{Issue::WrongSession, robot_id_});
    if (latest_) {
        const auto& previous = latest_->state.stamp;
        if (stamp.header_id == previous.header_id) return Change::Duplicate;
        if (stamp.header_id < previous.header_id) return Change::OutOfOrder;
    }
    if (!state.valid_reading()) return std::unexpected(Problem{Issue::InvalidState, robot_id_});
    if (max_age <= Milliseconds::zero() || stamp.received_at < WallTime{} || arrival.wall < stamp.received_at ||
        arrival.elapsed < arrival.wall - stamp.received_at || sequence_ == std::numeric_limits<std::uint64_t>::max())
        return std::unexpected(Problem{Issue::InvalidTime, robot_id_});

    // Вычитаем задержку доставки один раз. При повторном расчёте исходное время неизменно.
    const auto observed_at = arrival.elapsed - (arrival.wall - stamp.received_at);
    if (latest_ && (stamp.received_at < latest_->state.stamp.received_at || observed_at < latest_->observed_at))
        return Change::OutOfOrder;
    const bool refresh = latest_ && arrival.elapsed - latest_->observed_at <= max_age &&
                         !state.facts.extension_requested && same_facts(latest_->state, state);
    latest_ = Observation{std::move(state), ++sequence_, observed_at};
    return refresh ? Change::Refreshed : Change::Updated;
}

} // namespace fleet_control::planning::snapshots
