#include "fleet/PlanningObservations.hpp"

#include "fleet/PlanningInputs.hpp"

#include <google/protobuf/util/time_util.h>

#include <algorithm>
#include <cmath>
#include <utility>

namespace fleet_control::planning::snapshots {

bool motion_blocked_except_pause(const fms::v1::RobotStatus& status) {
    namespace api = fms::v1;
    const bool automatic = status.operating_mode() == api::OPERATING_MODE_AUTOMATIC ||
                           status.operating_mode() == api::OPERATING_MODE_SEMIAUTOMATIC;
    return !automatic || status.safety().field_violation() ||
           status.safety().emergency_stop() != api::EMERGENCY_STOP_NONE ||
           std::ranges::any_of(status.errors(), [](const auto& error) {
               return error.level() == api::ERROR_LEVEL_CRITICAL || error.level() == api::ERROR_LEVEL_FATAL;
           });
}

namespace {

using google::protobuf::util::TimeUtil;

std::optional<WallTime> received_at(const google::protobuf::Timestamp& stamp) {
    if (stamp.seconds() < 0 || stamp.seconds() > TimeUtil::kTimestampMaxSeconds ||
        stamp.nanos() < 0 || stamp.nanos() >= 1'000'000'000) return {};
    return WallTime{Milliseconds{TimeUtil::TimestampToMilliseconds(stamp)}};
}

bool same_passport(const fms::v1::RobotStatus& status, const fms::v1::StateEvidence& sample) {
    const auto& original = sample.factsheet_received_at();
    const auto& current = status.factsheet_received_at();
    return sample.has_factsheet_received_at() && status.has_factsheet_received_at() &&
           sample.factsheet_revision() == status.factsheet_revision() &&
           original.seconds() == current.seconds() && original.nanos() == current.nanos();
}

std::expected<MotionFacts, Issue> motion_facts(const fms::v1::RobotStatus& status) {
    const auto& order = status.observed_order();
    const auto& sample = order.sample();
    MotionFacts facts;
    facts.map_id = status.pose().map_id();
    facts.node_id = status.last_node_id();
    facts.position = {status.pose().x(), status.pose().y()};
    facts.mission_id = status.mission_id();
    facts.order_id = order.order_id();
    facts.order_update = order.update_id();
    facts.node_sequence = order.node_sequence();
    facts.route_pending = sample.route_pending();
    facts.idle = order.idle();
    facts.operating = sample.action_active();
    facts.interrupted = status.paused() || motion_blocked_except_pause(status);
    facts.charging = status.power().charging();
    facts.extension_requested = sample.new_base_request();
    if (!sample.next_edge_id().empty()) {
        if (!sample.next_edge_sequence()) return std::unexpected(Issue::WrongEdge);
        facts.next_edge = ReleasedEdge{sample.next_edge_id(), sample.next_edge_sequence()};
    } else if (sample.next_edge_sequence()) {
        return std::unexpected(Issue::WrongEdge);
    }

    if (!std::isfinite(sample.vx()) || !std::isfinite(sample.vy()) || !std::isfinite(sample.omega()))
        return std::unexpected(Issue::InvalidState);
    // Даже одна ненулевая компонента исключает стоянку. Для модуля нужны обе.
    facts.driving = status.driving() || sample.vx() != 0. || sample.vy() != 0.;
    if (sample.has_vx() && sample.has_vy()) facts.speed_mps = std::hypot(sample.vx(), sample.vy());
    if (sample.has_omega()) facts.angular_speed = sample.omega();
    return facts;
}

const fms::v1::StepStatus* running_step(const fms::v1::MissionStatus& status) {
    const fms::v1::StepStatus* current = nullptr;
    for (const auto& step : status.steps()) {
        if (step.node_id() != status.current_node_id()) continue;
        if (current || step.state() != fms::v1::STEP_STATE_RUNNING || !step.has_move()) return nullptr;
        current = &step;
    }
    return current;
}

} // namespace

std::optional<metrics::Order> order_timing(const std::string& instance, const fms::v1::RobotStatus& status) {
    if (!status.has_order_timing() || !status.observed_order().has_sample()) return {};
    const auto& timing = status.order_timing();
    const auto& sample = status.observed_order().sample();
    if (timing.observation_epoch() != sample.observation_epoch() || !timing.has_queued_at() ||
        timing.order_id().empty() || timing.mission_id().empty() || status.registration_id().empty()) return {};
    const auto queued = received_at(timing.queued_at());
    if (!queued) return {};
    metrics::Order event{timing.mission_id(), timing.order_id(), timing.update_id(),
                         {instance, timing.observation_epoch()}, status.registration_id(), *queued, timing.queued_tick_us()};
    if (timing.has_acknowledged_tick_us() && timing.has_acknowledged_at() && timing.header_id() <= sample.header_id()) {
        event.ack_at = received_at(timing.acknowledged_at());
        event.ack_us = timing.acknowledged_tick_us();
        event.header = timing.header_id();
    }
    return event;
}

bool older_reading(const fms::v1::RobotStatus& next, const fms::v1::RobotStatus& previous) {
    // Потеря связи и локализации действуют сразу, в том числе со старой копией State.
    if (next.connection() != fms::v1::CONNECTION_STATE_ONLINE || !next.localized()) return false;
    if (!next.observed_order().has_sample() || !previous.observed_order().has_sample()) return false;
    const auto& a = next.observed_order().sample();
    const auto& b = previous.observed_order().sample();
    if (a.observation_epoch() != b.observation_epoch()) return a.observation_epoch() < b.observation_epoch();
    if (a.header_id() < b.header_id()) return true;
    if (!next.has_last_state_at() || !previous.has_last_state_at()) return false;
    const auto time = received_at(next.last_state_at());
    return time && time < received_at(previous.last_state_at());
}

std::expected<LiveState, ReadFailure>
read_live_state(std::string dispatch_instance, const robot::RobotProfile& profile,
                const fms::v1::RobotStatus& status) {
    const auto fail = [&](Issue issue) { return std::unexpected(ReadFailure{Problem{issue, status.robot_id()}}); };
    if (dispatch_instance.empty()) return fail(Issue::WrongSession);
    if (status.connection() != fms::v1::CONNECTION_STATE_ONLINE || !status.localized() ||
        !status.has_pose() || !status.has_last_state_at() || !status.observed_order().has_sample())
        return fail(Issue::NoLiveState);

    const auto& sample = status.observed_order().sample();
    if (!same_passport(status, sample)) return fail(Issue::WrongProfile);
    const auto time = received_at(status.last_state_at());
    if (!time) return fail(Issue::InvalidTime);
    auto facts = motion_facts(status);
    if (!facts) return fail(facts.error());
    facts->charging_limits = profile.charging;
    if (status.has_power()) {
        const auto level = status.power().state_of_charge();
        if (!std::isfinite(level) || level < 0. || level > 100.) return fail(Issue::InvalidState);
        facts->charge_percent = level;
    }
    auto inputs = robot::inputs_from_status(profile, status);
    if (!inputs) return std::unexpected(ReadFailure{inputs.error()});

    StateStamp stamp{{std::move(dispatch_instance), sample.observation_epoch()}, sample.header_id(), *time};
    stamp.registration = status.registration_id();
    if (sample.has_received_tick_us() && sample.received_tick_us() >= 0)
        stamp.dispatch_tick_us = sample.received_tick_us();
    return LiveState{std::move(stamp), std::move(*facts), std::move(*inputs)};
}

std::expected<ConfirmedMove, Problem>
confirm_move(const IssuedMove& issued, const fms::v1::MissionStatus& status) {
    const auto& route = issued.route;
    const auto& id = route.id;
    const auto fail = [&](Issue issue) { return std::unexpected(Problem{issue, id.robot_id}); };
    if (id.robot_id.empty() || status.robot_id() != id.robot_id) return fail(Issue::WrongRobot);
    if (issued.mission_id.empty() || issued.mission_id != status.mission_id() ||
        id.order_id.empty() || id.step_id.empty() || id.step_id != status.current_node_id() ||
        status.state() != fms::v1::MISSION_STATE_RUNNING) return fail(Issue::WrongExecution);
    const auto* step = running_step(status);
    if (!step || !issued.attempt || step->attempts() != issued.attempt) return fail(Issue::WrongExecution);
    const auto& progress = step->move();
    if (progress.revision() != id.revision || progress.confirmed_revision() != id.revision ||
        !progress.update_rejected().empty()) return fail(Issue::WrongExecution);
    if (route.base_end > route.edges.size() || progress.released_nodes() != route.base_end + 1 ||
        progress.total_nodes() != route.edges.size() + 1 || progress.last_node_index() > route.base_end)
        return fail(Issue::OutsideBase);
    if (progress.last_node_id().empty()) return fail(Issue::WrongVisit);
    // Состояние исполнения подтверждает прогресс. Запрос продления читаем только из текущего State.
    return ConfirmedMove{route, issued.mission_id, issued.order_update, progress.last_node_index(),
                         progress.last_node_id(), progress.waiting_for_release(), issued.attempt};
}

} // namespace fleet_control::planning::snapshots
