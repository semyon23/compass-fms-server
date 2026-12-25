#include "missions/TrafficChanges.hpp"
#include "traffic/TrafficSnapshot.hpp"
#include "fms_types.pb.h"

#include <algorithm>
#include <string>

namespace traffic {
namespace {
using fms::v1::RobotStatus;

// Повтор с новой меткой времени важен, только если изменил пригодность данных.
int freshness(const RobotStatus& state, std::int64_t now) {
    const auto at = TrafficSnapshot::fresh_state_time(state, now);
    if (!at) return 0;
    if (now - *at <= DetourTiming::max_state_review) return 3;
    return now - *at <= DetourTiming::limits.max_sample_age ? 2 : 1;
}

bool blocked(const RobotStatus& s) {
    return s.connection() != fms::v1::CONNECTION_STATE_ONLINE || s.paused() ||
        s.safety().field_violation() || s.safety().emergency_stop() != fms::v1::EMERGENCY_STOP_NONE ||
        std::ranges::any_of(s.errors(), [](const auto& error) {
            return error.level() == fms::v1::ERROR_LEVEL_CRITICAL || error.level() == fms::v1::ERROR_LEVEL_FATAL;
        });
}
} // namespace

TrafficChanges::Robot TrafficChanges::robot(const RobotStatus* before, const RobotStatus& s,
                                           std::int64_t now) {
    // Потеря связи и изменение габаритов важны даже без нового прогресса.
    if (!before || before->robot_id() != s.robot_id() || before->connection() != s.connection() ||
        before->operating_mode() != s.operating_mode() || before->paused() != s.paused() ||
        blocked(*before) != blocked(s) || before->localized() != s.localized() ||
        before->has_pose() != s.has_pose() || before->pose().map_id() != s.pose().map_id() ||
        before->has_traffic_body_radius() != s.has_traffic_body_radius() ||
        before->traffic_body_radius() != s.traffic_body_radius() ||
        before->traffic_load_radius() != s.traffic_load_radius()) return Robot::Context;

    const auto& a = before->observed_order();
    const auto& b = s.observed_order();
    if (before->mission_id() == s.mission_id() && before->last_node_id() == s.last_node_id() &&
        before->driving() == s.driving() && before->has_observed_order() == s.has_observed_order() &&
        a.order_id() == b.order_id() && a.update_id() == b.update_id() &&
        a.node_sequence() == b.node_sequence() && a.idle() == b.idle() &&
        freshness(*before, now) == freshness(s, now)) return Robot::Same;
    // Свежий State активного заказа всё равно сверяем с прогрессом шага.
    if (!TrafficSnapshot::fresh_state_time(s, now)) return Robot::Context;
    return s.mission_id().empty() || !s.has_observed_order() || b.idle() ? Robot::Context : Robot::Move;
}

bool TrafficChanges::progress(const fms::v1::MoveProgress& a, const fms::v1::MoveProgress& b) {
    return a.last_node_id() != b.last_node_id() || a.last_node_index() != b.last_node_index() ||
        a.released_nodes() != b.released_nodes() || a.total_nodes() != b.total_nodes() ||
        a.revision() != b.revision() || a.confirmed_revision() != b.confirmed_revision() ||
        a.waiting_for_release() != b.waiting_for_release() || a.base_requested() != b.base_requested() ||
        a.update_rejected() != b.update_rejected();
}

bool TrafficChanges::Step::matches(const RobotStatus& s, std::string_view source, std::int64_t now) const {
    return same_order(s, source, now) && s.last_node_id() == move.last_node_id() &&
           s.observed_order().node_sequence() == 2ULL * move.last_node_index();
}

bool TrafficChanges::Step::same_order(const RobotStatus& s, std::string_view source, std::int64_t now) const {
    if (sending || instance.empty() || source != instance || !attempt || mission.empty() || robot.empty() ||
        robot != s.robot_id() || mission != s.mission_id() || !s.has_observed_order() ||
        blocked(s) || !TrafficSnapshot::fresh_state_time(s, now) || !move.update_rejected().empty() ||
        move.revision() != move.confirmed_revision() || move.last_node_id().empty() ||
        move.last_node_index() >= move.released_nodes() || move.released_nodes() > move.total_nodes())
        return false;
    // При создании шага dispatch уже знает первый узел. Это ещё не
    // подтверждение остановки на границе разрешённого участка.
    if (move.last_node_index() + 1 == move.released_nodes() &&
        move.released_nodes() < move.total_nodes() && (!move.waiting_for_release() || s.driving()))
        return false;
    const auto& order = s.observed_order();
    if (order.idle() || order.update_id() != move.confirmed_revision())
        return false;
    // Одинаковый узел у двух шагов ещё не означает приём нового заказа.
    auto expected = std::string(mission) + "-s" + std::to_string(index);
    if (attempt > 1) expected += "-a" + std::to_string(attempt);
    return order.order_id() == expected;
}

} // namespace traffic
