#include "traffic/TrafficSnapshot.hpp"

#include "fms_types.pb.h"
#include <google/protobuf/util/time_util.h>

#include <algorithm>
#include <limits>
#include <stdexcept>
#include <utility>

namespace traffic {

StepSnapshot StepSnapshot::read(const fms::v1::MoveProgress& p, bool current_stream, bool sending) {
    const bool confirmed = p.revision() == p.confirmed_revision() && p.update_rejected().empty();
    const bool tail = p.released_nodes() < p.total_nodes();
    const bool boundary = p.waiting_for_release() && p.last_node_index() + 1 == p.released_nodes();
    return {
        .released = p.released_nodes(),
        .waiting = confirmed && tail && boundary && current_stream,
        .can_review = confirmed && tail && !sending && p.revision() != std::numeric_limits<std::uint32_t>::max(),
        .current_stream = current_stream
    };
}

std::optional<std::size_t> StepSnapshot::opposing_anchor() const {
    if (!can_review || !current_stream || released == 0) return {};
    return released - 1;
}

std::optional<std::string_view> StepSnapshot::index_approach(
    IntersectionRequests& index, std::string_view map, std::span<const std::string> path,
    std::size_t candidate) const {
    if (!can_review || released >= path.size()) return {};
    constexpr auto horizon = GrantWindow::intersection_lookahead;
    const auto tail = path.subspan(released);
    for (std::size_t i = 0; i + 1 < tail.size() && i < horizon; ++i)
        index.add(map, tail[i], candidate);
    if (waiting && tail.size() <= horizon) return tail.back();
    return {};
}

std::optional<std::int64_t> TrafficSnapshot::usable_at(const fms::v1::RobotStatus* robot, std::int64_t now_ms) {
    if (!robot || robot->paused() || robot->safety().field_violation() ||
        robot->safety().emergency_stop() != fms::v1::EMERGENCY_STOP_NONE) return {};
    const auto& stamp = robot->last_state_at();
    if (stamp.seconds() == 0 && stamp.nanos() == 0) return {};
    const auto at = google::protobuf::util::TimeUtil::TimestampToMilliseconds(stamp);
    if (at > now_ms || now_ms - at > DetourTiming::state_interval) return {};
    for (const auto& error : robot->errors())
        if (error.level() == fms::v1::ERROR_LEVEL_CRITICAL ||
            error.level() == fms::v1::ERROR_LEVEL_FATAL) return {};
    return at;
}

TrafficSnapshot::TrafficSnapshot(std::int64_t now_ms, std::vector<TrafficOccupant> fleet,
                                 const Bases& bases, const ReadState& live)
    : fleet_(std::move(fleet)) {
    // Отсутствие свежего State не освобождает ни точку, ни выданную base.
    for (const auto& robot : fleet_) {
        if (const auto time = usable_at(live(robot.robot), now_ms))
            samples_.emplace(robot.robot, *time);
    }
    held_.reserve(bases.size());
    for (const auto& [id, route] : bases) {
        if (id != route.robot) throw std::logic_error("traffic base owner mismatch");
        held_.push_back(route);
    }
}

std::optional<std::int64_t> TrafficSnapshot::state_time(const std::string& robot) const {
    const auto it = samples_.find(robot);
    if (it == samples_.end()) return {};
    return it->second;
}

std::size_t TrafficSnapshot::base_index(const std::string& robot) const {
    // Порядок задан ключами Bases. Размер вектора не меняется до конца прохода.
    const auto it = std::ranges::lower_bound(held_, robot, {}, &ProtectedRoute::robot);
    if (it == held_.end() || it->robot != robot) throw std::logic_error("missing traffic base");
    return static_cast<std::size_t>(it - held_.begin());
}

const ProtectedRoute& TrafficSnapshot::base(const std::string& robot) const {
    return held_[base_index(robot)];
}

void TrafficSnapshot::reflect_grant(const ProtectedRoute& reserved) {
    auto& old = held_[base_index(reserved.robot)];
    if (old.key != reserved.key || old.map != reserved.map || old.version != reserved.version)
        throw std::logic_error("traffic base changed during planning");
    // Указатели на владельцев выданных участков используют проверки развилок.
    old = reserved;
}

} // namespace traffic
