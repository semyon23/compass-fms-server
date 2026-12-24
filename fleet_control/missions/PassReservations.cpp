#include "missions/PassReservations.hpp"

#include "missions/BaseManager.hpp"
#include <algorithm>
#include <stdexcept>
#include <utility>

namespace traffic {

PassReservations::PassReservations(const TrafficSnapshot& start)
    : start_(start), held_(start.held()) {}

const ProtectedRoute& PassReservations::base(const std::string& robot) const {
    return held_[start_.base_index(robot)];
}

std::span<const ForkReview::Growth> PassReservations::changes_since(std::size_t checked) const {
    if (checked > count_) throw std::logic_error("unknown traffic pass revision");
    return std::span(changes_).first(count_).subspan(checked);
}

bool PassReservations::can_record(const ProtectedRoute& held) const {
    if (full()) return false;
    const auto it = std::ranges::lower_bound(held_, held.robot, {}, &ProtectedRoute::robot);
    if (it == held_.end() || *it != held) return false;
    // Даже при мгновенном ответе в одном проходе робот получает только одну команду.
    return it->nodes.size() == start_.held()[it - held_.begin()].nodes.size();
}

PassReservations::Change PassReservations::record(ProtectedRoute reserved, std::uint32_t confirmed_revision) {
    if (full()) throw std::logic_error("traffic pass grant limit reached");
    const auto index = start_.base_index(reserved.robot);
    const auto& before = start_.held()[index];
    auto& current = held_[index];

    // У одного робота может быть только одна неподтверждённая команда.
    if (current.nodes.size() != before.nodes.size() || !BaseManager::extends(before, reserved))
        throw std::logic_error("unexpected traffic reservation");

    current = std::move(reserved);
    changes_[count_++] = {&current, before.nodes.size(), confirmed_revision};
    return {before, current};
}

} // namespace traffic
