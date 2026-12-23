#include "missions/PassReservations.hpp"

#include "missions/BaseManager.hpp"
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

PassReservations::Change PassReservations::record(
    const BaseManager& manager, const std::string& robot, std::uint32_t confirmed_revision) {
    if (full()) throw std::logic_error("traffic pass grant limit reached");
    const auto index = start_.base_index(robot);
    const auto& before = start_.held()[index];
    auto& current = held_[index];
    const auto& reserved = manager.routes().at(robot);

    // У одного робота может быть только одна неподтверждённая команда.
    if (current.nodes.size() != before.nodes.size() || !BaseManager::extends(before, reserved))
        throw std::logic_error("unexpected traffic reservation");

    // Сначала копируем принятый путь. При ошибке копирования рабочий резерв не меняется.
    auto next = reserved;
    current = std::move(next);
    changes_[count_++] = {&current, before.nodes.size(), confirmed_revision};
    return {before, current};
}

} // namespace traffic
