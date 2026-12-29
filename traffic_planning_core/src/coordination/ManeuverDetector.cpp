#include "coordination/ManeuverDetector.hpp"

#include <algorithm>

namespace traffic_planning_core::coordination {
namespace {

bool blocked_section(const ReservationSpace& current, const ReservationSpace& next, const ReservationSpace& other) {
    for (const auto& use : current.resources) {
        if (!std::holds_alternative<SectionUse>(use) || std::ranges::find(next.resources, use) == next.resources.end()) {
            continue;
        }
        for (const auto& remote : other.resources) {
            const auto relation = reservations::relation(use, remote);
            if (relation == reservations::Relation::Opposing || relation == reservations::Relation::Exclusive) return true;
        }
    }
    return false;
}

enum class Direction { ToEntry, ToExit };

// В расписании чередуются узел, входящее ребро следующего посещения и узел.
class Traversal {
public:
    Traversal(const Paths& paths, const Passage& point, Direction direction)
        : route_(*paths.at(point.robot_id)), robot_(point.robot_id), direction_(direction),
          index_(2 * (point.visit - route_.schedule->start_visit) - point.on_lane) {}

    Passage passage() const {
        const auto lane = index_ % 2 != 0;
        const auto& id = lane ? route_.edges.at(index_ / 2) : route_.nodes.at(index_ / 2);
        return {robot_, space().visit, lane, id};
    }

    bool back_to_shared_lane(const Traversal& follower) {
        if (index_ < 3 || index_ % 2 == 0 || follower.index_ % 2 == 0) return false;
        if (route_.edges.at(index_ / 2 - 1) != follower.route_.edges.at(follower.index_ / 2)) return false;
        index_ -= 2;
        return true;
    }

    bool advance(const Traversal& other) {
        const auto forward = direction_ == Direction::ToExit;
        const auto remaining = forward ? route_.schedule->reservations.size() - index_ - 1 : index_;
        if (!remaining) return false;
        const auto next = forward ? index_ + 1 : index_ - 1;
        if (reservations::intersects(at(next), other.space())) {
            index_ = next;
            return true;
        }
        // Участок хранится на рёбрах. Промежуточный узел не прерывает встречный проезд.
        if (remaining < 2 || index_ % 2 == 0) return false;
        const auto lane = forward ? next + 1 : next - 1;
        if (!blocked_section(space(), at(lane), other.space())) return false;
        index_ = lane;
        return true;
    }

    void advance_until_clear(const Traversal& other) {
        while (advance(other)) {}
    }

private:
    const ReservationSpace& space() const { return at(index_); }
    const ReservationSpace& at(std::size_t index) const { return route_.schedule->reservations.at(index).space; }

    const RouteEstimate& route_;
    const std::string& robot_;
    Direction direction_;
    std::size_t index_;
};

} // namespace

Maneuver detect_maneuver(const Paths& paths, const PassageOrder& conflict) {
    if (!active(paths, conflict)) return {conflict, {}};
    Traversal first(paths, conflict.before, Direction::ToExit);
    Traversal second(paths, conflict.after, Direction::ToEntry);
    // Идём от конфликта к выходу первого и к входу второго. Разрыв контакта
    // отделяет следующий перекрёсток. Отдельные проезды по ходу движения не объединяем.
    first.advance_until_clear(second);
    const PassageOrder crossing{first.passage(), conflict.after};
    do {
        second.advance_until_clear(first);
    } while (first.advance(second));
    Maneuver result{crossing, {{first.passage(), second.passage()}}};
    // При слиянии второй не может ждать на пути первого. Для общего подхода
    // учитываем собственное время освобождения каждого предыдущего проезда.
    while (first.back_to_shared_lane(second) && second.advance(first)) {
        second.advance_until_clear(first);
        result.clearances.push_back({first.passage(), second.passage()});
    }
    return result;
}

Orders maneuver_clearances(const Branch& branch) {
    Orders result;
    result.reserve(branch.orders.size());
    for (const auto& order : branch.orders) {
        for (auto& bound : detect_maneuver(branch.paths, order).clearances) result.push_back(std::move(bound));
    }
    return result;
}

std::vector<reservations::PassageLimit> limits_for(const TransportNetwork& graph, const Branch& branch,
                                                   const std::string& robot, bool fixed_path) {
    std::vector<reservations::PassageLimit> limits;
    const auto add = [&](const PassageOrder& boundary, bool subsequent_visits) {
        const auto* leader = reservation_at(branch.paths, boundary.before);
        if (!leader) return;
        const auto& point = boundary.after;
        const ResourceUse target = point.on_lane ? ResourceUse{LaneUse{graph.edges.at(point.element_id).lane}}
                                                 : ResourceUse{NodeUse{point.element_id}};
        limits.push_back({point.visit, target, *leader, subsequent_visits});
    };
    for (const auto& order : branch.orders) {
        if (order.after.robot_id != robot) continue;
        const auto maneuver = detect_maneuver(branch.paths, order);
        // Пока выбираем путь, оставляем доступ к развилке для объезда.
        if (fixed_path) {
            for (const auto& bound : maneuver.clearances) add(bound, false);
        } else {
            const auto grouped = maneuver.clearances.size() > 1 ||
                                 (!maneuver.clearances.empty() && maneuver.clearances.front() != order);
            add(maneuver.crossing, grouped);
        }
    }
    return limits;
}

} // namespace traffic_planning_core::coordination
