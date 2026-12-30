#include "coordination/flow/Traffic.hpp"

#include <algorithm>
#include <limits>
#include <ranges>

namespace traffic_planning_core::flow {
namespace {

bool earlier(const Demand& a, const Demand& b) {
    if (a.since != b.since) return a.since < b.since;
    if (a.priority != b.priority) return a.priority > b.priority;
    return a.entry < b.entry;
}

std::optional<bool> choose_entry(const Traffic& traffic, std::size_t index) {
    const auto& section = traffic.sections[index];
    auto demands = section.demands | std::views::filter([&](const Demand& demand) {
        const auto& robot = traffic.robots.at(demand.entry.robot_id);
        const auto edge = demand.entry.visit - 1;
        if (!robot.follows_route(edge) || robot.scheduled_wait(edge)) return false;
        return section.lateral.empty() || section.lateral.contains(demand.entry.robot_id);
    });
    if (demands.empty()) return {};
    const auto& previous = traffic.request.state.flow.next_direction;
    const auto saved = previous.find(index);
    if (saved != previous.end() && std::ranges::any_of(demands, [&](const auto& demand) {
        return demand.forward == saved->second;
    })) return saved->second;
    return std::ranges::min_element(demands, earlier)->forward;
}

void order_vehicles(Traffic& traffic, std::size_t index) {
    auto& section = traffic.sections[index];
    auto& report = traffic.review.sections[index];
    const auto forward = *report.forward;
    const auto locate = [&](const std::string& id) {
        const auto& pose = traffic.live.robots.at(id).occupancy;
        if (!pose) return;
        const auto span = section.geometry.extent(pose->space.area);
        if (!span) return;
        auto position = forward ? *span : Projection{-span->maximum, -span->minimum};
        if (const auto length = section.geometry.loop_length(); length && position.maximum < 0) {
            position.minimum += *length;
            position.maximum += *length;
        }
        section.positions.emplace(id, position);
    };
    for (const auto& id : report.holders) locate(id);
    for (const auto& demand : section.demands) {
        if (demand.forward == forward) locate(demand.entry.robot_id);
    }
    std::vector<std::string> ordered;
    for (const auto& [id, position] : section.positions) ordered.push_back(id);
    std::ranges::stable_sort(ordered, std::greater<>{}, [&](const auto& id) {
        return section.positions.at(id).maximum;
    });
    if (ordered.size() < 2) return;
    const auto loop = section.geometry.loop_length();
    const auto pairs = loop ? ordered.size() : ordered.size() - 1;
    for (std::size_t i = 1; i <= pairs; ++i) {
        const auto& leader = ordered[i - 1];
        const auto& follower = ordered[i % ordered.size()];
        const auto wrap = i == ordered.size() ? *loop : 0.;
        const auto gap = wrap + section.positions.at(leader).minimum - section.positions.at(follower).maximum;
        FollowingGap pair{leader, follower, gap};
        const auto& first = *traffic.live.robots.at(leader).occupancy;
        const auto& second = *traffic.live.robots.at(follower).occupancy;
        if (first.confirmed && second.confirmed) {
            const auto minimum = std::max({traffic.definition(index).minimum_gap_m,
                                           first.space.minimum_gap_m, second.space.minimum_gap_m});
            pair.required_m = first.space.area.additional_gap_m(second.space.area, minimum);
        }
        report.gaps.push_back(std::move(pair));
    }
}

} // namespace

void decide_direction(Traffic& traffic, std::size_t index) {
    auto& section = traffic.sections[index];
    auto& report = traffic.review.sections[index];
    const auto& definition = traffic.definition(index);
    const auto capacity = definition.mode == TrafficMode::Exclusive ? 1 :
        definition.max_robots.value_or(std::numeric_limits<std::size_t>::max());
    for (const auto& [id, forward] : section.rights) {
        report.holders.push_back(id);
        section.lateral.erase(id);
    }
    report.holders.insert(report.holders.end(), section.lateral.begin(), section.lateral.end());
    if (section.inconsistent || report.holders.size() > capacity ||
        std::ranges::any_of(section.rights, [&](const auto& item) {
            return item.second != section.rights.begin()->second;
        })) {
        report.phase = FlowPhase::Blocked;
        return;
    }
    if (section.rights.empty()) {
        report.forward = choose_entry(traffic, index);
        if (!section.lateral.empty()) {
            report.phase = FlowPhase::Draining;
        } else if (report.forward) {
            traffic.review.memory.next_direction[index] = *report.forward;
        }
    } else {
        const bool forward = section.rights.begin()->second;
        report.forward = forward;
        report.phase = forward ? FlowPhase::Forward : FlowPhase::Reverse;
        if (!section.lateral.empty()) report.phase = FlowPhase::Draining;
        if (std::ranges::any_of(section.demands, [&](const auto& demand) { return demand.forward != forward; })) {
            report.phase = FlowPhase::Draining;
            traffic.review.memory.next_direction[index] = !forward;
        }
    }
    if (report.forward) order_vehicles(traffic, index);
}

} // namespace traffic_planning_core::flow
