#include "planning/service/Planning.hpp"
#include "planning/MapPlanningContext.hpp"

#include <algorithm>
#include <utility>

namespace fleet_control::planning::service {
namespace {
namespace mission = mission_planning_core;
namespace traffic = traffic_planning_core;
using Type = mission::MissionType;
using Kind = traffic::StationKind;
using Areas = std::map<mission::Candidate, Space>;

bool matches(Type need, Kind place) {
    switch (need) {
    case Type::Parking: return place == Kind::Parking;
    case Type::Charging: return place == Kind::Charging;
    case Type::ClearPath: return place == Kind::Parking || place == Kind::Waiting;
    default: return false;
    }
}

std::size_t charge_rank(const Input& input, const std::string& robot) {
    const auto& readings = input.frame.readings;
    return std::ranges::count_if(input.needs, [&](const auto& entry) {
        return entry.second.type == Type::Charging && readings.at(entry.first).percent < readings.at(robot).percent;
    });
}

const mission::RobotSnapshot& candidate(const Input& input, const std::string& id) {
    const auto& robots = input.frame.source->inputs.assignments.robots;
    return *std::ranges::find(robots, id, &mission::RobotSnapshot::robot_id);
}

struct Options {
    assignment::Choices choices;
    Areas areas;
};

// Для отвода сравниваются конкретные цели одного блокирующего робота.
// Waiting разрешён здесь, но никогда не попадает в подбор парковок.
Options exits_for(const Input& input, const Claims& claims, const std::string& id) {
    const auto& map = input.frame.source->inputs.assignments;
    mission::AssignmentSnapshot exits{map.id, map.calculation_time, {candidate(input, id)}, {}, {}};
    Areas areas;
    for (const auto& place : input.sites) {
        if (!matches(Type::ClearPath, place.kind)) continue;
        mission::MissionStep stop{place.id, {}, {}, {}};
        for (const auto& approach : place.approaches) {
            auto space = inspect(input.frame, id, place.id, approach.node_id, claims);
            if (!space) continue;
            stop.arrivals.push_back(approach);
            areas.emplace(mission::Candidate{place.id, id, place.id, approach.node_id}, std::move(*space));
        }
        if (stop.arrivals.empty()) continue;
        auto& move = exits.missions.emplace_back();
        move.mission_id = place.id;
        move.type = Type::ClearPath;
        move.requested_robot_id = id;
        move.queued_at = map.calculation_time;
        move.requirements.steps.push_back(std::move(stop));
    }
    return {std::move(exits), std::move(areas)};
}

Options places_for(const Input& input, const Claims& claims) {
    mission::SlotSnapshot slots{input.frame.source->inputs.assignments.id, {}, {}};
    Areas areas;
    for (const auto& site : input.sites) {
        if (site.kind != Kind::Parking && site.kind != Kind::Charging) continue;
        const auto type = site.kind == Kind::Parking ? Type::Parking : Type::Charging;
        mission::ServiceSlot place{site.id, type, mission::SlotState::Free, site.approaches};
        if (type == Type::Charging) place.required_actions.push_back({"startCharging", mission::ActionScope::Node, {}});
        slots.slots.push_back(std::move(place));
    }
    for (const auto& [id, need] : input.needs) {
        if (need.type == Type::ClearPath) continue;
        mission::SlotRequest request{id, candidate(input, id), need.type, {}};
        if (need.type == Type::Charging) request.charging_rank = charge_rank(input, id);
        for (const auto& slot : slots.slots) {
            if (slot.type != need.type) continue;
            for (const auto& approach : slot.arrivals) {
                auto space = inspect(input.frame, id, slot.slot_id, approach.node_id, claims);
                if (!space) continue;
                request.permitted.push_back({slot.slot_id, approach.node_id});
                areas.emplace(mission::Candidate{id, id, slot.slot_id, approach.node_id}, std::move(*space));
            }
        }
        slots.requests.push_back(std::move(request));
    }
    return {std::move(slots), std::move(areas)};
}

void accept(Result& result, Claims& claims, const Input& input, const Options& options,
            const mission::AssignmentResult& selection) {
    result.partial = selection.status == mission::AssignmentStatus::Partial;
    for (const auto& assignment : selection.assignments) {
        const auto& pair = assignment.candidate;
        const auto entry = options.areas.find(pair);
        if (entry == options.areas.end() || claims.contains(pair.robot_id)) continue;
        const auto& space = entry->second;
        if (!fits(space, claims)) continue;
        claims.emplace(pair.robot_id, space);
        result.proposals.push_back({input.needs.at(pair.robot_id), assignment, space});
        result.waiting.erase(pair.robot_id);
    }
}

} // namespace

std::expected<Result, assignment::Failure> Search::run(assignment::Policy policy, assignment::Clock now) {
    using snapshots::Milliseconds;
    const auto& frame = input_.frame;
    const auto start = frame.settings.clock.elapsed;
    if (!now || !frame.source || policy.approach_window <= Milliseconds::zero() ||
        policy.time_limit <= Milliseconds::zero() || start >= Milliseconds::max() - policy.approach_window)
        return std::unexpected(mission::PlanningError::SnapshotMismatch);

    const auto began = now();
    const auto expired = [&] { return std::chrono::duration_cast<Milliseconds>(now() - began) >= policy.time_limit; };
    const mission::PlanningOptions options{policy.protection_after_skips, policy.protection_after_wait, expired};
    traffic::RoutingWindow window{start + policy.approach_window, traffic::StopContext{},
                                  frame.settings.idle_tolerance_m, frame.settings.start_position_tolerance_m};
    Claims claims = input_.claims;
    Result result{frame.source, {}, input_.waiting};
    for (const auto& [id, need] : input_.needs) result.waiting[id] = Reason::WaitingForSpace;

    for (const auto& [id, need] : input_.needs) {
        if (need.type != Type::ClearPath) continue;
        auto exits = exits_for(input_, claims, id);
        if (exits.areas.empty()) continue;
        const auto selection = assignment::select(frame.source, exits.choices, window, options, progress_[id]);
        if (!selection) return std::unexpected(selection.error());
        accept(result, claims, input_, exits, *selection);
        if (result.partial) return result;
    }

    auto places = places_for(input_, claims);
    if (!places.areas.empty()) {
        const auto selection = assignment::select(frame.source, places.choices, window, options, progress_[""]);
        if (!selection) return std::unexpected(selection.error());
        for (const auto& estimate : progress_.at("").estimates)
            if (std::holds_alternative<mission::ApproachCost>(estimate.value) && places.areas.contains(estimate.candidate))
                result.evaluated.push_back(estimate.candidate);
        accept(result, claims, input_, places, *selection);
    }
    return result;
}

} // namespace fleet_control::planning::service
