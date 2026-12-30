#include "SlotAllocator.hpp"

#include "candidates/Access.hpp"
#include "planning/Validation.hpp"

#include <algorithm>
#include <map>
#include <set>
#include <string_view>
#include <tuple>

namespace mission_planning_core::allocation {
namespace {

bool service_type(MissionType type) {
    return type == MissionType::Parking || type == MissionType::Charging;
}

struct SlotIndex {
    std::map<std::string_view, const ServiceSlot*> slots;
    std::map<std::string_view, const SlotRequest*> requests;

    const Arrival* arrival(std::string_view slot_id, std::string_view node_id) const {
        const auto it = slots.find(slot_id);
        if (it == slots.end()) return nullptr;
        const auto& arrivals = it->second->arrivals;
        const auto found = std::ranges::find(arrivals, node_id, &Arrival::node_id);
        return found == arrivals.end() ? nullptr : &*found;
    }

    bool knows(const Candidate& pair) const {
        const auto request = requests.find(pair.mission_id);
        return request != requests.end() && request->second->robot.robot_id == pair.robot_id &&
               arrival(pair.target_id, pair.arrival_node_id);
    }
};

std::expected<SlotIndex, PlanningError> index_snapshot(const SlotSnapshot& snapshot, TimeBudget budget) {
    if (snapshot.id.map_id.empty()) return std::unexpected(PlanningError::MissingMapId);
    SlotIndex index;
    for (const auto& slot : snapshot.slots) {
        budget.check_periodically(index.slots.size());
        if (!service_type(slot.type)) return std::unexpected(PlanningError::InvalidSlotType);
        if (slot.slot_id.empty() || !planning::valid_arrivals(slot.arrivals))
            return std::unexpected(PlanningError::InvalidTarget);
        if (!index.slots.emplace(slot.slot_id, &slot).second)
            return std::unexpected(PlanningError::DuplicateSlotId);
    }

    std::set<std::string_view> robots;
    for (const auto& request : snapshot.requests) {
        budget.check_periodically(index.requests.size());
        if (!service_type(request.type)) return std::unexpected(PlanningError::InvalidSlotType);
        if (request.request_id.empty()) return std::unexpected(PlanningError::MissingMissionId);
        if (!index.requests.emplace(request.request_id, &request).second)
            return std::unexpected(PlanningError::DuplicateMissionId);
        if (request.robot.robot_id.empty()) return std::unexpected(PlanningError::MissingRobotId);
        if (!robots.insert(request.robot.robot_id).second)
            return std::unexpected(PlanningError::DuplicateRobotId);
        if (!planning::valid_load_positions(request.robot))
            return std::unexpected(PlanningError::InvalidLoadPosition);
    }
    return index;
}

bool compatible(const SlotRequest& request, const ServiceSlot& slot, const Arrival& arrival) {
    if (slot.type != request.type) return false;
    for (const auto& action : slot.required_actions)
        if (!candidates::supports(request.robot.capabilities, action)) return false;
    return !candidates::station_denial(request.robot, arrival.station, slot.required_actions);
}

QueueRank rank(const SlotRequest& request) {
    if (request.type == MissionType::Charging)
        return {QueueTier::Charging, {}, request.charging_rank};
    return {QueueTier::Parking, {}};
}

std::expected<void, PlanningError> add_request(AssignmentProblem& problem, const SlotRequest& request,
                                               const SlotIndex& index, TimeBudget budget) {
    const auto& id = request.request_id;
    const auto denied = candidates::robot_denial(request.robot, request.type);
    auto reason = denied ? WaitReason::RequestedRobotUnavailable : WaitReason::NoCompatibleSlot;
    std::size_t visited = 0;
    for (const auto& access : request.permitted) {
        budget.check_periodically(visited++);
        const auto* arrival = index.arrival(access.slot_id, access.arrival_node_id);
        if (!arrival) return std::unexpected(PlanningError::InvalidSlotAccess);
        const auto& slot = *index.slots.at(access.slot_id);
        if (denied || !compatible(request, slot, *arrival)) continue;
        if (slot.state != SlotState::Free) {
            reason = WaitReason::NoFreeSlot;
            continue;
        }
        problem.prepared.candidates.push_back({id, request.robot.robot_id, slot.slot_id, arrival->node_id});
        problem.destinations.push_back({id, slot.slot_id, arrival->node_id});
    }
    problem.prepared.queue.push_back({id, rank(request)});
    problem.unavailable.emplace(id, reason);
    return {};
}

} // namespace

std::expected<AssignmentProblem, PlanningError>
SlotAllocator::prepare(const SlotSnapshot& snapshot, std::span<const PairEstimate> estimates,
                       TimeBudget budget) const {
    budget.check();
    const auto index = index_snapshot(snapshot, budget);
    if (!index) return std::unexpected(index.error());
    const auto valid = planning::validate_estimates(snapshot.id, estimates, budget, [&](const Candidate& pair) {
        return index->knows(pair);
    });
    if (!valid) return std::unexpected(valid.error());

    AssignmentProblem problem{AssignmentResource::Slot, {}, {}, {}};
    problem.prepared.source = snapshot.id;
    for (const auto& request : snapshot.requests) {
        budget.check();
        if (auto added = add_request(problem, request, *index, budget); !added)
            return std::unexpected(added.error());
    }
    auto& candidates = problem.prepared.candidates;
    std::ranges::sort(candidates);
    candidates.erase(std::ranges::unique(candidates).begin(), candidates.end());
    std::ranges::sort(problem.prepared.queue, {}, [&](const QueueEntry& entry) {
        const auto& robot = index->requests.at(entry.mission_id)->robot;
        return std::tuple{entry.rank, std::string_view(robot.robot_id)};
    });
    budget.check();
    return problem;
}

} // namespace mission_planning_core::allocation
