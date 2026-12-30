#include "mission_planning_core/MissionPlanner.hpp"

#include "Validation.hpp"

namespace mission_planning_core {
namespace {

std::expected<CandidateSet, PlanningError>
prepare(const AssignmentSnapshot& snapshot, std::span<const PairEstimate> estimates) {
    if (const auto valid = planning::validate(snapshot, estimates); !valid)
        return std::unexpected(valid.error());

    // До подключения фильтра не выдаём непроверенные пары за допустимые.
    if (!snapshot.missions.empty() && !snapshot.robots.empty())
        return std::unexpected(PlanningError::SelectionUnavailable);
    return CandidateSet{snapshot.id, {}, {}};
}

std::vector<MissingLoadMass> missing_masses(const AssignmentSnapshot& snapshot) {
    std::vector<MissingLoadMass> missing;
    for (const auto& mission : snapshot.missions) {
        const auto& steps = mission.requirements.steps;
        for (std::size_t i = 0; i < steps.size(); ++i) {
            const auto& operations = steps[i].load_operations;
            for (std::size_t j = 0; j < operations.size(); ++j) {
                if (!operations[j].load.mass_kg) missing.push_back({mission.mission_id, i, j});
            }
        }
    }
    return missing;
}

} // namespace

std::expected<CandidateSet, PlanningError>
MissionPlanner::prepare_candidates(const AssignmentSnapshot& snapshot) const {
    return prepare(snapshot, {});
}

std::expected<AssignmentResult, PlanningError>
MissionPlanner::assign(const AssignmentSnapshot& snapshot, std::span<const PairEstimate> estimates,
                       const PlanningOptions&) const {
    const auto prepared = prepare(snapshot, estimates);
    if (!prepared) return std::unexpected(prepared.error());

    AssignmentResult result;
    result.source = prepared->source;
    result.missing_masses = missing_masses(snapshot);
    for (const auto& mission : snapshot.missions) {
        const auto reason = mission.requested_robot_id ? WaitReason::RequestedRobotUnavailable
                                                       : WaitReason::NoAvailableRobot;
        result.waiting.push_back({mission.mission_id, reason});
    }
    return result;
}

} // namespace mission_planning_core
