#pragma once

#include "mission_planning_core/AssignmentResult.hpp"

#include <map>
#include <string_view>

namespace mission_planning_core {

// В правой части сети единичная вместимость принадлежит исполнителю или физическому месту.
enum class AssignmentResource { Robot, Slot };

inline const std::string& resource_id(const Candidate& pair, AssignmentResource resource) {
    return resource == AssignmentResource::Robot ? pair.robot_id : pair.target_id;
}

struct Destination {
    std::string_view mission_id;
    std::string_view target_id;
    std::string_view arrival_node_id;
};

struct AssignmentProblem {
    AssignmentResource resource;
    CandidateSet prepared;
    std::map<std::string, WaitReason> unavailable;
    std::vector<Destination> destinations; // Ссылаются только на неизменяемый снимок текущего вызова.
};

} // namespace mission_planning_core
