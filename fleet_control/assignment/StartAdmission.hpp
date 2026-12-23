#pragma once

#include "assignment/AssignmentRound.hpp"
#include "fleet/AvailabilityTracker.hpp"

#include <optional>
#include <span>
#include <unordered_set>
#include <vector>

class MissionRunner;
class MissionStore;

namespace assignment {

// Список IDLE меняется после каждого назначения. Храним ссылку на сам список,
// чтобы при повторном допуске не использовать прежние индексы роботов.
struct StartAdmission {
    using Idle = AvailabilityTracker::IdleRobot;
    const Graph& graph;
    const std::vector<Idle>& free;
    const std::unordered_set<std::string>& leaving;
    MissionStore& missions;
    MissionRunner& runner;

    struct Eligible {
        std::vector<std::size_t> indices;
        std::vector<std::uint32_t> nodes;
    };

    Eligible eligible(const Mission&, std::span<const std::uint32_t> targets,
                      std::optional<std::size_t> only = {}) const;
    std::vector<AdmittedStart> collect(std::span<Mission* const> jobs) const;
    std::optional<std::size_t> recheck(const Mission&, const SelectedStart&) const;
};

} // namespace assignment
