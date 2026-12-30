#pragma once

#include "FleetData.hpp"

#include <chrono>
#include <map>
#include <stdexcept>
#include <variant>
#include <vector>

namespace test_fleet {

// Синтетические оценки на одном снимке. M1 быстрее обслужит запасной робот,
// хотя до учёта ожидания ближайшим был R1.
class DispatchBatch {
public:
    AssignmentSnapshot snapshot{{"warehouse", 1, 1}, {}, {}, {}, {}};
    std::vector<PairEstimate> bounds;
    std::vector<PairEstimate> verified;

    DispatchBatch(int missions, int robots, int available) {
        if (missions < 1 || available < 1 || available > robots)
            throw std::invalid_argument("Invalid fleet size");
        for (int r = 1; r <= robots; ++r) {
            auto robot = ready("R" + std::to_string(r));
            if (r > available) robot.availability = Availability::Busy;
            robot.start_node_id = "start-" + robot.robot_id;
            snapshot.robots.push_back(std::move(robot));
        }
        for (int m = 1; m <= missions; ++m) {
            auto mission = job("M" + std::to_string(m));
            auto& step = mission.requirements.steps.front();
            step.target_id = "station-" + mission.mission_id;
            step.arrivals.front().node_id = "node-" + mission.mission_id;
            const int spare = available > missions ? available : 0;
            for (int r = 1; r <= available; ++r) add_route(mission, m, r, spare);
            snapshot.missions.push_back(std::move(mission));
        }
    }

    void refine(std::vector<PairEstimate>& estimates, const AssignmentResult& request) const {
        if (request.status != AssignmentStatus::NeedsEstimates || request.estimate_request != EstimateRequest::WithTraffic ||
            request.estimates_needed.empty() || !request.assignments.empty() || request.source != snapshot.id)
            throw std::logic_error("Expected a traffic request for this snapshot");
        for (const auto& pair : request.estimates_needed) {
            const auto i = index_.at(pair);
            auto& estimate = estimates.at(i);
            if (!std::holds_alternative<ApproachLowerBound>(estimate.value) || estimate.candidate != pair)
                throw std::logic_error("Repeated or mismatched refinement");
            estimate.value = verified.at(i).value;
        }
    }

private:
    std::map<Candidate, std::size_t> index_;

    void add_route(const MissionRequest& mission, int m, int r, int spare) {
        using namespace std::chrono_literals;
        const auto& step = mission.requirements.steps.front();
        const auto& robot = snapshot.robots.at(r - 1);
        Candidate pair{mission.mission_id, robot.robot_id, step.target_id, step.arrivals.front().node_id};
        const auto travel = m == r ? 1s : (m == 1 && r == spare ? 2s : 90s);
        const auto wait = m == 1 && r == 1 ? 9s : 1s;
        index_.emplace(pair, bounds.size());
        bounds.push_back({snapshot.id, pair, ApproachLowerBound{travel}});
        verified.push_back({snapshot.id, pair, ApproachCost{travel + wait, static_cast<double>(travel.count())}});
    }
};

} // namespace test_fleet
