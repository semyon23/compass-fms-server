#pragma once

#include "Fleet.hpp"

#include <algorithm>
#include <chrono>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace test_fleet {

struct SlotCase {
    SlotSnapshot snapshot{{"warehouse", 2, 8}, {}, {}};
    std::vector<PairEstimate> estimates;

    SlotCase(int robots, int slots, MissionType type = MissionType::Parking) {
        for (int i = 1; i <= slots; ++i) {
            const auto id = std::to_string(i);
            snapshot.slots.push_back({"S" + id, type, SlotState::Free, {{"N" + id, {}}}});
        }
        for (int i = 1; i <= robots; ++i) {
            const auto id = std::to_string(i);
            auto robot = ready("R" + id);
            robot.allowed_mission_types = {type};
            SlotRequest request{"Q" + id, std::move(robot), type, {}};
            for (const auto& slot : snapshot.slots)
                request.permitted.push_back({slot.slot_id, slot.arrivals.front().node_id});
            snapshot.requests.push_back(std::move(request));
        }
    }

    SlotRequest& request(int id) { return snapshot.requests.at(id - 1); }
    ServiceSlot& slot(int id) { return snapshot.slots.at(id - 1); }

    Candidate candidate(int robot, int place, int arrival = 0) {
        const auto& job = request(robot);
        const auto& target = slot(place);
        return {job.request_id, job.robot.robot_id, target.slot_id, target.arrivals.at(arrival).node_id};
    }

    PairEstimate& route(int robot, int place, std::chrono::milliseconds time, double meters = 0, int arrival = 0) {
        return estimates.emplace_back(snapshot.id, candidate(robot, place, arrival), ApproachCost{time, meters});
    }

    AssignmentResult solve(const PlanningOptions& options = {}, AssignmentCheckpoint saved = {}) const {
        return MissionPlanner{}.allocate_slots(snapshot, estimates, options, std::move(saved)).value();
    }

    void expect_error(PlanningError error) const {
        CHECK(MissionPlanner{}.allocate_slots(snapshot, estimates) == std::unexpected(error));
    }
};

inline std::vector<Candidate> allocations(const AssignmentResult& result) {
    std::vector<Candidate> chosen;
    for (const auto& assignment : result.assignments) chosen.push_back(assignment.candidate);
    return chosen;
}

inline void expect_slot_wait(const AssignmentResult& result, std::string_view request, WaitReason reason) {
    const auto item = std::ranges::find(result.waiting, request, &WaitingMission::mission_id);
    REQUIRE(item != result.waiting.end());
    CHECK(item->reason == reason);
}

} // namespace test_fleet
