#include "api/TrafficJson.hpp"
#include "api/ServiceJson.hpp"
#include "missions/Visits.hpp"

#include <algorithm>
#include <format>

namespace fleet_control::planning::api {
namespace {

using nlohmann::json;

json operations(const MissionStep& step, const StepState* state) {
    auto result = json::array();
    for (const auto& action : step.actions) {
        const auto id = action.value("actionId", "");
        const auto type = action.value("actionType", "");
        json item{{"actionId", id.empty() ? json(nullptr) : json(id)}, {"actionType", type}, {"result", nullptr}};
        if (auto fields = action.find("actionParameters"); fields != action.end()) {
            for (const auto& field : *fields) {
                const auto key = field.value("key", "");
                if ((key == "loadId" || key == "loadType") && field.contains("value")) item[key] = field.at("value");
            }
        }
        if (state && !id.empty()) {
            for (const auto& observed : state->actions) {
                if (observed.value("actionId", "") != id || observed.value("actionType", "") != type) continue;
                item["result"] = observed;
                break;
            }
        }
        result.push_back(std::move(item));
    }
    return result;
}

bool current_assignment(const TrafficSnapshot& snapshot, const Mission& job) {
    const auto member = snapshot.roster.members.find(job.robot_id);
    return member != snapshot.roster.members.end() && member->second.linked &&
           !job.trace.registration.empty() && job.trace.registration == member->second.registration &&
           job.trace.map_instance == snapshot.map_instance && !job.trace.attempt_id.empty() &&
           job.trace.map_version == snapshot.frame.environment->id.map_version;
}

json approach(const TrafficSnapshot& snapshot, const Mission& job, std::size_t index) {
    const auto trip = snapshot.frame.journeys.find(job.robot_id);
    if (trip != snapshot.frame.journeys.end() && trip->second.mission == job.id &&
        trip->second.step == index && !trip->second.arrival.empty()) return trip->second.arrival;
    const auto& assignment = job.trace.assignment;
    if (!index && !job.current_step && assignment.is_object() && assignment.contains("arrivalNodeId"))
        return assignment.at("arrivalNodeId");
    return nullptr;
}

void append_visits(TrafficSnapshot& snapshot, const Mission& job) {
    const auto& network = snapshot.frame.environment->network();
    const auto first = static_cast<std::size_t>(job.current_step.value_or(0));
    if (first >= job.steps.size()) {
        snapshot.visits_complete = false;
        return;
    }
    for (std::size_t i = first; i < job.steps.size(); ++i) {
        const auto& step = job.steps[i];
        if (!network.stations.contains(step.node_id)) continue;
        const auto* state = i < job.step_states.size() ? &job.step_states[i] : nullptr;
        const bool current = job.current_step && i == first;
        snapshot.visits[step.node_id].push_back({
            {"visitId", std::format("{}/{}", job.trace.attempt_id, i)}, {"missionId", job.id},
            {"missionRevision", job.trace.revision}, {"missionState", job.state},
            {"assignmentAttemptId", job.trace.attempt_id}, {"stepIndex", i},
            {"stepAttempt", state ? state->attempts : 0}, {"stationId", step.node_id},
            {"phase", current ? "CURRENT" : "UPCOMING"}, {"stepState", state ? state->state : "PENDING"},
            {"robotId", job.robot_id}, {"registrationId", job.trace.registration},
            {"arrivalNodeId", approach(snapshot, job, i)}, {"operations", operations(step, state)}});
    }
}

} // namespace

void collect_visits(TrafficSnapshot& snapshot, std::span<const Mission* const> active, bool loaded) {
    snapshot.visits.clear();
    snapshot.visits_complete = loaded;
    for (const auto* job : active) {
        if (job->finished() || job->map_id != snapshot.frame.environment->id.map_id || job->state == "QUEUED") continue;
        if (!current_assignment(snapshot, *job)) {
            snapshot.visits_complete = false;
            continue;
        }
        if (visits::has_exchange(*job)) append_visits(snapshot, visits::display(*job));
        else append_visits(snapshot, *job);
    }
}

nlohmann::json station_summary(const TrafficSnapshot& snapshot, bool complete) {
    auto result = json::array();
    const bool known = complete && snapshot.visits_complete;
    // A traffic reservation on a shared approach is not a reservation of the station.
    const json unknown{{"state", "UNKNOWN"}, {"source", nullptr}, {"observedAt", nullptr}};
    for (const auto& [id, station] : snapshot.frame.environment->network().stations) {
        const auto found = snapshot.visits.find(id);
        const bool empty = found == snapshot.visits.end();
        result.push_back({{"stationId", id}, {"visitsComplete", known},
                          {"visits", empty ? json::array() : found->second},
                          {"occupancy", unknown}, {"reservation", unknown}, {"equipment", unknown},
                          {"queue", {{"stationId", id}, {"state", !known ? "UNKNOWN" :
                              empty ? "EMPTY" : "UNDETERMINED"}}}});
        using enum traffic_planning_core::StationKind;
        if (station.kind == Parking || station.kind == Waiting || station.kind == Charging) {
            auto& item = result.back();
            item["stationType"] = station.kind == Charging ? "CHARGING" : station.kind == Parking ? "PARKING" : "WAITING";
            item["servicePlace"] = place_json(snapshot, id, known);
        }
    }
    return result;
}

} // namespace fleet_control::planning::api
