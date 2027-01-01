#include "api/TrafficResources.hpp"

#include <algorithm>
#include <format>
#include <type_traits>

namespace fleet_control::planning::api {
namespace {

namespace traffic = traffic_planning_core;
using nlohmann::json;

json contours(const traffic::OccupiedArea& area) {
    auto result = json::array();
    for (const auto& part : area.parts()) {
        auto vertices = json::array();
        for (const auto& point : part.polygon) vertices.push_back({point.x, point.y});
        result.push_back({{"vertices", std::move(vertices)}, {"paddingM", part.padding}});
    }
    return result;
}

json resource(const traffic::TransportNetwork& network, const traffic::ResourceUse& use) {
    return std::visit([&](const auto& value) -> json {
        using T = std::decay_t<decltype(value)>;
        if constexpr (std::is_same_v<T, traffic::LaneUse>) {
            const auto& lane = network.lanes.at(value.index);
            return {{"type", "LANE"}, {"id", std::to_string(value.index)}, {"passageIndex", value.index},
                    {"from", lane.from}, {"to", lane.to}, {"edgeIds", lane.edges}};
        } else if constexpr (std::is_same_v<T, traffic::SectionUse>) {
            const auto& section = network.sections.at(value.index);
            auto lanes = json::array();
            for (const auto& lane : section.lanes) lanes.push_back(lane.lane);
            return {{"type", "SECTION"}, {"id", section.id.value_or(std::to_string(value.index))},
                    {"sectionIndex", value.index}, {"passageIndices", std::move(lanes)},
                    {"direction", value.forward ? "FORWARD" : "REVERSE"}, {"exclusive", value.exclusive}};
        } else {
            const auto type = std::is_same_v<T, traffic::NodeUse> ? "NODE" :
                              std::is_same_v<T, traffic::StationUse> ? "STATION" : "CONFLICT_ZONE";
            return {{"type", type}, {"id", value.id}};
        }
    }, use);
}

json resources(const TrafficSnapshot& snapshot, const traffic::ReservationSpace& space) {
    auto result = json::array();
    for (const auto& use : space.resources)
        result.push_back(resource(snapshot.frame.environment->network(), use));
    return result;
}

json owner(const TrafficSnapshot& snapshot, const std::string& robot) {
    const auto* member = linked(snapshot, robot);
    json result{{"ownerRegistrationId", nullptr}, {"missionId", nullptr}, {"stepIndex", nullptr},
                {"validFrom", nullptr}, {"validTo", nullptr}, {"commandId", nullptr}};
    if (!member) return result;
    result["ownerRegistrationId"] = member->registration;
    const auto job = snapshot.frame.journeys.find(robot);
    if (job != snapshot.frame.journeys.end()) {
        result["missionId"] = job->second.mission;
        result["stepIndex"] = job->second.step;
    }
    return result;
}

json reservation(const TrafficSnapshot& snapshot, const std::string& robot,
                 const traffic::ReservationSpace& space, const char* kind) {
    auto result = owner(snapshot, robot);
    result["kind"] = kind;
    result["visit"] = space.visit;
    result["minimumGapM"] = space.minimum_gap_m;
    result["contours"] = contours(space.area);
    auto refs = resources(snapshot, space);
    result["resourceType"] = refs.empty() ? json("AREA") : refs.front().at("type");
    result["resourceId"] = refs.empty() ? json(nullptr) : refs.front().at("id");
    for (const auto& ref : refs) {
        if (ref.contains("direction")) result["direction"] = ref.at("direction");
    }
    result["resources"] = std::move(refs);
    return result;
}

void add_rights(json& items, const TrafficSnapshot& snapshot, const std::string& id,
                const traffic::RobotReservations& record) {
    if (record.unbounded) {
        auto unknown = owner(snapshot, id);
        unknown.update({{"kind", "UNKNOWN"}, {"resourceType", "UNKNOWN"}, {"resourceId", nullptr}});
        items.push_back(std::move(unknown));
    }
    if (const auto& occupied = record.occupancy) {
        auto item = reservation(snapshot, id, occupied->space, occupied->confirmed ? "OCCUPIED" : "UNKNOWN");
        item["validFrom"] = utc(snapshot, occupied->observed_at);
        items.push_back(std::move(item));
    }
    for (const auto& right : record.committed) {
        auto item = reservation(snapshot, id, right.space, right.pending_command ? "PENDING" : "COMMITTED");
        if (right.pending_command) item["commandId"] = *right.pending_command;
        if (record.route && right.space.visit && right.space.visit <= record.route->edges.size()) {
            const auto& edge = snapshot.frame.environment->network().edges.at(record.route->edges[right.space.visit - 1]);
            for (const auto& use : right.space.resources) {
                const auto* lane = std::get_if<traffic::LaneUse>(&use);
                if (!lane || lane->index != edge.lane) continue;
                item["edgeIds"] = json::array({edge.edge.id});
                item["from"] = edge.edge.from;
                item["to"] = edge.edge.to;
                item["laneDirection"] = edge.along_lane ? "FORWARD" : "REVERSE";
            }
        }
        items.push_back(std::move(item));
    }
    for (const auto& planned : record.planned) {
        auto item = reservation(snapshot, id, planned.space, "FORECAST");
        if (planned.interval) {
            item["validFrom"] = utc(snapshot, planned.interval->begin);
            if (planned.interval->end) item["validTo"] = utc(snapshot, *planned.interval->end);
        }
        items.push_back(std::move(item));
    }
}

json registration_ids(const TrafficSnapshot& snapshot, const auto& robots) {
    auto ids = json::array();
    for (const auto& robot : robots) {
        const auto* member = linked(snapshot, robot);
        if (!member) return nullptr;
        ids.push_back(member->registration);
    }
    return ids;
}

} // namespace

nlohmann::json reservations_json(const TrafficSnapshot& snapshot) {
    auto items = json::array();
    const auto& frame = snapshot.frame;
    for (const auto& [id, record] : frame.state->reservations.robots) add_rights(items, snapshot, id, record);
    for (const auto& exit : frame.state->returns) {
        auto item = owner(snapshot, exit.robot_id);
        item.update({{"kind", "REQUIRED_EXIT"}, {"resourceType", "AREA"}, {"resourceId", nullptr},
                     {"visit", exit.visit}, {"minimumGapM", exit.minimum_gap_m}, {"contours", contours(exit.area)}});
        items.push_back(std::move(item));
    }
    if (frame.review) {
        for (const auto& dependency : frame.review->result().waiting.dependencies) {
            auto item = reservation(snapshot, dependency.waiting.robot_id, dependency.required, "REQUESTED");
            item["requesterRegistrationId"] = item.at("ownerRegistrationId");
            item["ownerRegistrationId"] = nullptr;
            items.push_back(std::move(item));
        }
    }
    // Сохраняем ID при соседних чтениях, даже если изменился порядок остальных участников.
    std::map<std::string, std::size_t> occurrences;
    for (auto& item : items) {
        const auto key = json::array({snapshot.instance, snapshot.map_instance, frame.environment->id.revision, item.at("kind"),
                                     item.at("ownerRegistrationId"), item.value("requesterRegistrationId", json(nullptr)),
                                     item.at("missionId"), item.at("stepIndex"), item.at("commandId"),
                                     item.value("visit", json(nullptr)), item.at("resourceType"), item.at("resourceId")});
        const auto prefix = key.dump();
        item["reservationId"] = std::format("{}/{}", prefix, occurrences[prefix]++);
    }
    return items;
}

nlohmann::json waits_json(const TrafficSnapshot& snapshot) {
    const auto& frame = snapshot.frame;
    if (!frame.review) return frame.complete ? json::array() : json(nullptr);
    auto items = json::array();
    const auto& review = frame.review->result();
    std::map<std::string, std::vector<const traffic::WaitDependency*>> by_robot;
    for (const auto& dependency : review.waiting.dependencies)
        by_robot[dependency.waiting.robot_id].push_back(&dependency);
    // Время ожидания установлено только для остановившихся у границы роботов.
    for (const auto& [id, journey] : frame.journeys) {
        const auto& wait = journey.history.wait;
        const auto* member = linked(snapshot, id);
        if (!wait || !member) continue;
        std::set<std::string> blockers;
        auto dependencies = json::array();
        for (const auto* entry : by_robot[id]) {
            const auto& dependency = *entry;
            blockers.emplace(dependency.owner);
            const auto* other = linked(snapshot, dependency.owner);
            dependencies.push_back({{"reasonCode", movement::wait_reason(dependency.reason)},
                                    {"blockerId", other ? json(other->registration) : json(nullptr)},
                                    {"resources", resources(snapshot, dependency.required)},
                                    {"visit", dependency.waiting.visit}});
        }
        if (dependencies.empty()) continue;
        const auto cycle = std::ranges::find_if(review.waiting.cycles, [&](const auto& candidate) {
            return std::ranges::contains(candidate.members, id);
        });
        const bool cyclic = cycle != review.waiting.cycles.end();
        const auto& first = dependencies.front();
        const auto code = movement::wait_code(*wait);
        const auto& refs = first.at("resources");
        items.push_back({{"waitId", movement::wait_id(member->registration, journey.mission, journey.step, *wait)},
                         {"registrationId", member->registration}, {"missionId", journey.mission},
                         {"assignmentAttemptId", snapshot.attempt(journey.mission)},
                         {"stepIndex", journey.step}, {"since", utc(snapshot, wait->since)},
                         {"reasonSince", utc(snapshot, wait->reason_since)}, {"reasonCode", code},
                         {"blockerIds", registration_ids(snapshot, blockers)}, {"cyclic", cyclic},
                         {"cycleMembers", cyclic ? registration_ids(snapshot, cycle->members) : json::array()},
                         {"resource", refs.empty() ? json(nullptr) : refs.front()}, {"dependencies", dependencies}});
    }
    return items;
}

} // namespace fleet_control::planning::api
