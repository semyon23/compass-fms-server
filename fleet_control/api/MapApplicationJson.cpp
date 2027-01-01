#include "api/MapApplicationJson.hpp"

#include <utility>

namespace fleet_control::planning {
namespace {

namespace traffic = traffic_planning_core;
using nlohmann::json;

template<typename T>
json nullable(const std::optional<T>& value) {
    return value ? json(*value) : json(nullptr);
}

const char* status(ApplicationState state) {
    switch (state) {
    case ApplicationState::Active: return "ACTIVE";
    case ApplicationState::Pending: return "PENDING";
    case ApplicationState::Failed: return "FAILED";
    case ApplicationState::Draft: return "DRAFT";
    }
    return "UNKNOWN";
}

const char* mode(traffic::TrafficMode value) {
    switch (value) {
    case traffic::TrafficMode::Automatic: return "AUTOMATIC";
    case traffic::TrafficMode::SameDirection: return "SAME_DIRECTION";
    case traffic::TrafficMode::Exclusive: return "EXCLUSIVE";
    }
    return "UNKNOWN";
}

json section_json(const traffic::TransportNetwork& network, const traffic::TrafficSection& section) {
    json lanes = json::array();
    for (const auto& step : section.lanes) {
        const auto& lane = network.lanes.at(step.lane);
        lanes.push_back({{"passageIndex", step.lane}, {"forward", step.forward},
                         {"from", step.forward ? lane.from : lane.to}, {"to", step.forward ? lane.to : lane.from}});
    }
    json result{{"id", nullable(section.id)}, {"mode", mode(section.mode)},
                {"minimumGapM", section.minimum_gap_m}, {"maxRobots", nullable(section.max_robots)}};
    if (!lanes.empty()) {
        result["start"] = lanes.front().at("from");
        result["end"] = lanes.back().at("to");
    }
    result["passages"] = std::move(lanes);
    return result;
}

json edge_json(const traffic::NetworkEdge& record) {
    const auto& edge = record.edge;
    auto limit = edge.max_speed;
    if (record.zone_speed_limit && (!limit || *record.zone_speed_limit < *limit)) limit = record.zone_speed_limit;
    json result{{"id", edge.id}, {"from", edge.from}, {"to", edge.to}, {"lengthM", record.length_m},
                {"passageId", nullable(edge.passage_id)}, {"passageIndex", record.lane},
                {"forward", record.along_lane}, {"edgeLimitMps", nullable(edge.max_speed)},
                {"zoneLimitMps", nullable(record.zone_speed_limit)}, {"staticLimitMps", nullable(limit)},
                {"blocked", limit == 0.}, {"limitedByEdge", limit && limit == edge.max_speed},
                {"limitingZoneIds", json::array()}};
    if (limit == record.zone_speed_limit) result["limitingZoneIds"] = record.limiting_zone_ids;
    return result;
}

json network_json(const traffic::PlanningEnvironment& active) {
    const auto& network = active.network();
    json result{{"version", active.id.map_version}, {"revision", active.id.revision}};
    for (const auto key : {"nodes", "stations", "edges", "passages", "sections", "transitions"}) result[key] = json::array();
    for (const auto& [id, node] : network.nodes) {
        json item{{"id", id}, {"junction", node.junction}, {"incoming", node.incoming}, {"outgoing", node.outgoing},
                  {"throughTraffic", node.point.rules.through}, {"allowsStop", node.allows_stop()},
                  {"allowsDestination", node.allows_destination()}, {"allowsRotation", node.allows_rotation()}};
        if (!node.allows_stop())
            item["stopReason"] = node.point.rules.usage == traffic::NodeUsage::Transit ? "TRANSIT" : "FORBIDDEN";
        result["nodes"].push_back(std::move(item));
    }
    for (const auto& [id, station] : network.stations)
        result["stations"].push_back({{"id", id}, {"direct", network.nodes.contains(id)},
                                      {"destinations", network.destinations(id)}});
    for (const auto& [id, record] : network.edges) result["edges"].push_back(edge_json(record));
    for (const auto& lane : network.lanes)
        result["passages"].push_back({{"from", lane.from}, {"to", lane.to}, {"edgeIds", lane.edges}});
    for (const auto& section : network.sections) result["sections"].push_back(section_json(network, section));
    for (const auto& path : network.transitions)
        result["transitions"].push_back({{"from", path.from}, {"to", path.to}, {"edgeIds", path.edges}});
    return result;
}

json issue_json(const MapProblem& problem) {
    json item{{"objectType", problem.object_type}, {"objectId", problem.object_id},
              {"field", problem.field}, {"code", problem.code}, {"severity", problem.draft ? "WARNING" : "ERROR"}};
    if (!problem.related.empty()) {
        item["relatedId"] = problem.related;
        if (problem.object_type == "STATION") item["approachId"] = problem.related;
    }
    return item;
}

} // namespace

nlohmann::json map_issues_json(const std::vector<MapProblem>& issues) {
    auto result = json::array();
    for (const auto& issue : issues) result.push_back(issue_json(issue));
    return result;
}

nlohmann::json map_application_json(const std::string& id, const std::string& instance, const MapApplication& app) {
    const auto validation = app.validated ? "PASSED" : app.state == ApplicationState::Draft ? "DRAFT" : "FAILED";
    json result{{"mapId", id}, {"mapInstanceId", instance}, {"savedVersion", app.saved_version},
                {"activeVersion", nullptr}, {"activeRevision", nullptr}, {"network", nullptr},
                {"applicationStatus", status(app.state)}, {"inputsAvailable", app.inputs_available},
                {"validation", {{"version", app.saved_version}, {"status", validation},
                                {"issues", map_issues_json(app.issues)}}},
                {"supportedRules", {{"compassNode", {1}}, {"compassStation", {1}}, {"compassRequirements", {1}},
                                    {"zoneTypes", {"BLOCKED", "SPEED_LIMIT"}}, {"actions", "ACTION_TYPE_ONLY"},
                                    {"manualSections", false}}},
                {"robotConfirmationSupported", false}, {"robots", json::array()}};
    if (app.activation_error) result["applicationError"] = issue_json(*app.activation_error);
    if (app.active) {
        result["activeVersion"] = app.active->id.map_version;
        result["activeRevision"] = app.active->id.revision;
        result["network"] = network_json(*app.active);
    }
    return result;
}

} // namespace fleet_control::planning
