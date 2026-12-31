#include "planning/environment/MapAdapter.hpp"

#include "MapFields.hpp"
#include "traffic_planning_core/TrafficPlanner.hpp"

#include <map>
#include <utility>

namespace fleet_control::planning::environment {
namespace {

namespace traffic = traffic_planning_core;
using detail::Field;

void check_record(const traffic::EnvironmentId& id, const Field& body) {
    if (id.map_id.empty()) throw MapIssue{MapError::InvalidValue, {}, "id"};
    if (id.map_version == 0) throw MapIssue{MapError::InvalidValue, id.map_id, "version"};
    if (body.has("id") && body.member("id").text() != id.map_id)
        body.member("id").reject(MapError::RecordMismatch);
    if (body.has("version")) {
        const auto version = body.member("version");
        if (!version.value.is_number_integer() || version.number() < 1.) version.reject();
        if (version.value != id.map_version) version.reject(MapError::RecordMismatch);
    }
    // Формат ручных ограничений участков ещё не согласован с редактором.
    for (const auto key : {"trafficSections", "sections"}) {
        if (body.has(key) && body.member(key).count() != 0) body.member(key).reject(MapError::UnsupportedFeature);
    }
}

template<class Read>
void read_items(const Field& list, MapIssues& issues, Read read) {
    for (std::size_t i = 0; i < list.count(); ++i) {
        const auto item = list.item(i);
        try {
            read(item);
        } catch (MapIssue& issue) {
            const auto id = item.value.find("id");
            if (id != item.value.end() && id->is_string()) issue.object_id = id->get<std::string>();
            issues.push_back(std::move(issue));
        }
    }
}

traffic::NetworkDefinition read_network(const Field& body, MapIssues& issues) {
    const detail::MapFrame frame(body);
    traffic::NetworkDefinition map;
    std::map<std::string, traffic::Point> positions;
    read_items(body.member("waypoints"), issues, [&](const Field& point) {
        const auto& node = map.nodes.emplace_back(detail::waypoint(point, frame));
        positions.emplace(node.id, node.position);
    });
    if (body.has("stations")) {
        read_items(body.member("stations"), issues, [&](const Field& point) {
            const auto& station = map.stations.emplace_back(detail::station(point, frame));
            positions.emplace(station.id, station.position);
        });
    }
    read_items(body.member("edges"), issues, [&](const Field& edge) {
        map.edges.push_back(detail::road(edge, positions));
    });
    if (body.has("zones")) {
        read_items(body.member("zones"), issues, [&](const Field& area) {
            map.zones.push_back(detail::zone(area, frame));
        });
    }
    return map;
}

std::string editor_field(traffic::NetworkError code) {
    using enum traffic::NetworkError;
    switch (code) {
    case MissingMapId:
    case MissingId:
    case DuplicateId: return "id";
    case ConflictingRules: return "compassNode";
    case TransitAction: return "actions";
    case TransitBranch:
    case TransitDeadEnd:
    case TransitCycle: return "compassNode.usage";
    case IncompatiblePassage: return "passageId";
    case UnknownApproach:
    case ForbiddenApproach: return "interactionNodeIds";
    case InvalidShape: return "trajectory";
    case UnknownEndpoint:
    case SelfLoop:
    case InvalidEdge: return "edges";
    case InvalidStation: return "stations";
    case InvalidZone: return "zones";
    case EmptyNetwork:
    case InvalidNode: return "waypoints";
    case InvalidSection: return "trafficSections";
    case InvalidProfile: return "profiles";
    }
    return {};
}

} // namespace

std::expected<traffic::PlanningEnvironment, MapIssues>
prepare_map(traffic::EnvironmentId id, const nlohmann::json& body,
            std::vector<traffic::GeometryProfile> profiles) {
    MapIssues issues;
    traffic::NetworkDefinition map;
    try {
        const Field document{body, {}};
        check_record(id, document);
        map = read_network(document, issues);
    } catch (MapIssue& issue) {
        issue.object_id = id.map_id;
        issues.push_back(std::move(issue));
    }
    if (!issues.empty()) return std::unexpected(std::move(issues));

    auto environment = traffic::TrafficPlanner{}.prepare_environment(std::move(id), std::move(map),
                                                                     std::move(profiles));
    if (environment) return std::move(*environment);
    for (auto& problem : environment.error()) {
        issues.push_back({problem.error, std::move(problem.element), editor_field(problem.error),
                          std::move(problem.related)});
    }
    return std::unexpected(std::move(issues));
}

} // namespace fleet_control::planning::environment
