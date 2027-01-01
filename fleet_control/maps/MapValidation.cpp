#include "maps/MapValidation.hpp"

#include <algorithm>
#include <format>
#include <utility>

namespace fleet_control::planning {
namespace {

using environment::MapError;
using traffic_planning_core::NetworkError;
using nlohmann::json;

const char* code(MapError error) {
    using enum MapError;
    switch (error) {
    case MissingField: return "MISSING_FIELD";
    case InvalidValue: return "INVALID_VALUE";
    case UnsupportedVersion: return "UNSUPPORTED_VERSION";
    case UnsupportedFeature: return "UNSUPPORTED_FEATURE";
    case RecordMismatch: return "RECORD_MISMATCH";
    }
    return "INVALID_MAP";
}

const char* code(NetworkError error) {
    using enum NetworkError;
    switch (error) {
    case MissingMapId: return "MISSING_MAP_ID";
    case EmptyNetwork: return "EMPTY_NETWORK";
    case MissingId: return "MISSING_ID";
    case DuplicateId: return "DUPLICATE_ID";
    case InvalidNode: return "INVALID_NODE";
    case ConflictingRules: return "CONFLICTING_RULES";
    case UnknownEndpoint: return "UNKNOWN_ENDPOINT";
    case SelfLoop: return "SELF_LOOP";
    case InvalidEdge: return "INVALID_EDGE";
    case InvalidShape: return "INVALID_SHAPE";
    case IncompatiblePassage: return "INCOMPATIBLE_PASSAGE";
    case TransitAction: return "TRANSIT_ACTION";
    case TransitBranch: return "TRANSIT_BRANCH";
    case TransitDeadEnd: return "TRANSIT_DEAD_END";
    case TransitCycle: return "TRANSIT_CYCLE";
    case UnknownApproach: return "UNKNOWN_APPROACH";
    case ForbiddenApproach: return "FORBIDDEN_APPROACH";
    case InvalidStation: return "INVALID_STATION";
    case InvalidZone: return "INVALID_ZONE";
    case InvalidSection: return "INVALID_SECTION";
    case InvalidProfile: return "INVALID_PROFILE";
    }
    return "INVALID_NETWORK";
}

std::string object_type(const environment::MapIssue& issue, const json& body) {
    const std::pair<const char*, const char*> lists[] = {
        {"waypoints", "WAYPOINT"}, {"edges", "EDGE"}, {"stations", "STATION"}, {"zones", "ZONE"}};
    for (const auto& [key, type] : lists)
        if (issue.field.starts_with(std::string(key) + "[")) return type;
    const auto* error = std::get_if<NetworkError>(&issue.code);
    if (!error) return "MAP";
    using enum NetworkError;
    switch (*error) {
    case InvalidProfile: return "PROFILE";
    case InvalidSection: return "SECTION";
    case UnknownEndpoint: case SelfLoop: case InvalidEdge: case InvalidShape: case IncompatiblePassage: return "EDGE";
    case UnknownApproach: case ForbiddenApproach: case InvalidStation: return "STATION";
    case InvalidZone: return "ZONE";
    case EmptyNetwork: case MissingMapId: return "MAP";
    case DuplicateId: case MissingId:
        for (const auto& [key, type] : lists) {
            if (!body.contains(key)) continue;
            for (const auto& item : body.at(key))
                if (item.contains("id") && item.at("id") == issue.object_id) return type;
        }
        return "MAP";
    default: return "WAYPOINT";
    }
}

MapProblem problem(const environment::MapIssue& issue, const json& body) {
    auto field = issue.field;
    if (const auto end = field.find("]."); end != std::string::npos) field.erase(0, end + 2);
    const auto* error = std::get_if<NetworkError>(&issue.code);
    const bool draft = error && (*error == NetworkError::EmptyNetwork ||
        (*error == NetworkError::InvalidStation && body.contains("stations") &&
         std::ranges::any_of(body.at("stations"), [&](const auto& station) {
             return station.at("id") == issue.object_id &&
                    (!station.contains("interactionNodeIds") || station.at("interactionNodeIds").empty());
         })));
    if (error && *error == NetworkError::InvalidStation) field = "interactionNodeIds";
    return {object_type(issue, body), issue.object_id, field,
            std::visit([](auto reason) { return code(reason); }, issue.code), issue.related, draft};
}

void check_requirements(MapInspection& result, const json& body) {
    result.stations = requirements::read_stations(body);
    for (const auto& [id, rules] : result.stations) {
        if (rules.error.empty()) continue;
        const bool version = rules.error == "compassRequirements.version";
        auto field = rules.error;
        if (!version && field != "interactionNodeIds") {
            if (field != "approaches") {
                const auto block = rules.error_approach.empty() ? std::string{"station"} :
                                   "approaches." + rules.error_approach;
                field = field == "compassRequirements" ? block : block + "." + field;
            }
            field = "compassRequirements." + field;
        }
        result.check.issues.push_back({"STATION", id, field, version ? "UNSUPPORTED_VERSION" : "INVALID_REQUIREMENT",
                                 rules.error_approach});
    }
}

// Для незаконченной станции проверяем остальную сеть на копии. Эту копию публиковать нельзя.
std::optional<json> draft_for_validation(const json& body, std::vector<MapProblem>& issues) {
    std::optional<json> copy;
    if (!body.contains("stations") || !body.at("stations").is_array()) return copy;
    std::size_t index = 0;
    for (const auto& station : body.at("stations")) {
        if (station.contains("id") && station.at("id").is_string() &&
            !station.contains("kind") && !station.contains("compassStation")) {
            if (!copy) copy.emplace(body);
            (*copy)["stations"][index]["kind"] = "custom";
            issues.push_back({"STATION", station.at("id").get<std::string>(), "kind", "MISSING_FIELD", {}, true});
        }
        ++index;
    }
    return copy;
}

} // namespace

MapInspection inspect_map(traffic_planning_core::EnvironmentId id, const json& body,
                          std::vector<traffic_planning_core::GeometryProfile> profiles) {
    MapInspection result;
    result.check = validate_map(body);
    if (result.check.errors.empty()) check_requirements(result, body);
    const auto draft = draft_for_validation(body, result.check.issues);
    auto prepared = environment::prepare_map(id, draft ? *draft : body, std::move(profiles));
    if (!prepared) {
        for (const auto& issue : prepared.error()) {
            // validate_map уже указывает конкретный конец дороги (from или to).
            const auto* reason = std::get_if<NetworkError>(&issue.code);
            if (reason && *reason == NetworkError::UnknownEndpoint && !result.check.errors.empty()) continue;
            result.check.issues.push_back(problem(issue, body));
        }
    }
    if ((!prepared || !result.check.errors.empty()) && result.check.issues.empty())
        result.check.issues.push_back({"MAP", id.map_id, "body", "INVALID_MAP"});
    for (auto& issue : result.check.issues) {
        if (issue.object_type == "MAP" && issue.object_id.empty()) issue.object_id = id.map_id;
        auto& messages = issue.draft ? result.check.warnings : result.check.errors;
        messages.push_back(std::format("{} {} {}: {}", issue.object_type, issue.object_id, issue.field, issue.code));
    }
    if (prepared && result.check.issues.empty() && result.check.errors.empty())
        result.candidate.emplace(std::move(*prepared));
    return result;
}

} // namespace fleet_control::planning
