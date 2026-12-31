#pragma once

#include "traffic_planning_core/PlanningEnvironment.hpp"

#include <nlohmann/json_fwd.hpp>

#include <expected>
#include <string>
#include <variant>
#include <vector>

namespace fleet_control::planning::environment {

enum class MapError { MissingField, InvalidValue, UnsupportedVersion, UnsupportedFeature, RecordMismatch };

struct MapIssue {
    std::variant<MapError, traffic_planning_core::NetworkError> code;
    std::string object_id;
    std::string field;
    std::string related{};
};

using MapIssues = std::vector<MapIssue>;

// Идентификатор и версия приходят из записи БД. body — документ редактора без обёртки экспорта.
[[nodiscard]] std::expected<traffic_planning_core::PlanningEnvironment, MapIssues>
prepare_map(traffic_planning_core::EnvironmentId id, const nlohmann::json& body,
            std::vector<traffic_planning_core::GeometryProfile> profiles = {});

} // namespace fleet_control::planning::environment
