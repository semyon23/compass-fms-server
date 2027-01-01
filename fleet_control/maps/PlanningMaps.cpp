#include "maps/PlanningMaps.hpp"

#include <utility>
#include <vector>

namespace fleet_control::planning {

PlanningMaps::PlanningMaps(PlanningRegistry& registry, Report report)
    : registry_(registry), report_(std::move(report)) {}

MapApplication PlanningMaps::application(const std::string& id) const {
    MapApplication result;
    const auto found = floors_.find(id);
    if (found == floors_.end()) return result;
    const auto& floor = found->second;
    result.saved_version = floor.version;
    result.validated = floor.prepared;
    result.issues = floor.issues;
    const auto* context = registry_.find(id);
    if (context && !floor.retired) {
        result.active = context->active_snapshot();
        result.inputs_available = context->inputs_available();
    }
    if (!floor.prepared) {
        result.state = floor.draft ? ApplicationState::Draft : ApplicationState::Failed;
    } else if (result.active && result.active->id.revision == floor.revision) {
        result.state = ApplicationState::Active;
    } else if (context && context->has_replacement() && context->replacement_failure()) {
        const auto& failure = *context->replacement_failure();
        const auto* reason = std::get_if<MapFailure>(&failure.reason);
        const auto code = reason && *reason == MapFailure::IncompatibleRoute
                        ? "INCOMPATIBLE_ROUTE" : "REPLACEMENT_FAILED";
        result.state = ApplicationState::Failed;
        result.activation_error = MapProblem{"MAP", id, "version", code, failure.robot_id};
    }
    return result;
}

const traffic_planning_core::TransportNetwork* PlanningMaps::network(const std::string& id,
                                                                      std::uint32_t version) const {
    const auto found = floors_.find(id);
    if (found == floors_.end() || !found->second.prepared || found->second.version != version) return nullptr;
    const auto* context = registry_.find(id);
    if (!context || context->environment().id.map_version != version) return nullptr;
    return &context->environment().network();
}

std::optional<MapPosition> PlanningMaps::position(const std::string& id, std::uint32_t version,
                                                  const std::string& node) const {
    const auto* current = network(id, version);
    if (!current) return {};
    const auto it = current->nodes.find(node);
    if (it == current->nodes.end() || current->stations.contains(node)) return {};
    const auto& point = it->second.point;
    return MapPosition{point.position.x, point.position.y, point.heading};
}

void PlanningMaps::refresh(const std::string& id, const Floor& floor) {
    if (auto* context = registry_.find(id)) {
        context->set_inputs_available(registry_ready_ && floor.prepared && floor.waiting.empty());
    }
}

void PlanningMaps::set_registry_ready(bool ready) {
    if (registry_ready_ == ready) return;
    registry_ready_ = ready;
    for (const auto& [id, floor] : floors_) refresh(id, floor);
}

void PlanningMaps::wait_for(const std::string& map, const std::string& robot) {
    auto& floor = floors_[map];
    if (floor.waiting.insert(robot).second) refresh(map, floor);
}

void PlanningMaps::received(const std::string& map, const std::string& robot) {
    auto& floor = floors_.at(map);
    floor.waiting.erase(robot);
    // Стартовый снимок может содержать весь парк. Подготавливаем перекрёстки
    // один раз для уже собранного набора паспортов.
    if (floor.waiting.empty() && floor.profiles_changed && !floor.document.is_null())
        prepare(map, floor);
    else refresh(map, floor);
}

void PlanningMaps::suspend(const std::string& id) {
    auto& floor = floors_[id];
    floor.prepared = false;
    floor.document = nullptr;
    floor.draft = false;
    floor.issues.clear();
    refresh(id, floor);
}

void PlanningMaps::remove(const std::string& id) {
    suspend(id);
    auto& floor = floors_.at(id);
    if (floor.waiting.empty() && registry_.remove_empty(id)) {
        if (on_removed) on_removed(id);
        floors_.erase(id);
        return;
    }
    // Старое исполнение нельзя привязать к другому экземпляру карты с тем же именем.
    floor.retired = true;
    report_(id, "removed map still has unresolved obligations");
}

const nlohmann::json* PlanningMaps::document(const traffic_planning_core::EnvironmentId& id) const {
    return stations(id) ? &floors_.at(id.map_id).document : nullptr;
}

const requirements::Stations* PlanningMaps::stations(const traffic_planning_core::EnvironmentId& id) const {
    const auto entry = floors_.find(id.map_id);
    if (entry == floors_.end()) return nullptr;
    const auto& floor = entry->second;
    if (!floor.prepared || floor.version != id.map_version || floor.revision != id.revision) return nullptr;
    return &floor.stations;
}

void PlanningMaps::save(const std::string& id, std::uint32_t version, nlohmann::json document) {
    auto& floor = floors_[id];
    if (floor.retired || floor.version > version) {
        suspend(id);
        floor.issues.push_back({"MAP", id, "mapInstanceId", "RECONCILIATION_REQUIRED"});
        report_(id, "map incarnation requires reconciliation");
        return;
    }
    floor.version = version;
    floor.document = std::move(document);
    prepare(id, floor);
}

MapPlanningContext* PlanningMaps::with_profile(const std::string& map, const std::string& robot,
                                                const traffic_planning_core::GeometryProfile& profile) {
    auto& floor = floors_[map];
    const auto previous = floor.profiles.find(robot);
    if (previous == floor.profiles.end() || previous->second.id != profile.id) {
        floor.profiles.insert_or_assign(robot, profile);
        floor.profiles_changed = true;
        wait_for(map, robot);
        if (!floor.prepared && floor.document.is_object()) prepare(map, floor);
    }
    return floor.prepared ? registry_.find(map) : nullptr;
}

void PlanningMaps::prepare(const std::string& id, Floor& floor) {
    floor.prepared = false;
    refresh(id, floor);
    std::vector<traffic_planning_core::GeometryProfile> profiles;
    profiles.reserve(floor.profiles.size());
    for (const auto& [robot, geometry] : floor.profiles) profiles.push_back(geometry);
    auto inspection = inspect_map({id, floor.version, ++revision_}, floor.document, std::move(profiles));
    floor.issues = std::move(inspection.check.issues);
    floor.draft = !inspection.candidate && inspection.check.errors.empty();
    if (!inspection.candidate) {
        report_(id, floor.issues.empty() ? "invalid map" : "invalid map field " + floor.issues.front().field);
        return;
    }
    auto* active = registry_.find(id);
    auto& candidate = *inspection.candidate;
    const auto accepted = active ? active->publish_environment(std::move(candidate))
                                 : registry_.add(std::move(candidate));
    if (!accepted) {
        floor.issues.push_back({"MAP", id, "version", "ENVIRONMENT_REJECTED"});
        report_(id, "environment revision rejected");
        return;
    }
    floor.profiles_changed = false;
    floor.stations = std::move(inspection.stations);
    floor.revision = revision_;
    floor.prepared = true;
    refresh(id, floor);
    if (on_prepared) on_prepared(id);
}

} // namespace fleet_control::planning
