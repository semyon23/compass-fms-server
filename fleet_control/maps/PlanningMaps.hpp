#pragma once

#include "maps/MapLocation.hpp"
#include "maps/MapValidation.hpp"
#include "planning/MapPlanningContext.hpp"

#include <nlohmann/json.hpp>

#include <functional>
#include <map>
#include <memory>
#include <set>
#include <string>

namespace fleet_control::planning {

enum class ApplicationState { Active, Pending, Failed, Draft };

struct MapApplication {
    std::uint32_t saved_version{};
    ApplicationState state{ApplicationState::Pending};
    bool validated{};
    bool inputs_available{};
    std::vector<MapProblem> issues{};
    std::shared_ptr<const traffic_planning_core::PlanningEnvironment> active;
    std::optional<MapProblem> activation_error{};
};

// Сохраняет полный документ редактора. Ядро получает форму дорог и зоны без упрощения.
class PlanningMaps {
public:
    [[nodiscard]] MapApplication application(const std::string& id) const;
    using Report = std::function<void(const std::string&, const std::string&)>;
    PlanningMaps(PlanningRegistry& registry, Report report);

    [[nodiscard]] const traffic_planning_core::TransportNetwork* network(const std::string& id,
                                                                         std::uint32_t version) const;
    [[nodiscard]] std::optional<MapPosition> position(const std::string& id, std::uint32_t version,
                                                      const std::string& node) const;
    std::function<void(const std::string&)> on_prepared;
    std::function<void(const std::string&)> on_removed;
    [[nodiscard]] const nlohmann::json* document(const traffic_planning_core::EnvironmentId& id) const;
    [[nodiscard]] const requirements::Stations* stations(const traffic_planning_core::EnvironmentId& id) const;
    void save(const std::string& id, std::uint32_t version, nlohmann::json document);
    void suspend(const std::string& id);
    void remove(const std::string& id);
    void set_registry_ready(bool ready);
    void wait_for(const std::string& map, const std::string& robot);
    void received(const std::string& map, const std::string& robot);
    [[nodiscard]] MapPlanningContext* context(const std::string& id) { return registry_.find(id); }
    [[nodiscard]] MapPlanningContext* with_profile(const std::string& map, const std::string& robot,
                                                   const traffic_planning_core::GeometryProfile& profile);

private:
    struct Floor {
        nlohmann::json document;
        requirements::Stations stations;
        std::uint64_t revision{};
        std::uint32_t version{};
        std::map<std::string, traffic_planning_core::GeometryProfile> profiles;
        std::set<std::string> waiting;
        std::vector<MapProblem> issues;
        bool draft{};
        bool prepared{};
        bool profiles_changed{};
        bool retired{};
    };

    void prepare(const std::string& id, Floor& floor);
    void refresh(const std::string& id, const Floor& floor);

    PlanningRegistry& registry_;
    Report report_;
    std::map<std::string, Floor> floors_;
    std::uint64_t revision_{};
    bool registry_ready_{};
};

} // namespace fleet_control::planning
