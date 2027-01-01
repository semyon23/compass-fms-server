#ifndef FLEETMANAGERSYSTEM_MAPSTORE_HPP
#define FLEETMANAGERSYSTEM_MAPSTORE_HPP

#pragma once

#include <boost/asio/awaitable.hpp>
#include <boost/asio/io_context.hpp>
#include <boost/asio/steady_timer.hpp>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <unordered_map>

#include "maps/Graph.hpp"
#include "maps/MapAccess.hpp"
#include "maps/MapLocation.hpp"
#include "maps/MissionStops.hpp"
#include "services/Services.hpp"
#include "routing/Router.hpp"
#include "traffic/FixedRouteGate.hpp"

namespace fleet_control::planning { class PlanningMaps; }

class MapStore {
public:
    MapStore(asio::io_context& io_context, Services& services, double default_speed,
             fleet_control::planning::PlanningMaps& planning);

    void start();
    void stop();

    bool loaded() const { return loaded_; }
    std::function<void()> on_change;
    std::function<void(const std::string&)> on_map_loaded;
    [[nodiscard]] auto edit(const std::string& id) { return access_.edit(id); }
    [[nodiscard]] auto position(const std::string& id) { return access_.position(id); }
    [[nodiscard]] bool uncertain(const std::string& id) const { return access_.uncertain(id); }
    void reconcile(std::string id);
    [[nodiscard]] std::optional<StopIssue> check_mission(const std::string& map,
                                                          std::span<const std::string> stops) const;
    [[nodiscard]] MapLocation locate(const std::string& map, const std::string& node) const;
    const Graph* find(const std::string& map_id) const;
    routing::Router* router(const std::string& map_id);   // поиск пути по карте; nullptr — карты нет
    const traffic::TimedDetourPlanner* timed_detour(const std::string& map_id);
    void remove(const std::string& map_id);

    void put(const fms::database::v1::MapRecord& record, Graph graph,
             routing::Router router, nlohmann::json document);
    double default_speed() const { return default_speed_; }
private:
    asio::awaitable<void> load();
    asio::awaitable<void> reload(std::string id);
    void add_record(const fms::database::v1::MapRecord& map);

    asio::io_context& io_context_;
    Services& services_;
    fleet_control::planning::PlanningMaps& planning_;
    MapAccess access_;
    std::map<std::string, asio::steady_timer> reloads_;
    bool loaded_{false};
    bool stopped_{false};
    asio::steady_timer retry_timer_;
    struct Map {
        google::protobuf::Timestamp created_at;
        Graph graph;
        routing::Router router;
        std::optional<traffic::TimedDetourPlanner> detour;
    };
    std::unordered_map<std::string, Map> maps_;
    double default_speed_;
};

#endif //FLEETMANAGERSYSTEM_MAPSTORE_HPP
