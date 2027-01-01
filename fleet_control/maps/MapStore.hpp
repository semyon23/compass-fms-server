#ifndef FLEETMANAGERSYSTEM_MAPSTORE_HPP
#define FLEETMANAGERSYSTEM_MAPSTORE_HPP

#pragma once

#include <boost/asio/awaitable.hpp>
#include <boost/asio/io_context.hpp>
#include <boost/asio/steady_timer.hpp>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include "maps/DraftMap.hpp"
#include "maps/MapAccess.hpp"
#include "maps/MapLocation.hpp"
#include "maps/MissionStops.hpp"
#include "services/Services.hpp"

namespace fleet_control::planning { class PlanningMaps; struct MapApplication; }

class MapStore {
public:
    MapStore(asio::io_context& io_context, Services& services,
             fleet_control::planning::PlanningMaps& planning);

    [[nodiscard]] fleet_control::planning::MapApplication application(const std::string& map) const;
    [[nodiscard]] bool active(const std::string& map) const;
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
    const DraftMap* find(const std::string& map_id) const;
    void remove(const std::string& map_id);

    void put(const fms::database::v1::MapRecord& record, DraftMap graph, nlohmann::json document);
    std::function<bool(const std::string&)> can_edit;
    std::function<std::vector<std::string>(const std::string&)> removal_blockers;
    [[nodiscard]] std::string instance(const std::string& id) const {
        const auto it = maps_.find(id);
        return it == maps_.end() ? std::string{} : it->second.instance;
    }
    [[nodiscard]] bool editing(const std::string& id) const { return access_.editing(id); }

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
        std::string instance;
        DraftMap graph;
    };
    std::unordered_map<std::string, Map> maps_;
};

#endif //FLEETMANAGERSYSTEM_MAPSTORE_HPP
