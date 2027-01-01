#pragma once

#include "traffic_planning_core/model/PlanningIds.hpp"
#include "traffic_planning_core/model/Waiting.hpp"

#include <cstddef>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace fleet_control::planning::movement {

struct Part {
    std::vector<std::string> nodes;
    std::vector<std::string> edges;
};

struct Parts {
    Part released;
    Part planned;
};

// Один узел может встречаться несколько раз. Границу определяет номер посещения.
[[nodiscard]] std::optional<Parts> split(std::span<const std::string> nodes, std::span<const std::string> edges,
                                         std::size_t visit, std::size_t base_end, std::string_view confirmed_node);

struct Route {
    std::string progress_source = "last_known";
    std::string robot_id;
    std::string map_id;
    std::string mission_id;
    int step_index{};
    std::vector<std::string> nodes;
    std::vector<std::string> edges;
    std::vector<std::string> planned_nodes;
    std::vector<std::string> planned_edges;
    std::vector<std::string> goals;
    std::string next_mission_id;
    std::uint64_t map_version{};
    std::string map_instance_id{};
    std::string registration_id{};
};

struct Blockage {
    std::string mission;
    std::string robot;
    std::string node;
    std::string owner;
    traffic_planning_core::WaitReason reason;
    bool cyclic{};
    bool owner_idle{};
};

// Только опубликованные факты. При утрате актуальности сохраняется последний известный маршрут.
struct Status {
    std::string map_id;
    std::optional<traffic_planning_core::SnapshotId> source;
    traffic_planning_core::Milliseconds at{};
    std::vector<Route> routes;
    std::vector<Blockage> blocked;
};

} // namespace fleet_control::planning::movement
