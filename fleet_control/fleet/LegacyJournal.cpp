#include "fleet/LegacyJournal.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <utility>

namespace fleet_control::planning::dispatch::journal {
namespace {

using Json = nlohmann::json;
namespace db = fms::database::v1;
using Record = db::ControlCommandRecord;
using Environment = traffic_planning_core::PlanningEnvironment;

bool same_mission(const Json& saved, const Json& current) {
    for (const auto* key : {"id", "robotId", "mapId", "name", "priority", "requestedRobotId", "steps", "createdAt"})
        if (saved.at(key) != current.at(key)) return false;
    for (const auto* key : {"requiredEquipment", "yieldFrom", "transitYield", "service"}) {
        if (saved.contains(key) != current.contains(key)) return false;
        if (saved.contains(key) && saved.at(key) != current.at(key)) return false;
    }
    return true;
}

bool matches_indexes(const Json& indices, const Json& path, const std::vector<std::string>& ids) {
    if (!indices.is_array() || !path.is_array() || indices.size() > path.size()) return false;
    for (std::size_t i = 0; i < indices.size(); ++i) {
        const auto& index = indices.at(i);
        if (!index.is_number_unsigned() || index >= ids.size() || path.at(i) != ids.at(index.get<std::size_t>()))
            return false;
    }
    return true;
}

bool original_paths(const Record& row, const Json& saved, const Mission& job) {
    fms::dispatch::v1::AddMissionRequest add;
    if (!add.ParseFromString(row.request_proto()) || std::cmp_not_equal(add.mission().nodes_size(), job.steps.size()))
        return false;
    for (int i = 0; i < add.mission().nodes_size(); ++i) {
        const auto& step = add.mission().nodes(i);
        const auto& move = step.move();
        const auto& nodes = saved.at("routes").at(i);
        const auto& edges = saved.at("edges").at(i);
        if (step.name() != job.steps.at(i).node_id || !step.has_move() || move.released_nodes() != 1 ||
            !nodes.is_array() || !edges.is_array() || std::cmp_not_equal(move.nodes_size(), nodes.size()) ||
            std::cmp_not_equal(move.edges_size(), edges.size())) return false;
        for (int j = 0; j < move.nodes_size(); ++j)
            if (nodes.at(j) != move.nodes(j).node_id()) return false;
        for (int j = 0; j < move.edges_size(); ++j)
            if (edges.at(j) != move.edges(j).edge_id()) return false;
    }
    return true;
}

bool translate(Record& row, const Json& saved, const Mission& job, const Json& document,
               const Environment& environment, const LegacyLayout& layout, std::uint32_t update) {
    const auto& base = saved.at("protectedBase");
    const auto& reached = base.at("reached");
    if (saved.at("version") != 1 || saved.at("mapVersion") != row.map_version() ||
        saved.at("attempt") != row.attempt() || !same_mission(saved.at("mission"), document) ||
        base.at("robot") != job.robot_id || base.at("map") != job.map_id || base.at("version") != row.map_version() ||
        saved.at("routes").size() != job.steps.size() || saved.at("edges").size() != job.steps.size() ||
        !reached.is_number_unsigned() || reached >= base.at("nodes").size() ||
        base.at("nodes").size() != base.at("edges").size() + 1 || saved.value("cancelBeforeAdd", false)) return false;

    const auto key = job.id + "/" + std::to_string(row.attempt()) + "/";
    std::size_t index = 0;
    while (index < job.steps.size() && base.at("key") != key + assignment::Step{index}.id()) ++index;
    if (index == job.steps.size()) return false;
    const auto& nodes = saved.at("routes").at(index);
    const auto& edges = saved.at("edges").at(index);
    if (!matches_indexes(base.at("nodes"), nodes, layout.nodes) ||
        !matches_indexes(base.at("edges"), edges, layout.edges) || nodes.size() != edges.size() + 1) return false;

    const assignment::Step step{index};
    if (row.kind() == db::CONTROL_COMMAND_KIND_CANCEL_MISSION) return true;
    if (row.kind() == db::CONTROL_COMMAND_KIND_ADD_MISSION) {
        if (index || row.revision() || base.at("nodes").size() != 1 || !original_paths(row, saved, job)) return false;
    } else if (row.kind() != db::CONTROL_COMMAND_KIND_EXTEND_MISSION || row.move_node_id() != step.id()) return false;

    // Старый формат не содержит доказательства повторной попытки. Допускается только первый order.
    const auto& state = saved.at("mission").at("stepStates").at(index);
    if (!state.is_object()) return false;
    if (const auto attempts = state.find("attempts"); attempts != state.end() &&
        (!attempts->is_number_unsigned() || *attempts > 1)) return false;
    const auto& target = job.steps[index].node_id;
    auto stations = Json::array();
    if (index && environment.network().stations.contains(job.steps[index - 1].node_id))
        stations.push_back({0, job.steps[index - 1].node_id});
    if (environment.network().stations.contains(target) && nodes.size() == base.at("nodes").size())
        stations.push_back({nodes.size() - 1, target});
    const auto count = base.at("nodes").size();
    Json prefix = Json::array();
    for (std::size_t i = 0; i < count; ++i) prefix.push_back(nodes.at(i));
    Json links = Json::array();
    for (std::size_t i = 0; i + 1 < count; ++i) links.push_back(edges.at(i));
    // Допустимое значение update для непрерывной цепочки затем обязательно сверяется с checkpoint и State.
    const Json metadata{
        {"schema", "planning/2"}, {"environment_revision", environment.id.revision},
        {"assignment", std::uint64_t{row.attempt()} + 1}, {"target", target}, {"arrival", nodes.back()},
        {"window_ms", layout.waiting_allowance.count()}, {"order", step.order(job.id)}, {"update", update},
        {"step_index", index}, {"step_attempt", 1}, {"confirmed_visit", reached}, {"tolerance_m", saved_tolerance(layout.tolerance_m)},
        {"stations", stations}, {"legacy_nodes", prefix}, {"legacy_edges", links}
    };
    row.set_recovery_json(metadata.dump());
    return true;
}

} // namespace

std::optional<LegacyLayout> legacy_layout(const traffic_planning_core::EnvironmentId& id, const Json& document,
                                           snapshots::Milliseconds window, std::optional<double> tolerance_m) {
    if (window.count() <= 0 || (tolerance_m && (!std::isfinite(*tolerance_m) || *tolerance_m < 0.))) return {};
    LegacyLayout result{id, {}, {}, window, tolerance_m};
    try {
        for (const auto* field : {"waypoints", "stations"}) {
            if (!document.contains(field)) continue;
            if (!document.at(field).is_array()) return {};
            for (const auto& node : document.at(field)) result.nodes.push_back(node.at("id").get<std::string>());
        }
        if (!document.at("edges").is_array()) return {};
        for (const auto& edge : document.at("edges")) {
            if (edge.at("from") != edge.at("to")) result.edges.push_back(edge.at("id").get<std::string>());
        }
    } catch (const Json::exception&) {
        return {};
    }
    return result;
}

bool normalize_legacy(std::vector<db::StoredControlCommand>& records, const Mission& job,
                      const Environment& environment, const LegacyLayout* layout) {
    try {
        std::optional<Json> document;
        // Отдельный счётчик обновлений каждого заказа. Пропуски ревизий исключает replay.
        std::map<std::string, std::uint32_t> updates;
        std::ranges::sort(records, {}, [](const auto& item) { return item.command().revision(); });
        for (auto& stored : records) {
            auto& row = *stored.mutable_command();
            const auto saved = Json::parse(row.recovery_json());
            if (!saved.is_object()) return false;
            if (saved.contains("schema")) {
                if (saved.at("schema") != "planning/1" && saved.at("schema") != "planning/2") return false;
                continue;
            }
            if (!layout || layout->environment != environment.id || row.robot_id() != job.robot_id ||
                row.map_id() != job.map_id || row.mission_id() != job.id) return false;
            if (!document) document = mission_json(job);
            const auto update = row.kind() == db::CONTROL_COMMAND_KIND_EXTEND_MISSION
                ? ++updates[row.move_node_id()] : 0u;
            if (!translate(row, saved, job, *document, environment, *layout, update)) return false;
        }
        return true;
    } catch (const Json::exception&) {
        return false;
    }
}

} // namespace fleet_control::planning::dispatch::journal
