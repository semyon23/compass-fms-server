#include "assignment/Requirements.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace fleet_control::planning::requirements {
namespace {

using nlohmann::json;
namespace core = mission_planning_core;
using Codes = std::vector<std::string>;

void require(bool valid, const std::string& field) {
    if (!valid) throw std::invalid_argument(field);
}

std::string code(const json& value, const std::string& field) {
    require(value.is_string(), field);
    auto text = value.get<std::string>();
    require(!text.empty() && text.find_first_of(",\r\n") == std::string::npos &&
            text.find_first_not_of(" \t") == 0 && text.find_last_not_of(" \t") == text.size() - 1, field);
    return text;
}

double measurement(const json& value, const std::string& field, bool positive = false) {
    require(value.is_number(), field);
    const auto number = value.get<double>();
    require(std::isfinite(number) && (positive ? number > 0 : number >= 0), field);
    return number;
}

Codes codes(const json& values, const std::string& field) {
    require(values.is_array() && (!values.empty() || field == "allowedRobotIds"), field);
    Codes result;
    for (const auto& value : values) {
        auto item = code(value, field);
        require(!std::ranges::contains(result, item), field);
        result.push_back(std::move(item));
    }
    return result;
}

Codes restricted(const json& values, const std::string& field, const Codes* parent) {
    auto list = codes(values, field);
    if (parent) {
        for (const auto& item : list) require(std::ranges::contains(*parent, item), field);
    }
    return list;
}

core::StationRequirements apply_rules(const json& rules, core::StationRequirements result = {}) {
    require(rules.is_object(), "compassRequirements");
    for (const auto& [key, value] : rules.items()) {
        if (key == "requiredEquipment") {
            for (const auto& item : codes(value, key))
                if (!std::ranges::contains(result.required_equipment, item)) result.required_equipment.push_back(item);
        } else if (key == "allowedRobotIds") {
            auto& ids = result.allowed_robot_ids;
            ids = restricted(value, key, ids ? &*ids : nullptr);
        } else if (key == "allowedRobotClasses" || key == "allowedActions" || key == "allowedLoadTypes") {
            auto& list = key == "allowedRobotClasses" ? result.allowed_robot_classes :
                         key == "allowedActions" ? result.allowed_actions : result.allowed_load_types;
            list = restricted(value, key, list.empty() ? nullptr : &list);
        } else if (key == "maxLoadMassKg") {
            const auto mass = measurement(value, key);
            require(!result.max_load_mass_kg || mass <= *result.max_load_mass_kg, key);
            result.max_load_mass_kg = mass;
        } else if (key == "transferHeightM") result.transfer_height_m = measurement(value, key);
        else if (key == "transferDepthM") result.transfer_depth_m = measurement(value, key);
        else if (key == "transferMethod") result.transfer_method = code(value, key);
        else if (key == "transferSide") result.transfer_side = code(value, key);
        // Неизвестные ключи v1 остаются в документе редактора.
    }
    return result;
}

StationRules read_station(const json& station, std::string& approach) {
    const auto& data = station.at("compassRequirements");
    require(data.is_object() && data.contains("version") && data.at("version").is_number_integer() &&
            data.at("version") == 1, "compassRequirements.version");
    StationRules result;
    if (data.contains("station")) result.station = apply_rules(data.at("station"));
    if (data.contains("approaches")) {
        const auto& approaches = data.at("approaches");
        require(approaches.is_object(), "approaches");
        for (const auto& [id, rules] : approaches.items()) {
            approach = id;
            require(station.contains("interactionNodeIds") &&
                    std::ranges::any_of(station.at("interactionNodeIds"),
                        [&](const auto& node) { return node == id; }), "interactionNodeIds");
            result.approaches.emplace(id, apply_rules(rules, result.station));
        }
    }
    return result;
}

core::StationRequirements rules_for(const Stations& stations, const std::string& id, const std::string& arrival) {
    const auto station = stations.find(id);
    if (station == stations.end()) return {};
    const auto& rules = station->second;
    if (!rules.error.empty()) throw std::invalid_argument(id + "." + rules.error);
    const auto local = rules.approaches.find(arrival);
    return local == rules.approaches.end() ? rules.station : local->second;
}

void read_load(const json& rules, core::Load& load) {
    require(rules.is_object(), "loadRequirements");
    for (const auto& [key, value] : rules.items()) {
        if (key == "massKg") load.mass_kg = measurement(value, key);
        else if (key == "position") {
            const auto position = code(value, key);
            require(position != "Automatic" && (!load.position || *load.position == position), key);
            load.position = position;
        } else if (key == "dimensions") {
            require(value.is_object() && value.contains("lengthM") && value.contains("widthM"), key);
            core::Dimensions size{measurement(value.at("lengthM"), "dimensions.lengthM", true),
                                  measurement(value.at("widthM"), "dimensions.widthM", true), {}};
            if (value.contains("heightM")) size.height_m = measurement(value.at("heightM"), "dimensions.heightM", true);
            require(value.size() == (size.height_m ? 3u : 2u), key);
            load.dimensions = size;
        } else throw std::invalid_argument(key);
    }
}

void append_action(core::MissionStep& step, const json& action) {
    auto& signature = step.required_actions.emplace_back();
    signature.type = action.at("actionType").get<std::string>();
    const bool transfer = signature.type == "pick" || signature.type == "drop";
    core::Load load;
    if (action.contains("actionParameters")) {
        std::size_t index = 0;
        for (const auto& parameter : action.at("actionParameters")) {
            const auto path = "actionParameters[" + std::to_string(index++) + "]";
            const auto key = code(parameter.at("key"), path + ".key");
            require(!std::ranges::contains(signature.parameter_keys, key), path + ".key");
            signature.parameter_keys.push_back(key);
            if (!transfer) continue;
            const auto& value = parameter.at("value");
            if (key == "loadId") load.load_id = code(value, path + ".value");
            if (key == "loadType") load.load_type = code(value, path + ".value");
            if (key == "lhd") load.position = code(value, path + ".value");
        }
    }
    if (action.contains("loadRequirements")) {
        require(transfer, "loadRequirements");
        try {
            read_load(action.at("loadRequirements"), load);
        } catch (const std::invalid_argument& issue) {
            if (std::string_view{issue.what()} == "loadRequirements") throw;
            throw std::invalid_argument(std::string{"loadRequirements."} + issue.what());
        }
    }
    if (transfer) {
        const auto operation = signature.type == "pick" ? core::LoadAction::Pick : core::LoadAction::Drop;
        step.load_operations.push_back({operation, std::move(load)});
    }
}

} // namespace

std::string invalid_field(const nlohmann::json& action) {
    try {
        core::MissionStep step;
        append_action(step, action);
        return {};
    } catch (const std::invalid_argument& issue) {
        return issue.what();
    } catch (const json::exception&) {
        return "actionParameters";
    }
}

bool valid_requirements(const nlohmann::json& action) {
    return invalid_field(action).empty();
}

Stations read_stations(const json& document) {
    Stations result;
    if (!document.contains("stations")) return result;
    for (const auto& station : document.at("stations")) {
        if (!station.contains("compassRequirements")) continue;
        auto& rules = result[station.at("id").get<std::string>()];
        std::string approach;
        try {
            rules = read_station(station, approach);
        } catch (const std::invalid_argument& issue) {
            rules.error = issue.what();
            rules.error_approach = std::move(approach);
        }
    }
    return result;
}

core::MissionRequirements read_steps(const Mission& job, std::span<const Codes> arrivals, const Stations& stations) {
    require(arrivals.size() == job.steps.size(), "arrivals");
    core::MissionRequirements result;
    result.required_equipment = job.required_equipment;
    for (std::size_t i = 0; i < job.steps.size(); ++i) {
        const auto& source = job.steps[i];
        auto& step = result.steps.emplace_back();
        step.target_id = source.node_id;
        step.continues_visit = source.exchange_pick;
        for (const auto& node : arrivals[i]) step.arrivals.push_back({node, rules_for(stations, source.node_id, node)});
        for (const auto& action : source.actions) append_action(step, action);
    }
    return result;
}

} // namespace fleet_control::planning::requirements
