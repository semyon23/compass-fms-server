#pragma once

#include <optional>
#include <string>
#include <vector>

namespace mission_planning_core {

struct Dimensions {
    double length_m{};
    double width_m{};
    std::optional<double> height_m{}; // Длина и ширина могут быть известны без высоты.

    bool operator==(const Dimensions&) const = default;
};

enum class MassCheck { MissingMass, NoLimit, WithinLimit, ExceedsLimit, InvalidValue };

struct Load {
    std::string load_id;
    std::string load_type;
    std::optional<double> mass_kg;
    std::optional<Dimensions> dimensions;
    std::optional<std::string> position;

    // Результат для одного груза. Общая масса на борту зависит от порядка операций.
    [[nodiscard]] MassCheck check_mass(std::optional<double> limit_kg) const;
};

struct LoadProfile {
    std::string load_type;
    std::vector<std::string> positions; // Пусто — все устройства этого робота.
    std::optional<double> max_mass_kg;
    std::optional<Dimensions> dimensions;
    std::optional<double> min_height_m;
    std::optional<double> max_height_m;
    std::optional<double> min_depth_m;
    std::optional<double> max_depth_m;
};

enum class ActionScope { Node, Edge, Zone, Instant };

struct ActionSignature {
    std::string type;
    ActionScope scope{ActionScope::Node};
    std::vector<std::string> parameter_keys;
};

struct TransferInterface {
    std::string method;
    std::string side;
};

struct RobotCapabilities {
    std::string robot_class;
    std::vector<std::string> equipment;
    std::vector<ActionSignature> actions;
    std::vector<std::string> load_positions; // Пусто — нет грузозахвата.
    std::optional<double> max_load_mass_kg;
    std::vector<LoadProfile> load_profiles;
    std::vector<TransferInterface> transfers;
};

struct StationRequirements {
    std::vector<std::string> required_equipment;
    std::vector<std::string> allowed_actions;
    std::vector<std::string> allowed_load_types;
    std::optional<double> max_load_mass_kg;
    std::optional<double> transfer_height_m;
    std::optional<std::string> transfer_method;
    std::optional<std::string> transfer_side;
    std::optional<double> transfer_depth_m;
    // Control разворачивает группы. Пустой список запрещает доступ, отсутствие снимает ограничение.
    std::optional<std::vector<std::string>> allowed_robot_ids;
    std::vector<std::string> allowed_robot_classes;
    bool operator==(const StationRequirements&) const = default;
};

struct Arrival {
    std::string node_id;
    StationRequirements station;
    bool operator==(const Arrival&) const = default;
};

enum class LoadAction { Pick, Drop };

struct LoadOperation {
    LoadAction action;
    Load load;
};

struct MissionStep {
    std::string target_id;
    std::vector<Arrival> arrivals;
    std::vector<ActionSignature> required_actions;
    std::vector<LoadOperation> load_operations;
    bool continues_visit{}; // Same stop and approach, separate execution command.
};

struct MissionRequirements {
    std::vector<std::string> required_equipment;
    std::vector<MissionStep> steps; // Первый шаг задаёт цель оценки, порядок важен и для остальных.
};

} // namespace mission_planning_core
