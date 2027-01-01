#include "Cargo.hpp"

#include "LoadCompatibility.hpp"

#include <algorithm>
#include <expected>
#include <map>
#include <string_view>
#include <utility>

namespace mission_planning_core::candidates {
namespace {

using Reason = ExclusionReason;
// Индексы соответствуют позициям робота. Ссылки на грузы живут только во время расчёта.
using Manifest = std::vector<const Load*>;
using Alternatives = std::vector<Manifest>;
using Transition = std::expected<Alternatives, Reason>;

void add_unique(Alternatives& options, Manifest manifest) {
    if (!std::ranges::contains(options, manifest)) options.push_back(std::move(manifest));
}

// Для взаимозаменяемых мест достаточно рассмотреть одно свободное место в группе.
// Ограничение любого последующего шага может сделать места различными уже при погрузке.
std::vector<std::size_t> position_groups(const RobotCapabilities& robot, const MissionRequirements& mission) {
    std::vector<std::string_view> named;
    for (const auto& step : mission.steps)
        for (const auto& op : step.load_operations)
            if (op.load.position) named.push_back(*op.load.position);

    std::map<std::vector<std::size_t>, std::size_t> representatives;
    std::vector<std::size_t> groups;
    for (const auto& position : robot.load_positions) {
        if (std::ranges::contains(named, position)) {
            groups.push_back(groups.size());
            continue;
        }
        std::vector<std::size_t> profiles;
        for (std::size_t i = 0; i < robot.load_profiles.size(); ++i)
            if (std::ranges::contains(robot.load_profiles[i].positions, position)) profiles.push_back(i);
        const auto group = representatives.try_emplace(std::move(profiles), groups.size()).first;
        groups.push_back(group->second);
    }
    return groups;
}

std::optional<Reason> mass_denial(const Manifest& aboard, const Load& load,
                                  const RobotCapabilities& robot, const Load* replaced = nullptr) {
    if (load.check_mass(robot.max_load_mass_kg) == MassCheck::InvalidValue)
        return Reason::InvalidLoadData;
    if (!load.mass_kg || !robot.max_load_mass_kg) return {};
    double known_kg = *load.mass_kg;
    for (const auto* item : aboard)
        if (item && item != replaced && item->mass_kg) known_kg += *item->mass_kg;
    if (known_kg > *robot.max_load_mass_kg) return Reason::RobotMassLimit;
    return {};
}

struct Devices {
    const RobotCapabilities& robot;
    std::vector<std::size_t> groups;
    TimeBudget budget;
};

Transition pick(const Manifest& aboard, const Load& load, const Devices& devices,
                const StationRequirements& station) {
    const auto& robot = devices.robot;
    if (aboard.empty()) return std::unexpected(Reason::NoLoadDevice);
    if (!load.load_id.empty() && std::ranges::any_of(aboard, [&](const Load* item) {
            return item && item->load_id == load.load_id;
        }))
        return std::unexpected(Reason::DuplicateLoad);
    if (const auto denied = mass_denial(aboard, load, robot)) return std::unexpected(*denied);

    Alternatives options;
    Reason failure = load.position ? Reason::PositionUnavailable : Reason::NoFreePosition;
    std::vector<bool> tried(aboard.size());
    for (std::size_t slot = 0; slot < aboard.size(); ++slot) {
        const auto& position = robot.load_positions[slot];
        if (aboard[slot] || (load.position && *load.position != position)) continue;
        if (tried[devices.groups[slot]]) continue;
        tried[devices.groups[slot]] = true;
        if (auto denied = load_denial(load, position, robot, station)) {
            if (*denied != Reason::PositionUnavailable || failure == Reason::NoFreePosition)
                failure = *denied;
            continue;
        }
        options.push_back(aboard);
        options.back()[slot] = &load;
    }
    if (options.empty()) return std::unexpected(failure);
    return options;
}

std::optional<Dimensions> reconcile_dimensions(const std::optional<Dimensions>& observed, Dimensions requested) {
    if (!observed) return requested;
    if (observed->length_m != requested.length_m || observed->width_m != requested.width_m) return {};
    if (observed->height_m && requested.height_m && observed->height_m != requested.height_m) return {};
    if (!requested.height_m) requested.height_m = observed->height_m;
    return requested;
}

Transition drop(const Manifest& aboard, const Load& requested, const RobotCapabilities& robot,
                const StationRequirements& station) {
    if (requested.check_mass(std::nullopt) == MassCheck::InvalidValue)
        return std::unexpected(Reason::InvalidLoadData);
    Alternatives options;
    Reason failure = Reason::MissingLoad;
    for (std::size_t slot = 0; slot < aboard.size(); ++slot) {
        const auto* carried = aboard[slot];
        if (!carried || (!requested.load_id.empty() && requested.load_id != carried->load_id)) continue;
        const auto& position = robot.load_positions[slot];
        if (requested.position && *requested.position != position) {
            failure = Reason::PositionUnavailable;
            continue;
        }
        if (!requested.load_type.empty() && requested.load_type != carried->load_type) {
            failure = Reason::LoadMismatch;
            continue;
        }
        // При выгрузке заявка может содержать только ID. Сохраняем известные свойства груза.
        Load actual = *carried;
        if (requested.mass_kg && (!actual.mass_kg || *requested.mass_kg > *actual.mass_kg))
            actual.mass_kg = requested.mass_kg;
        if (requested.dimensions) {
            actual.dimensions = reconcile_dimensions(actual.dimensions, *requested.dimensions);
            if (!actual.dimensions) {
                failure = Reason::LoadMismatch;
                continue;
            }
        }
        if (auto denied = mass_denial(aboard, actual, robot, carried)) {
            failure = *denied;
            continue;
        }
        if (auto denied = load_denial(actual, position, robot, station)) {
            failure = *denied;
            continue;
        }
        options.push_back(aboard);
        options.back()[slot] = nullptr;
    }
    if (options.empty()) return std::unexpected(failure);
    return options;
}

std::expected<Manifest, Reason> initial_manifest(const Devices& devices, std::span<const Load> loads) {
    Manifest aboard(devices.robot.load_positions.size());
    std::vector<const Load*> ordered;
    for (const auto& load : loads) ordered.push_back(&load);
    std::ranges::stable_partition(ordered, [](const Load* load) { return load->position.has_value(); });
    for (const auto* load : ordered) {
        auto options = pick(aboard, *load, devices, {});
        if (!options) return std::unexpected(options.error());
        // Фактическое положение нельзя выбирать в пользу новой миссии.
        if (options->size() != 1) return std::unexpected(Reason::PositionUnavailable);
        aboard = std::move(options->front());
    }
    return aboard;
}

Transition at_station(const Alternatives& before, const MissionStep& step,
                      const Devices& devices, const StationRequirements& station, std::size_t& operation) {
    Alternatives states = before;
    for (const auto& op : step.load_operations) {
        Alternatives next;
        std::optional<Reason> failure;
        std::size_t checked = 0;
        for (const auto& aboard : states) {
            devices.budget.check_periodically(checked++);
            auto options = op.action == LoadAction::Pick
                ? pick(aboard, op.load, devices, station)
                : drop(aboard, op.load, devices.robot, station);
            if (!options) {
                if (!failure) failure = options.error();
                continue;
            }
            for (auto& option : *options) add_unique(next, std::move(option));
        }
        if (next.empty()) return std::unexpected(*failure);
        states = std::move(next);
        ++operation;
    }
    return states;
}

} // namespace

std::optional<Rejection> check_cargo(const RobotSnapshot& robot, const MissionRequirements& mission,
                                     const Arrival& first, std::span<const Approaches> approaches, TimeBudget budget) {
    const auto& steps = mission.steps;
    if (robot.current_loads.empty() && std::ranges::all_of(steps, [](const auto& step) {
            return step.load_operations.empty();
        }))
        return {};

    const Devices devices{robot.capabilities, position_groups(robot.capabilities, mission), budget};
    auto initial = initial_manifest(devices, robot.current_loads);
    if (!initial) return Rejection{initial.error()};
    Alternatives states;
    states.push_back(std::move(*initial));
    for (std::size_t i = 0; i < steps.size(); ++i) {
        if (steps[i].load_operations.empty()) continue;
        Alternatives next;
        std::optional<Rejection> failure;
        for (const auto* arrival : approaches[i]) {
            budget.check();
            if (i == 0 && arrival != &first) continue;
            std::size_t operation = 0;
            auto options = at_station(states, steps[i], devices, arrival->station, operation);
            if (!options) {
                if (!failure) failure = Rejection{options.error(), i, arrival->node_id, operation,
                                                   steps[i].load_operations.at(operation).load.position};
                continue;
            }
            for (auto& option : *options) add_unique(next, std::move(option));
        }
        if (next.empty()) return failure;
        states = std::move(next);
    }
    return {};
}

} // namespace mission_planning_core::candidates
