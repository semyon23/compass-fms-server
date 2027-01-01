#pragma once

#include "compass_config/FmsConfig.hpp"

#include <map>
#include <string>
#include <variant>
#include <vector>

namespace fleet_control::settings {

using Value = std::variant<bool, std::uint64_t, double, std::string>;
using Changes = std::map<std::string, Value>;

enum class Mode { NextPlan, NextCycle, Immediate, Maintenance, Restart, ReloadGateway, Cleanup, Unsupported };
struct Field {
    Value value;
    Mode mode;
    std::vector<std::string> services;
    std::string unit;
    std::optional<double> minimum{};
    std::optional<double> maximum{};
};
using Schema = std::map<std::string, Field>;

struct Revision {
    compass_config::FmsConfig saved;
    compass_config::FmsConfig active;
    Changes previous;
    Changes changes;
};

[[nodiscard]] Schema parameters(compass_config::FmsConfig config);
[[nodiscard]] bool live(Mode mode);
[[nodiscard]] Revision propose(const compass_config::FmsConfig& saved, const compass_config::FmsConfig& active,
                               const Changes& changes);

} // namespace fleet_control::settings
