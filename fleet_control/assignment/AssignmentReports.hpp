#pragma once

#include "missions/Mission.hpp"
#include "planning/assignment/Assignment.hpp"

#include <functional>
#include <map>

namespace fleet_control::planning::assignment {

struct Report {
    std::string robot;
    std::string reason;
    nlohmann::json summary = nlohmann::json::object();
    nlohmann::json candidates = nlohmann::json::array();
};

using Registration = std::function<std::string(const std::string&)>;
using Reports = std::map<std::string, Report>;

[[nodiscard]] Reports reports(const Applied& group, const Registration& registration);
[[nodiscard]] bool apply_report(Mission& job, Report report, std::int64_t evaluated, std::int64_t now);

} // namespace fleet_control::planning::assignment
