#pragma once

#include "traffic_planning_core/TrafficPlanner.hpp"

#include <algorithm>
#include <utility>

namespace traffic_planning_core::test {

inline Node transit(std::string id, Point point) {
    return {std::move(id), point, {NodeUsage::Transit}};
}

inline NetworkDefinition two_way_road() {
    return {
        .nodes = {{"A", {0, 0}}, transit("M", {1, 0}), {"B", {3, 0}}},
        .edges = {{"am", "A", "M"}, {"ma", "M", "A"}, {"mb", "M", "B"}, {"bm", "B", "M"}}
    };
}

inline auto prepare(NetworkDefinition input) {
    return TrafficPlanner{}.prepare_environment({"warehouse", 10, 1}, std::move(input));
}

inline bool reports(const NetworkIssues& issues, NetworkError error, std::string_view id) {
    return std::ranges::any_of(issues, [&](const auto& issue) {
        return issue.error == error && issue.element == id;
    });
}

} // namespace traffic_planning_core::test
