#include "coordination/deadlocks/WaitGraph.hpp"

#include <algorithm>
#include <map>
#include <set>

namespace traffic_planning_core::deadlocks {
namespace {

using Graph = std::map<std::string, std::vector<std::string>>;

// Два обхода Косарайю. Явный стек не зависит от длины цепочки ожидания.
std::vector<std::string> finish_order(const Graph& graph) {
    struct Frame {
        std::string id;
        std::size_t next{};
    };
    std::vector<Frame> stack;
    std::set<std::string> seen;
    std::vector<std::string> order;
    for (const auto& [id, neighbours] : graph) {
        if (!seen.insert(id).second) continue;
        stack.push_back({id});
        while (!stack.empty()) {
            auto& current = stack.back();
            const auto& edges = graph.at(current.id);
            if (current.next == edges.size()) {
                order.push_back(current.id);
                stack.pop_back();
                continue;
            }
            const auto& target = edges[current.next++];
            if (seen.insert(target).second) stack.push_back({target});
        }
    }
    return order;
}

} // namespace

std::vector<Component> cycles(std::span<const WaitDependency> waits) {
    Graph forward, reverse;
    for (const auto& edge : waits) {
        const auto& from = edge.waiting.robot_id;
        if (from == edge.owner) continue;
        forward[from].push_back(edge.owner);
        reverse[edge.owner].push_back(from);
        forward.try_emplace(edge.owner);
        reverse.try_emplace(from);
    }
    auto order = finish_order(forward);
    std::ranges::reverse(order);
    std::vector<Component> result;
    std::set<std::string> seen;
    for (const auto& id : order) {
        if (!seen.insert(id).second) continue;
        Component group{id};
        for (std::size_t i = 0; i < group.size(); ++i) {
            for (const auto& target : reverse.at(group[i])) {
                if (seen.insert(target).second) group.push_back(target);
            }
        }
        if (group.size() < 2) continue;
        std::ranges::sort(group);
        result.push_back(std::move(group));
    }
    std::ranges::sort(result);
    return result;
}

} // namespace traffic_planning_core::deadlocks
