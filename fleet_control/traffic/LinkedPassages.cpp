#include "traffic/LinkedPassages.hpp"

#include <algorithm>
#include <cstdint>
#include <set>
#include <string_view>
#include <unordered_map>

namespace traffic {
namespace {

bool consistent(const Graph& graph, PassageRoute route) {
    const auto& [base, plan, next] = route;
    if (base.robot.empty() || base.robot != plan.robot || base.key.empty() || base.key != plan.key ||
        base.map != graph.map_id || plan.map != base.map || base.version != graph.version ||
        plan.version != base.version || base.reached != plan.reached || base.reached >= base.nodes.size() ||
        base.nodes.size() != base.edges.size() + 1 || plan.nodes.size() != plan.edges.size() + 1 ||
        base.nodes.size() > plan.nodes.size() ||
        !std::equal(base.nodes.begin(), base.nodes.end(), plan.nodes.begin()) ||
        !std::equal(base.edges.begin(), base.edges.end(), plan.edges.begin()))
        return false;

    if (plan.nodes.front() >= graph.nodes.size()) return false;
    if (!next.empty() && (base.nodes.size() != plan.nodes.size() || base.terminal_parking)) return false;
    for (std::size_t i = 0; i < plan.edges.size(); ++i) {
        if (plan.edges[i] >= graph.edges.size()) return false;
        const auto& edge = graph.edges[plan.edges[i]];
        if (edge.from != plan.nodes[i] || edge.to != plan.nodes[i + 1] || edge.to >= graph.nodes.size())
            return false;
    }
    return true;
}

} // namespace

std::optional<PassageSnapshot> linked_passages(const Graph& graph, std::span<const PassageRoute> routes) {
    std::map<std::string_view, PassageRoute> by_robot;
    for (const auto& route : routes)
        if (!consistent(graph, route) || !by_robot.emplace(route.base.robot, route).second) return {};

    // Строим индекс один раз на весь снимок. Сам подтверждённый узел ещё занят.
    struct Visit { const PassageRoute& route; std::size_t index; };
    std::unordered_map<std::uint32_t, std::vector<Visit>> visits;
    using Lane = std::pair<std::uint32_t, std::uint32_t>;
    std::map<Lane, std::set<std::string_view>> future;
    for (const auto& [id, route] : by_robot) {
        for (auto i = route.base.reached; i < route.plan.nodes.size(); ++i)
            visits[route.plan.nodes[i]].push_back({route, i});
        for (auto index : route.next_edges) {
            if (index >= graph.edges.size()) return {};
            const auto& edge = graph.edges[index];
            future[{edge.to, edge.from}].insert(id);
        }
    }

    PassageSnapshot result;
    for (const auto& [id, route] : by_robot) {
        const auto& base = route.base;
        const auto& plan = route.plan;
        auto& out = result[base.robot];
        // Будущий шаг влияет только на сравнение вариантов. Границу подъезда он не сдвигает.
        for (auto i = base.edges.size(); !future.empty() && i < plan.edges.size(); ++i) {
            const auto it = future.find({plan.nodes[i], plan.nodes[i + 1]});
            if (it == future.end()) continue;
            for (auto peer : it->second)
                if (peer != id) out.future.push_back({std::string(peer), i});
        }
        bool connected = false;
        for (auto i = base.reached; i < plan.nodes.size(); ++i) {
            // Отдельные пересечения на соседних узлах разделяет своё свободное ребро.
            bool continues = false;
            for (const auto& [peer, j] : visits.at(plan.nodes[i])) {
                if (peer.base.robot == id) continue;
                if (!connected) {
                    out.sections.push_back({i, i, {}});
                    connected = true;
                }
                const auto& other = peer.plan.nodes;
                const bool next = i + 1 < plan.nodes.size();
                const bool same = next && j + 1 < other.size() && plan.nodes[i + 1] == other[j + 1];
                const bool back = next && j > peer.base.reached && plan.nodes[i + 1] == other[j - 1];
                auto& section = out.sections.back();
                section.last = i;
                section.contacts.push_back({peer.base.robot, i, j, i < base.nodes.size(),
                                            j < peer.base.nodes.size(), same, back});
                continues |= same || back;
            }
            if (!continues && out.sections.size() == 2) break;
            connected = continues;
        }
        // Считаем от конца base до узла перед входом. Уже выданные рёбра не меняем.
        if (!out.sections.empty() && out.sections.front().first > base.nodes.size())
            out.approach_edges = out.sections.front().first - base.nodes.size();
    }
    return result;
}

} // namespace traffic
