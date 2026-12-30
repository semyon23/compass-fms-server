#include "NetworkBuilder.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace traffic_planning_core::network {
namespace {

void mark_components(TransportNetwork& graph) {
    std::vector<NetworkNode*> pending;
    const auto visit = [&](NetworkNode& node) {
        if (node.component) return;
        node.component = graph.component_count;
        pending.push_back(&node);
    };
    for (auto& [id, root] : graph.nodes) {
        if (root.component) continue;
        ++graph.component_count;
        visit(root);
        while (!pending.empty()) {
            const auto* node = pending.back();
            pending.pop_back();
            for (const auto& edge : node->outgoing) visit(graph.nodes.at(graph.edges.at(edge).edge.to));
            for (const auto& edge : node->incoming) visit(graph.nodes.at(graph.edges.at(edge).edge.from));
        }
    }
}

void build_transitions(TransportNetwork& graph, NetworkIssues& issues) {
    std::set<std::string> reached;
    for (auto& [id, node] : graph.nodes) {
        if (node.point.rules.usage == NodeUsage::Transit) continue;
        for (const auto& first : node.outgoing) {
            Transition transition{id, {}, {}};
            const auto* current = &graph.edges.at(first);
            while (true) {
                transition.edges.push_back(current->edge.id);
                transition.length_m += current->length_m;
                if (!std::isfinite(transition.length_m)) {
                    issues.push_back({NetworkError::InvalidShape, current->edge.id, first});
                    return;
                }
                auto& to = graph.nodes.at(current->edge.to);
                if (to.point.rules.usage != NodeUsage::Transit) {
                    transition.to = to.point.id;
                    node.outgoing_transitions.push_back(graph.transitions.size());
                    to.incoming_transitions.push_back(graph.transitions.size());
                    graph.transitions.push_back(std::move(transition));
                    break;
                }
                reached.insert(to.point.id);
                if (transition.edges.size() > graph.nodes.size()) {
                    issues.push_back({NetworkError::TransitCycle, to.point.id});
                    return;
                }
                current = &graph.edges.at(*current->next_in_transit);
            }
        }
        // При равной стоимости параллельных рёбер выбор не зависит от порядка импорта.
        std::ranges::sort(node.outgoing_transitions, {}, [&](std::size_t index) -> const std::string& {
            return graph.transitions[index].edges.front();
        });
    }
    for (const auto& [id, node] : graph.nodes) {
        if (node.point.rules.usage == NodeUsage::Transit && !reached.contains(id)) {
            issues.push_back({NetworkError::TransitCycle, id});
        }
    }
}

void add_manual_sections(TransportNetwork& graph, const std::vector<SectionDefinition>& definitions,
                         std::vector<bool>& assigned, NetworkIssues& issues) {
    std::set<std::string> ids;
    for (const auto& input : definitions) {
        const bool known_mode = input.mode == TrafficMode::Automatic || input.mode == TrafficMode::Exclusive ||
                                input.mode == TrafficMode::SameDirection;
        if (input.id.empty() || !ids.insert(input.id).second || input.edges.empty() || !known_mode ||
            !std::isfinite(input.minimum_gap_m) || input.minimum_gap_m < 0 || input.max_robots == 0) {
            issues.push_back({NetworkError::InvalidSection, input.id});
            continue;
        }
        TrafficSection section{input.id, input.mode, {}, input.minimum_gap_m, input.max_robots};
        std::string previous;
        for (const auto& id : input.edges) {
            const auto it = graph.edges.find(id);
            if (it == graph.edges.end() || assigned[it->second.lane] ||
                (!previous.empty() && it->second.edge.from != previous)) {
                issues.push_back({NetworkError::InvalidSection, input.id, id});
                break;
            }
            const auto& edge = it->second;
            section.lanes.push_back({edge.lane, edge.along_lane});
            assigned[edge.lane] = true;
            for (const auto* node : {&edge.edge.from, &edge.edge.to}) {
                auto& gap = graph.nodes.at(*node).minimum_gap_m;
                gap = std::max(gap, input.minimum_gap_m);
            }
            previous = edge.edge.to;
        }
        graph.sections.push_back(std::move(section));
    }
}

// Автоматическая цепочка — топологический кандидат. Допустимость разъезда
// определяется отдельно по габаритам и доступному пространству.
void add_automatic_sections(TransportNetwork& graph, std::vector<bool>& assigned) {
    std::map<std::string, std::vector<std::size_t>> incident;
    for (std::size_t i = 0; i < graph.lanes.size(); ++i) {
        incident[graph.lanes[i].from].push_back(i);
        incident[graph.lanes[i].to].push_back(i);
    }
    const auto interior = [&](const std::string& id) {
        const auto& lanes = incident.at(id);
        return lanes.size() == 2 && graph.nodes.at(id).neighbours.size() == 2 &&
               !assigned[lanes[0]] && !assigned[lanes[1]];
    };
    const auto append_chain = [&](std::string start, std::size_t index) {
        TrafficSection section{std::nullopt, TrafficMode::Automatic, {}};
        while (!assigned[index]) {
            assigned[index] = true;
            const auto& lane = graph.lanes[index];
            const bool forward = lane.from == start;
            section.lanes.push_back({index, forward});
            start = forward ? lane.to : lane.from;
            const auto& next = incident.at(start);
            if (next.size() != 2 || graph.nodes.at(start).neighbours.size() != 2) break;
            index = next[0] == index ? next[1] : next[0];
        }
        graph.sections.push_back(std::move(section));
    };
    for (const auto& [node, links] : incident) {
        if (interior(node)) continue;
        for (const auto lane : links) {
            if (!assigned[lane]) append_chain(node, lane);
        }
    }
    // У кольца без ответвлений нет выделенного входа.
    for (std::size_t i = 0; i < graph.lanes.size(); ++i) {
        if (!assigned[i]) append_chain(graph.lanes[i].from, i);
    }
}

} // namespace

void build_topology(TransportNetwork& graph, const std::vector<SectionDefinition>& sections,
                    NetworkIssues& issues) {
    build_passages(graph, issues);
    if (!issues.empty()) return;
    mark_components(graph);
    build_transitions(graph, issues);
    std::vector<bool> assigned(graph.lanes.size());
    add_manual_sections(graph, sections, assigned, issues);
    if (issues.empty()) add_automatic_sections(graph, assigned);
}

} // namespace traffic_planning_core::network
