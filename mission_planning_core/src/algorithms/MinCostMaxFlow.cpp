#include "MinCostMaxFlow.hpp"

#include <algorithm>
#include <cassert>
#include <limits>
#include <optional>
#include <utility>

namespace mission_planning_core::algorithms {
namespace {

using Cost = MinCostMaxFlow::Cost;
using Edge = MinCostMaxFlow::Edge;
using Vertex = MinCostMaxFlow::Vertex;

Edge reverse(Edge edge) { return edge ^ 1U; }

struct Label {
    std::optional<Cost> distance;
    Edge incoming{};
    bool settled{};
};

std::optional<Vertex> closest(const std::vector<Label>& labels) {
    std::optional<Vertex> best;
    for (Vertex v = 0; v < labels.size(); ++v) {
        const auto& label = labels[v];
        if (label.settled || !label.distance) continue;
        if (!best || *label.distance < *labels[*best].distance) best = v;
    }
    return best;
}

} // namespace

MinCostMaxFlow::MinCostMaxFlow(std::size_t vertex_count) : outgoing_(vertex_count), potential_(vertex_count) {}

MinCostMaxFlow::Edge MinCostMaxFlow::add_edge(Vertex from, Vertex to, std::size_t capacity, Cost cost) {
    assert(from < outgoing_.size() && to < outgoing_.size() && cost >= 0);
    const auto id = arcs_.size();
    outgoing_[from].push_back(id);
    outgoing_[to].push_back(reverse(id));
    arcs_.push_back({to, capacity, cost});
    arcs_.push_back({from, 0, -cost});
    return id;
}

std::size_t MinCostMaxFlow::flow(Edge edge) const {
    return arcs_[reverse(edge)].residual;
}

std::vector<MinCostMaxFlow::Edge>
MinCostMaxFlow::shortest_path(Vertex source, Vertex sink, TimeBudget budget) {
    std::vector<Label> labels(outgoing_.size());
    labels[source].distance = 0;
    std::size_t visited = 0;
    while (const auto u = closest(labels)) {
        budget.check();
        labels[*u].settled = true;
        const Cost offset = *labels[*u].distance + potential_[*u];
        for (const auto edge : outgoing_[*u]) {
            budget.check_periodically(visited++);
            const auto& arc = arcs_[edge];
            auto& next = labels[arc.to];
            if (!arc.residual || next.settled) continue;
            Cost distance = offset + arc.cost - potential_[arc.to];
            if (next.distance && *next.distance <= distance) continue;
            next.distance = std::move(distance);
            next.incoming = edge;
        }
    }
    if (!labels[sink].distance) return {};

    // После пересчёта приведённая стоимость доступных дуг остаётся неотрицательной.
    for (Vertex v = 0; v < labels.size(); ++v)
        if (labels[v].distance) potential_[v] += *labels[v].distance;

    std::vector<Edge> path;
    for (Vertex v = sink; v != source; ) {
        const auto edge = labels[v].incoming;
        path.push_back(edge);
        v = arcs_[reverse(edge)].to;
    }
    return path;
}

void MinCostMaxFlow::augment(const std::vector<Edge>& path) {
    std::size_t amount = std::numeric_limits<std::size_t>::max();
    for (const auto edge : path) amount = std::min(amount, arcs_[edge].residual);
    for (const auto edge : path) {
        arcs_[edge].residual -= amount;
        arcs_[reverse(edge)].residual += amount;
    }
}

void MinCostMaxFlow::solve(Vertex source, Vertex sink, TimeBudget budget) {
    assert(source < outgoing_.size() && sink < outgoing_.size() && source != sink);
    // Потенциалы и остаточные ёмкости меняются вместе, без прерывания между ними.
    for (;;) {
        budget.check();
        const auto path = shortest_path(source, sink, budget);
        if (path.empty()) return;
        augment(path);
    }
}

} // namespace mission_planning_core::algorithms
