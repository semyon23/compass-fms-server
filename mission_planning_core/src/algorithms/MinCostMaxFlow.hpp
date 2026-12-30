#pragma once

#include <boost/multiprecision/cpp_int.hpp>

#include <cstddef>
#include <vector>

namespace mission_planning_core::algorithms {

// Прямые дуги имеют неотрицательную стоимость. Обратные позволяют изменить уже проложенный поток.
class MinCostMaxFlow {
public:
    using Cost = boost::multiprecision::cpp_int;
    using Vertex = std::size_t;
    using Edge = std::size_t;

    explicit MinCostMaxFlow(std::size_t vertex_count);

    Edge add_edge(Vertex from, Vertex to, std::size_t capacity, Cost cost);
    void solve(Vertex source, Vertex sink);
    [[nodiscard]] std::size_t flow(Edge edge) const;

private:
    struct Arc {
        Vertex to;
        std::size_t residual;
        Cost cost;
    };

    [[nodiscard]] std::vector<Edge>
    shortest_path(Vertex source, Vertex sink, std::vector<Cost>& potential) const;
    void augment(const std::vector<Edge>& path);

    std::vector<Arc> arcs_;
    std::vector<std::vector<Edge>> outgoing_;
};

} // namespace mission_planning_core::algorithms
