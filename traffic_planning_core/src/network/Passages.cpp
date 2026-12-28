#include "NetworkBuilder.hpp"

#include <algorithm>
#include <utility>

namespace traffic_planning_core::network {
namespace {

using Endpoints = std::pair<std::string, std::string>;

Endpoints endpoints(const Edge& edge) {
    return std::minmax(edge.from, edge.to);
}

class PassageIndex {
public:
    explicit PassageIndex(TransportNetwork& graph) : graph_(graph) {}

    void add_explicit(NetworkEdge& record, NetworkIssues& issues) {
        const auto& edge = record.edge;
        const auto& id = *edge.passage_id;
        const auto existing = named_.find(id);
        if (existing == named_.end()) {
            named_.emplace(id, create(record));
            return;
        }
        const auto index = existing->second;
        const auto& lane = graph_.lanes[index];
        if (endpoints(edge) != Endpoints{lane.from, lane.to} ||
            shapes_[index] != canonical_shape(graph_, edge)) {
            issues.push_back({NetworkError::IncompatiblePassage, edge.id, id});
            return;
        }
        attach(record, index);
    }

    void add_automatic(NetworkEdge& record, NetworkIssues& issues) {
        const auto& edge = record.edge;
        const auto shape = canonical_shape(graph_, edge);
        std::optional<std::size_t> match;
        for (const auto index : candidates_[endpoints(edge)]) {
            if (shapes_[index] != shape) continue;
            if (match) {
                issues.push_back({NetworkError::IncompatiblePassage, edge.id});
                return;
            }
            match = index;
        }
        if (match) attach(record, *match);
        else create(record);
    }

private:
    std::size_t create(NetworkEdge& record) {
        const auto index = graph_.lanes.size();
        const auto key = endpoints(record.edge);
        graph_.lanes.push_back({key.first, key.second, {}, record.length_m});
        candidates_[key].push_back(index);
        shapes_.push_back(canonical_shape(graph_, record.edge));
        attach(record, index);
        return index;
    }

    void attach(NetworkEdge& record, std::size_t index) {
        auto& lane = graph_.lanes[index];
        lane.edges.push_back(record.edge.id);
        record.lane = index;
        record.along_lane = record.edge.from == lane.from;
    }

    TransportNetwork& graph_;
    std::map<std::string, std::size_t> named_;
    std::map<Endpoints, std::vector<std::size_t>> candidates_;
    std::vector<std::vector<Point>> shapes_;
};

} // namespace

void build_passages(TransportNetwork& graph, NetworkIssues& issues) {
    PassageIndex index(graph);
    // Сначала явные связи редактора. Результат не зависит от порядка рёбер на входе.
    for (auto& [id, record] : graph.edges) {
        if (record.edge.passage_id) index.add_explicit(record, issues);
    }
    for (auto& [id, record] : graph.edges) {
        if (!record.edge.passage_id) index.add_automatic(record, issues);
    }
}

} // namespace traffic_planning_core::network
