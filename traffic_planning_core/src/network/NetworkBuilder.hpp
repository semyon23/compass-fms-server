#pragma once

#include "traffic_planning_core/model/TransportNetwork.hpp"

#include <expected>

namespace traffic_planning_core::network {

std::expected<TransportNetwork, NetworkIssues> build(NetworkDefinition definition);

bool valid_zone(const Zone& zone);

void apply_static_zones(TransportNetwork& graph);

std::vector<Point> canonical_shape(const TransportNetwork& graph, const Edge& edge);

void build_passages(TransportNetwork& graph, NetworkIssues& issues);

void build_topology(TransportNetwork& graph, const std::vector<SectionDefinition>& sections,
                    NetworkIssues& issues);

} // namespace traffic_planning_core::network
