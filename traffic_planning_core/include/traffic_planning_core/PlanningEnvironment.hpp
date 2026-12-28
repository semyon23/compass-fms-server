#pragma once

#include "traffic_planning_core/model/PlanningIds.hpp"
#include "traffic_planning_core/model/TransportNetwork.hpp"

#include <utility>

namespace traffic_planning_core {

class PlanningEnvironment {
public:
    const EnvironmentId id;
    [[nodiscard]] const TransportNetwork& network() const & { return network_; }
    const TransportNetwork& network() const && = delete;

private:
    friend class TrafficPlanner;
    explicit PlanningEnvironment(EnvironmentId key, TransportNetwork network = {})
        : id(std::move(key)), network_(std::move(network)) {}

    TransportNetwork network_;
};

} // namespace traffic_planning_core
