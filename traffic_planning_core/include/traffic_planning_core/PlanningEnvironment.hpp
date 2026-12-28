#pragma once

#include "traffic_planning_core/model/PlanningIds.hpp"
#include "traffic_planning_core/model/Geometry.hpp"
#include "traffic_planning_core/model/TransportNetwork.hpp"

#include <utility>

namespace traffic_planning_core {

using GeometryProfiles = std::map<std::string, GeometryProfile, std::less<>>;

class PlanningEnvironment {
public:
    const EnvironmentId id;
    [[nodiscard]] const TransportNetwork& network() const & { return network_; }
    const TransportNetwork& network() const && = delete;
    [[nodiscard]] const GeometryProfiles& profiles() const & { return profiles_; }
    const GeometryProfiles& profiles() const && = delete;

private:
    friend class TrafficPlanner;
    explicit PlanningEnvironment(EnvironmentId key, TransportNetwork network = {}, GeometryProfiles profiles = {})
        : id(std::move(key)), network_(std::move(network)), profiles_(std::move(profiles)) {}

    TransportNetwork network_;
    GeometryProfiles profiles_;
};

} // namespace traffic_planning_core
