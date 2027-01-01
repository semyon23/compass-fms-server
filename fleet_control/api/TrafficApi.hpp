#pragma once

#include "fleet/PlanningFleet.hpp"
#include "assignment/ServiceStatus.hpp"
#include <functional>
#include "http_server.hpp"
#include "maps/MapStore.hpp"

class MissionStore;

namespace fleet_control::planning::api {

class TrafficApi {
public:
    using ReadServices = std::function<service::Board(const std::string&, snapshots::ClockSample)>;
    TrafficApi(MapStore& maps, PlanningMaps& planning, PlanningFleet& fleet, const MissionStore& missions,
               ReadServices services, PlanningFleet::Clock now,
               snapshots::Milliseconds timeout, ApiRouter& router);

    const std::string& instance() const { return instance_; }

private:
    enum class View { Traffic, Metrics };
    asio::awaitable<HttpResponse> read(const HttpRequest& request, View view);

    MapStore& maps_;
    PlanningMaps& planning_;
    PlanningFleet& fleet_;
    const MissionStore& missions_;
    ReadServices services_;
    PlanningFleet::Clock now_;
    snapshots::Milliseconds timeout_;
    std::string instance_;
    std::uint64_t revision_{};
};

} // namespace fleet_control::planning::api
