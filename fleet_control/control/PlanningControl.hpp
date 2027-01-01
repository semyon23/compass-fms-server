#pragma once

#include "api/RouteApi.hpp"
#include "assignment/ServiceStatus.hpp"
#include "services/PlanningRpc.hpp"

#include <boost/asio/steady_timer.hpp>
#include <map>
#include <memory>

class AlarmEngine;
class AvailabilityTracker;
class MapStore;
class MissionStore;

namespace fleet_control::planning {

class PlanningFleet;
class PlanningMaps;
class MapSession;

struct ControlInputs {
    asio::io_context& io;
    Services& services;
    runtime::PlanningRuntime& runtime;
    PlanningMaps& maps;
    PlanningFleet& fleet;
    MapStore& documents;
    MissionStore& missions;
    AvailabilityTracker& availability;
    AlarmEngine& alarms;
    const compass_config::ControlSettings& config;
    runtime::Clock clock;
    std::string trace_missions;
    [[nodiscard]] bool tracing(const std::string& mission) const {
        return !trace_missions.empty() &&
            ("," + trace_missions + ",").find("," + mission + ",") != std::string::npos;
    }
};

// Один поток событий Control. Сетевые операции не удерживают ссылку на изменяемую карту.
class PlanningControl {
public:
    explicit PlanningControl(ControlInputs inputs);
    void start();
    void reconfigure();
    [[nodiscard]] service::Board service_status(const std::string& map, snapshots::ClockSample now) const;
    void stop();
    asio::awaitable<grpc::Status> cancel(std::string mission);
    [[nodiscard]] RouteApi::Assessment assess(const std::string& mission, const std::string& robot) const;

private:
    void prepared(const std::string& id);
    void disconnected();
    void refresh();
    void schedule();
    void update(const std::string& instance, const fms::dispatch::v1::MissionStatusUpdate& event);
    asio::awaitable<void> watch();
    asio::awaitable<void> monitor();

    ControlInputs inputs_;
    asio::steady_timer retry_;
    asio::steady_timer timer_;
    std::unique_ptr<dispatch::MissionStream> stream_;
    std::map<std::string, std::shared_ptr<MapSession>> sessions_;
    std::string instance_;
    bool stopped_{};
    bool queued_{};
};

} // namespace fleet_control::planning
