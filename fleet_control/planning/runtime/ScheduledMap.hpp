#pragma once

#include "planning/ReviewSchedule.hpp"
#include "planning/runtime/PlanningRuntime.hpp"

#include <boost/asio/io_context.hpp>
#include <boost/asio/steady_timer.hpp>

#include <functional>
#include <optional>

namespace fleet_control::planning::runtime {

enum class Signal { Check, Start };

class ScheduledMap {
public:
    using Time = snapshots::Milliseconds;
    using Notify = std::function<void(Signal)>;

    ScheduledMap(boost::asio::io_context& control, Time interval, AutomaticPlanning options, Notify notify);

    [[nodiscard]] Update observation(snapshots::LiveState state, snapshots::ClockSample arrival,
                                     StateReceived received) const;
    void update(MapPlanningContext& map, Update apply);
    void check(MapPlanningContext& map, Time now);
    void reconfigure(const compass_config::Control& config);
    void request() { schedule_.request(); }
    void wake();
    void enqueue(MapPlanningContext& map);
    [[nodiscard]] std::optional<Request> next(MapPlanningContext& map);
    void stop();

private:
    AutomaticPlanning options_;
    ReviewSchedule schedule_;
    Notify notify_;
    boost::asio::steady_timer timer_;
    std::optional<Time> armed_;
    std::optional<traffic_planning_core::BaseHorizon> next_horizon_;

    void arm(Time now, std::optional<Time> deadline);
};

} // namespace fleet_control::planning::runtime
