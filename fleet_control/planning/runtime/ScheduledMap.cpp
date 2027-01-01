#include "ScheduledMap.hpp"

#include <boost/system/error_code.hpp>

#include <algorithm>
#include <chrono>
#include <expected>
#include <stdexcept>
#include <utility>

namespace fleet_control::planning::runtime {

ScheduledMap::ScheduledMap(boost::asio::io_context& control, Time interval,
                           AutomaticPlanning options, Notify notify)
    : options_(std::move(options)), schedule_(interval, options_.settings.state_timeout),
      notify_(std::move(notify)), timer_(control) {
    const auto& missions = options_.missions;
    const auto& commands = options_.commands;
    if (!options_.assessed || (missions && (!missions->select || !missions->complete)) ||
        (commands && (!commands->select || !commands->complete)))
        throw std::invalid_argument("Missing automatic planning callbacks");
}

Update ScheduledMap::observation(snapshots::LiveState state, snapshots::ClockSample arrival,
                                 StateReceived received) const {
    return [state = std::move(state), arrival, timeout = options_.settings.state_timeout,
            received = std::move(received)](MapPlanningContext& map) mutable {
        const auto id = state.robot.motion.robot_id;
        const auto change = map.observe(std::move(state), arrival, timeout);
        received(map, id, change);
    };
}

void ScheduledMap::update(MapPlanningContext& map, Update apply) {
    const auto before = map.input_revision();
    try {
        apply(map);
    } catch (...) {
        if (before != map.input_revision()) schedule_.request();
        throw;
    }
    if (before != map.input_revision()) schedule_.request();
}

void ScheduledMap::reconfigure(const compass_config::Control& config) {
    options_.search = search_options(config.traffic);
    if (auto& missions = options_.missions)
        missions->policy = assignment_policy(config.missions, missions->policy.waiting_allowance);
    next_horizon_ = base_horizon(config.traffic);
    schedule_.change_interval(config.traffic.planning_review_interval);
}

void ScheduledMap::check(MapPlanningContext& map, Time now) {
    if (next_horizon_ && !map.running()) {
        map.change_planning_policy(*next_horizon_);
        next_horizon_.reset();
        schedule_.request();
    }
    arm(now, schedule_.check(map, now));
}

void ScheduledMap::wake() {
    armed_.reset();
}

void ScheduledMap::arm(Time now, std::optional<Time> deadline) {
    if (armed_ == deadline) return;
    if (!deadline) {
        stop();
        return;
    }

    // Переводим разность монотонных отметок Control в ожидание Asio.
    using Steady = std::chrono::steady_clock;
    const auto limit = std::chrono::duration_cast<Time>((Steady::time_point::max() - Steady::now()) / 2);
    timer_.expires_after(std::min(*deadline - now, limit));
    timer_.async_wait([notify = notify_](boost::system::error_code error) {
        if (!error) notify(Signal::Check);
    });
    armed_ = deadline;
}

void ScheduledMap::enqueue(MapPlanningContext& map) {
    // Маркер в хвосте канала даёт владельцу применить уже поступившие обновления.
    if (schedule_.enqueue_if_ready(map)) notify_(Signal::Start);
}

std::optional<Request> ScheduledMap::next(MapPlanningContext& map) {
    const auto step = schedule_.take(map);
    if (!step) return {};
    if (!map.dispatch_instance().empty()) options_.settings.dispatch_instance = map.dispatch_instance();
    if (*step == PlanningStep::Assign) {
        if (!options_.missions) return {};
        const auto& missions = *options_.missions;
        return Assign{options_.settings, missions.policy, missions.select,
                      [this](MapResult<assignment::Applied> result) {
                          if (result && !result->bindings.empty()) schedule_.request();
                          options_.missions->complete(std::move(result));
                      }};
    }

    auto commands = options_.commands;
    if (commands) {
        commands->complete = [this](MapResult<dispatch::Tickets> result) {
            // Следующий проход учитывает установленную защиту, даже пока Dispatch не ответил.
            if (result && !result->empty()) schedule_.request();
            options_.commands->complete(std::move(result));
        };
    }
    if (*step == PlanningStep::Assess && map.needs_validation()) {
        // Полный проход нужен и при исключении в рабочем потоке до вызова обработчика.
        schedule_.request();
        return Assess{options_.settings, options_.search, [this, &map](MapResult<> result) {
            if (!options_.validated) return;
            if (result) options_.validated(map.validated_movements());
            else options_.validated(std::unexpected(result.error()));
        }, Target::Validation, std::move(commands)};
    }
    const auto target = *step == PlanningStep::Replace ? Target::Replacement : Target::Active;
    return Assess{options_.settings, options_.search, [this, &map, target](MapResult<> result) {
        if (result && target == Target::Active && options_.published) {
            const auto status = map.movement_status();
            if (status.source) options_.published(status);
        }
        if (result && (map.needs_review() || (options_.missions && map.needs_assignment()))) schedule_.request();
        options_.assessed(std::move(result));
    }, target, std::move(commands)};
}

void ScheduledMap::stop() {
    armed_.reset();
    timer_.cancel();
}

} // namespace fleet_control::planning::runtime
