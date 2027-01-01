#include "planning/runtime/PlanningRuntime.hpp"

#include "MapJob.hpp"
#include "ScheduledMap.hpp"

#include <boost/asio/as_tuple.hpp>
#include <boost/asio/awaitable.hpp>
#include <boost/asio/co_spawn.hpp>
#include <boost/asio/experimental/concurrent_channel.hpp>
#include <boost/asio/post.hpp>
#include <boost/asio/thread_pool.hpp>
#include <boost/asio/use_awaitable.hpp>
#include <boost/system/error_code.hpp>

#include <exception>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <variant>

namespace fleet_control::planning::runtime {

traffic_planning_core::BaseHorizon base_horizon(const compass_config::Traffic& traffic) {
    // Контрольный таймер FMS не гарантирует приход State на ребре.
    return {traffic.base_length_m, traffic.base_extension_threshold_m};
}

Search search_options(const compass_config::Traffic& traffic) {
    return {traffic.pbs_max_branches, traffic.route_switch_margin, traffic.max_priority_passes};
}

assignment::Policy assignment_policy(const compass_config::Missions& settings, snapshots::Milliseconds approach_window) {
    return {approach_window, settings.assignment_time_limit,
            settings.protection_after_skips, settings.protection_after_wait};
}

AutomaticPlanning movement_cycle(const compass_config::Control& control, std::string dispatch_instance,
                                  double idle_tolerance_m, std::function<void(MapResult<>)> assessed) {
    const auto& traffic = control.traffic;
    snapshots::SnapshotContext settings{};
    settings.dispatch_instance = std::move(dispatch_instance);
    settings.state_timeout = control.monitoring.state_timeout;
    settings.idle_tolerance_m = idle_tolerance_m;
    settings.start_position_tolerance_m = traffic.start_position_tolerance_m;
    settings.minimum_robot_gap_m = traffic.minimum_robot_gap_m;
    return {std::move(settings), search_options(traffic), std::move(assessed)};
}

namespace {

namespace asio = boost::asio;
using Message = std::variant<Request, WorkerReply, Signal>;
using Inbox = asio::experimental::concurrent_channel<void(boost::system::error_code, Message)>;

struct Channel {
    std::shared_ptr<Inbox> inbox;
    std::unique_ptr<ScheduledMap> automatic;
    metrics::Workload workload{};

    void close() {
        if (automatic) automatic->stop();
        inbox->close();
    }
};

Channel make_channel(asio::io_context& control, snapshots::Milliseconds interval,
                     std::optional<AutomaticPlanning> options) {
    auto inbox = std::make_shared<Inbox>(control, std::numeric_limits<std::size_t>::max());
    if (!options) return {inbox, {}};
    auto notify = [receiver = std::weak_ptr{inbox}](Signal signal) {
        if (auto channel = receiver.lock())
            channel->try_send(boost::system::error_code{}, Message{signal});
    };
    auto automatic = std::make_unique<ScheduledMap>(control, interval, std::move(*options), notify);
    notify(Signal::Check);
    return {inbox, std::move(automatic)};
}

Outcome compute(const MapJob::Compute& calculate) {
    try {
        return calculate();
    } catch (...) {
        return std::current_exception();
    }
}

void submit(asio::thread_pool& pool, const std::shared_ptr<Inbox>& inbox, MapJob::Compute calculate,
            metrics::Clock clock) {
    const auto queued = metrics::read(clock);
    asio::post(pool, [inbox, calculate = std::move(calculate), clock = std::move(clock), queued] {
        const auto started = metrics::read(clock);
        auto outcome = compute(calculate);
        const auto finished = metrics::read(clock);
        WorkerReply result{std::move(outcome), metrics::elapsed(queued, started), metrics::elapsed(started, finished)};
        // Закрытый канал означает, что Control остановлен.
        inbox->try_send(boost::system::error_code{}, Message{std::move(result)});
    });
}

} // namespace

std::size_t worker_count(std::optional<std::uint32_t> planning_threads, unsigned hardware_threads) {
    if (planning_threads == 0) throw std::invalid_argument("planning_threads must be positive or auto");
    if (planning_threads) return *planning_threads;
    return hardware_threads > 1 ? hardware_threads - 1 : 1;
}

struct PlanningRuntime::Impl {
    asio::io_context& control;
    Clock now;
    ReportError report;
    Calculations calculations;
    PlanningRegistry registry;
    std::map<std::string, Channel, std::less<>> channels;
    snapshots::Milliseconds interval;
    asio::thread_pool pool;
    bool stopped{};

    Impl(asio::io_context& io, const compass_config::Traffic& traffic, Clock clock,
         ReportError errors, Calculations operations)
        : control(io), now(std::move(clock)), report(std::move(errors)), calculations(std::move(operations)),
          registry(base_horizon(traffic)),
          interval(traffic.planning_review_interval),
          pool(worker_count(traffic.planning_threads, std::thread::hardware_concurrency())) {
        if (!now || !report || !calculations.assess || !calculations.assign)
            throw std::invalid_argument("Missing planning runtime dependency");
    }

    void handle(MapPlanningContext& map, Channel& channel, MapJob::Finish& pending, Message&& message) {
        auto& automatic = channel.automatic;
        if (auto* reply = std::get_if<WorkerReply>(&message)) {
            try {
                if (automatic) automatic->check(map, now().elapsed);
            } catch (...) {
                // Возвращаем ошибку через то же завершение, чтобы освободить снимок.
                reply->result = std::current_exception();
            }
            std::exchange(pending, {})(map, now, std::move(*reply));
            return;
        }
        if (auto* signal = std::get_if<Signal>(&message)) {
            if (*signal == Signal::Check) {
                automatic->wake();
                return;
            }
            automatic->check(map, now().elapsed);
            if (auto request = automatic->next(map))
                start(map, channel, pending, std::move(*request));
            return;
        }
        auto request = std::get<Request>(std::move(message));
        if (automatic) {
            automatic->update(map, std::get<Update>(std::move(request)));
            return;
        }
        start(map, channel, pending, std::move(request));
    }

    void start(MapPlanningContext& map, Channel& channel,
               MapJob::Finish& pending, Request request) {
        if (pending && !map.running())
            throw std::logic_error("Only the map loop can finish an active calculation");
        auto job = prepare_job(map, std::move(request), now, calculations, channel.workload);
        if (!job) return;
        pending = std::move(job->finish);
        try {
            submit(pool, channel.inbox, std::move(job->calculate), calculations.worker_clock);
        } catch (...) {
            std::exchange(pending, {})(map, now, WorkerReply{std::current_exception()});
        }
    }

    // Во время ожидания корутина не удерживает владельца и пул потоков.
    static asio::awaitable<void> run(std::weak_ptr<Impl> owner, std::string id, std::shared_ptr<Inbox> inbox) {
        MapJob::Finish pending;
        for (;;) {
            auto [error, message] = co_await inbox->async_receive(asio::as_tuple(asio::use_awaitable));
            const auto self = owner.lock();
            if (error || !self || self->stopped) co_return;
            auto current = self->channels.find(id);
            if (current == self->channels.end() || current->second.inbox != inbox) co_return;
            auto& channel = current->second;
            auto& map = *self->registry.find(id);
            try {
                self->handle(map, channel, pending, std::move(message));
            } catch (...) {
                self->report(id, std::current_exception());
            }
            if (self->stopped || !self->channels.contains(id) || self->channels.at(id).inbox != inbox) co_return;
            if (auto& automatic = channel.automatic) {
                automatic->check(map, self->now().elapsed);
                automatic->enqueue(map);
            }
        }
    }
};

PlanningRuntime::PlanningRuntime(asio::io_context& control, const compass_config::Traffic& traffic,
                                 Clock now, ReportError report, Calculations calculations)
    : impl_(std::make_shared<Impl>(control, traffic, std::move(now), std::move(report), std::move(calculations))) {}

PlanningRuntime::~PlanningRuntime() {
    stop();
}

MapResult<> PlanningRuntime::add(traffic_planning_core::PlanningEnvironment environment,
                                  std::optional<AutomaticPlanning> automatic) {
    if (impl_->stopped) throw std::logic_error("Planning runtime stopped");
    const auto id = environment.id.map_id;
    auto added = impl_->registry.add(std::move(environment));
    if (!added) return added;
    return attach(id, std::move(automatic));
}

PlanningRegistry& PlanningRuntime::registry() { return impl_->registry; }

asio::any_io_executor PlanningRuntime::executor() { return impl_->pool.get_executor(); }

void PlanningRuntime::reconfigure(const compass_config::Control& config) {
    if (impl_->stopped) return;
    impl_->interval = config.traffic.planning_review_interval;
    impl_->registry.default_horizon(base_horizon(config.traffic));
    for (auto& [id, channel] : impl_->channels) {
        if (!channel.automatic) continue;
        channel.automatic->reconfigure(config);
        notify(id);
    }
}

void PlanningRuntime::notify(const std::string& id) {
    auto channel = impl_->channels.find(id);
    if (impl_->stopped || channel == impl_->channels.end() || !channel->second.automatic) return;
    channel->second.automatic->request();
    channel->second.inbox->try_send(boost::system::error_code{}, Message{Signal::Check});
}

void PlanningRuntime::detach(const std::string& id) {
    if (auto channel = impl_->channels.extract(id)) channel.mapped().close();
}

MapResult<> PlanningRuntime::attach(const std::string& id, std::optional<AutomaticPlanning> automatic) {
    if (impl_->stopped) throw std::logic_error("Planning runtime stopped");
    if (!impl_->registry.find(id)) return std::unexpected(PlanningFailure{MapFailure::WrongMap});
    if (impl_->channels.contains(id)) return std::unexpected(PlanningFailure{MapFailure::DuplicateMap});
    auto channel = make_channel(impl_->control, impl_->interval, std::move(automatic));
    auto inbox = channel.inbox;
    impl_->channels.emplace(id, std::move(channel));
    asio::co_spawn(impl_->control, Impl::run(impl_, id, inbox),
                   [owner = std::weak_ptr{impl_}, id, inbox](std::exception_ptr error) {
                       const auto self = owner.lock();
                       if (!error || !self || self->stopped) return;
                       auto current = self->channels.find(id);
                       if (current == self->channels.end() || current->second.inbox != inbox) return;
                       current->second.close();
                       self->report(id, error);
                   });
    return {};
}

bool PlanningRuntime::post_state(snapshots::LiveState state, StateReceived received) {
    if (impl_->stopped || !received) return false;
    const auto found = impl_->channels.find(state.facts.map_id);
    if (found == impl_->channels.end() || !found->second.automatic) return false;
    auto update = found->second.automatic->observation(std::move(state), impl_->now(), std::move(received));
    return post(found->first, std::move(update));
}

bool PlanningRuntime::post(std::string_view map_id, Request request) {
    if (impl_->stopped) return false;
    const auto found = impl_->channels.find(map_id);
    if (found == impl_->channels.end()) return false;
    const auto& channel = found->second;
    if (channel.automatic && !std::holds_alternative<Update>(request)) return false;
    return channel.inbox->try_send(boost::system::error_code{}, Message{std::move(request)});
}

std::vector<movement::Route> PlanningRuntime::routes(std::string_view map_id) const {
    std::vector<movement::Route> routes;
    if (impl_->stopped) return routes;
    for (const auto& [id, channel] : impl_->channels) {
        if (!map_id.empty() && id != map_id) continue;
        const auto* map = impl_->registry.find(id);
        if (!map) continue;
        auto status = map->movement_status();
        for (auto& route : status.routes) routes.push_back(std::move(route));
    }
    return routes;
}

std::optional<metrics::PlanningMetrics> PlanningRuntime::measurements(std::string_view map_id) const {
    const auto found = impl_->channels.find(map_id);
    if (found == impl_->channels.end()) return {};
    return metrics::PlanningMetrics{impl_->registry.find(map_id)->observation_metrics(), found->second.workload};
}

void PlanningRuntime::stop() {
    if (impl_->stopped) return;
    impl_->stopped = true;
    for (auto& [id, channel] : impl_->channels) channel.close();
    impl_->pool.stop();
}

} // namespace fleet_control::planning::runtime
