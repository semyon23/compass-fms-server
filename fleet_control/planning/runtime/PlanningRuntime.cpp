#include "planning/runtime/PlanningRuntime.hpp"

#include "MapJob.hpp"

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
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <variant>

namespace fleet_control::planning::runtime {
namespace {

namespace asio = boost::asio;
using Message = std::variant<Request, Outcome>;
using Inbox = asio::experimental::concurrent_channel<void(boost::system::error_code, Message)>;

Outcome compute(const MapJob::Compute& calculate) {
    try {
        return calculate();
    } catch (...) {
        return std::current_exception();
    }
}

void submit(asio::thread_pool& pool, const std::shared_ptr<Inbox>& inbox, MapJob::Compute calculate) {
    asio::post(pool, [inbox, calculate = std::move(calculate)] {
        auto result = compute(calculate);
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
    std::map<std::string, std::shared_ptr<Inbox>, std::less<>> inboxes;
    asio::thread_pool pool;
    bool stopped{};

    Impl(asio::io_context& io, std::size_t threads, Clock clock, ReportError errors, Calculations operations)
        : control(io), now(std::move(clock)), report(std::move(errors)), calculations(std::move(operations)),
          pool(threads) {
        if (!now || !report || !calculations.assess || !calculations.assign)
            throw std::invalid_argument("Missing planning runtime dependency");
    }

    void handle(MapPlanningContext& map, const std::shared_ptr<Inbox>& inbox,
                MapJob::Finish& pending, Message&& message) {
        if (auto* result = std::get_if<Outcome>(&message)) {
            std::exchange(pending, {})(map, now, std::move(*result));
            return;
        }
        auto request = std::get<Request>(std::move(message));
        if (pending && !map.running())
            throw std::logic_error("Only the map loop can finish an active calculation");
        auto job = prepare_job(map, std::move(request), now, calculations);
        if (!job) return;
        pending = std::move(job->finish);
        try {
            submit(pool, inbox, std::move(job->calculate));
        } catch (...) {
            std::exchange(pending, {})(map, now, std::current_exception());
        }
    }

    // Во время ожидания корутина не удерживает владельца и пул потоков.
    static asio::awaitable<void> run(std::weak_ptr<Impl> owner, std::string id, std::shared_ptr<Inbox> inbox) {
        MapJob::Finish pending;
        for (;;) {
            auto [error, message] = co_await inbox->async_receive(asio::as_tuple(asio::use_awaitable));
            const auto self = owner.lock();
            if (error || !self || self->stopped) co_return;
            try {
                self->handle(*self->registry.find(id), inbox, pending, std::move(message));
            } catch (...) {
                self->report(id, std::current_exception());
            }
        }
    }
};

PlanningRuntime::PlanningRuntime(asio::io_context& control, const compass_config::Traffic& traffic,
                                 Clock now, ReportError report, Calculations calculations)
    : impl_(std::make_shared<Impl>(control, worker_count(traffic.planning_threads, std::thread::hardware_concurrency()),
                                  std::move(now), std::move(report), std::move(calculations))) {}

PlanningRuntime::~PlanningRuntime() {
    stop();
}

MapResult<> PlanningRuntime::add(traffic_planning_core::PlanningEnvironment environment) {
    if (impl_->stopped) throw std::logic_error("Planning runtime stopped");
    const auto id = environment.id.map_id;
    auto added = impl_->registry.add(std::move(environment));
    if (!added) return added;
    auto inbox = std::make_shared<Inbox>(impl_->control, std::numeric_limits<std::size_t>::max());
    impl_->inboxes.emplace(id, inbox);
    asio::co_spawn(impl_->control, Impl::run(impl_, id, inbox),
                   [owner = std::weak_ptr{impl_}, id](std::exception_ptr error) {
                       const auto self = owner.lock();
                       if (!error || !self || self->stopped) return;
                       self->inboxes.at(id)->close();
                       self->report(id, error);
                   });
    return {};
}

bool PlanningRuntime::post(std::string_view map_id, Request request) {
    if (impl_->stopped) return false;
    const auto found = impl_->inboxes.find(map_id);
    return found != impl_->inboxes.end() &&
           found->second->try_send(boost::system::error_code{}, Message{std::move(request)});
}

void PlanningRuntime::stop() {
    if (impl_->stopped) return;
    impl_->stopped = true;
    for (auto& [id, inbox] : impl_->inboxes) inbox->close();
    impl_->pool.stop();
}

} // namespace fleet_control::planning::runtime
