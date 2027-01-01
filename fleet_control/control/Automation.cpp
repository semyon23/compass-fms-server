#include "control/MapSession.hpp"

#include "fleet/AvailabilityTracker.hpp"
#include "maps/MapStore.hpp"

#include <boost/asio/co_spawn.hpp>
#include <boost/asio/post.hpp>
#include <spdlog/spdlog.h>

#include <utility>

namespace fleet_control::planning {
namespace {
namespace wire = fms::dispatch::v1;

asio::awaitable<grpc::Status> send_stop(Services& services, wire::StopChargingRequest request) {
    wire::StopChargingResponse response;
    co_return co_await services.call<&wire::FleetDispatch::Stub::PrepareAsyncStopCharging>(
        *services.dispatch, request, response);
}

std::optional<service::Result> calculate(service::Search& search, assignment::Policy policy) {
    try {
        auto result = search.run(policy);
        if (result) return std::move(*result);
    } catch (const std::exception& error) {
        spdlog::error("[automation] {}", error.what());
    }
    return {};
}
} // namespace

service::Board MapSession::service_status(snapshots::ClockSample now) const {
    if (instance_.empty() || !inputs_.missions.loaded()) return {};
    return schedule_->status(context(), inputs_.missions.catalog(), now);
}

void MapSession::stop_charging(const service::StopCharging& stop) {
    const auto* seen = context().observation(stop.robot);
    if (!seen || seen->state.stamp.session != stop.session || seen->sequence != stop.observation ||
        !inputs_.availability.live_status(stop.robot, instance_) ||
        !inputs_.availability.permits_motion(stop.robot, id_)) {
        schedule_->stop_result(stop, service::StopOutcome::Rejected);
        return;
    }
    wire::StopChargingRequest request;
    request.set_robot_id(stop.robot);
    request.set_registration_id(inputs_.availability.live_status(stop.robot, instance_)->registration_id());
    request.set_mission_id(stop.mission);
    request.set_map_id(id_);
    request.set_node_id(seen->state.facts.node_id);
    request.set_expected_instance_id(stop.session.dispatch_instance);
    request.set_observation_epoch(stop.session.observation_epoch);
    request.set_header_id(seen->state.stamp.header_id);
    asio::co_spawn(inputs_.io, send_stop(inputs_.services, std::move(request)),
        [owner = std::weak_ptr{schedule_}, stop](std::exception_ptr error, grpc::Status status) {
            using enum service::StopOutcome;
            auto outcome = Unknown;
            if (!error && status.ok()) outcome = Sent;
            else if (!error && status.error_code() == grpc::StatusCode::FAILED_PRECONDITION) outcome = Rejected;
            if (const auto schedule = owner.lock()) schedule->stop_result(stop, outcome);
            if (outcome != Sent) spdlog::warn("[charging] stop unconfirmed for {}", stop.robot);
        });
}

void MapSession::automation() {
    const auto& config = inputs_.config.service.automation;
    const bool enabled = config.auto_parking || config.clear_path || config.auto_charging;
    if (!inputs_.missions.loaded()) return;
    if (!enabled && !schedule_->has_claims() && inputs_.missions.catalog().services_on(id_).empty()) return;
    auto& map = context();
    if (searching_ || !map.inventory_ready() || !map.inputs_available() || map.running() ||
        map.needs_review() || map.has_replacement() || inputs_.documents.editing(id_)) return;
    const auto* rules = inputs_.maps.stations(map.environment().id);
    if (!rules) return;
    const auto& catalog = inputs_.missions.catalog();
    settings_.clock = inputs_.clock();
    const auto restored = schedule_->restore(map, settings_, catalog);
    if (!restored) return;
    if (*restored) return synchronize();
    for (const auto& stop : schedule_->reconcile(map, catalog, settings_.clock)) stop_charging(stop);
    if (!enabled) return;
    auto search = schedule_->prepare(map, settings_, *rules, catalog);
    if (!search) return;
    if (search->input().needs.empty()) {
        const auto& input = search->input();
        selected(*search, service::Result{input.frame.source, {}, input.waiting});
        return;
    }
    searching_ = true;
    asio::post(inputs_.runtime.executor(),
        [weak = weak_from_this(), executor = inputs_.io.get_executor(), generation = generation_,
         policy = policy_, search = std::move(*search)]() mutable {
            auto result = calculate(search, policy);
            asio::post(executor, [weak, generation, search = std::move(search), result = std::move(result)] {
                const auto self = weak.lock();
                if (!self) return;
                self->searching_ = false;
                if (result && self->generation_ == generation) self->selected(search, *result);
            });
        });
}

void MapSession::selected(const service::Search& search, const service::Result& result) {
    if (instance_.empty() || inputs_.documents.editing(id_)) return;
    auto jobs = schedule_->reserve(context(), inputs_.missions.catalog(), search, result, inputs_.clock());
    if (!jobs || jobs->empty()) return;
    asio::co_spawn(inputs_.io, service::persist(schedule_, inputs_.missions, std::move(*jobs)),
        [map = id_](std::exception_ptr error, std::vector<grpc::Status> replies) {
            if (error) spdlog::error("[automation] persistence failed on {}", map);
            for (const auto& reply : replies)
                if (!reply.ok()) spdlog::warn("[automation] {}: {}", map, reply.error_message());
        });
}

} // namespace fleet_control::planning
