#include "control/PlanningControl.hpp"

#include "control/MapSession.hpp"
#include "alarms/AlarmEngine.hpp"
#include "fleet/AvailabilityTracker.hpp"
#include "fleet/PlanningFleet.hpp"
#include "maps/MapStore.hpp"

#include <boost/asio/as_tuple.hpp>
#include <boost/asio/co_spawn.hpp>
#include <boost/asio/post.hpp>
#include <spdlog/spdlog.h>

#include <algorithm>
#include <chrono>
#include <vector>
#include <utility>

namespace fleet_control::planning {

PlanningControl::PlanningControl(ControlInputs inputs) : inputs_(inputs), retry_(inputs.io), timer_(inputs.io) {}

void PlanningControl::start() {
    inputs_.maps.on_prepared = [this](const auto& id) { prepared(id); };
    inputs_.maps.on_removed = [this](const auto& id) {
        inputs_.alarms.remove_map(id);
        inputs_.runtime.detach(id);
        sessions_.erase(id);
    };
    inputs_.documents.can_edit = [this](const auto& id) {
        const auto it = sessions_.find(id);
        if (it != sessions_.end()) return it->second->editable();
        return inputs_.documents.loaded() && inputs_.missions.loaded() && inputs_.fleet.roster(id).empty();
    };
    inputs_.documents.removal_blockers = [this](const std::string& id) {
        std::vector<std::string> ids = inputs_.fleet.roster(id);
        for (const auto* job : inputs_.missions.active())
            if (job->map_id == id) ids.push_back(job->id);
        if (const auto* map = inputs_.maps.context(id)) {
            for (const auto& entry : map->state().reservations.robots) ids.push_back(entry.first);
            for (const auto& robot : map->state().unreconciled) ids.push_back(robot);
        }
        std::ranges::sort(ids);
        ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
        return ids;
    };
    inputs_.fleet.on_departure = [this](const std::string& map, const std::string& robot) {
        const auto session = sessions_.find(map);
        if (session != sessions_.end()) session->second->departed(robot);
    };
    inputs_.missions.registration = [this](const std::string& robot) {
        return inputs_.availability.registration(robot);
    };
    inputs_.missions.map_identity = [this](const std::string& map) {
        const auto app = inputs_.documents.application(map);
        return MissionStore::MapIdentity{inputs_.documents.instance(map), app.active ? app.active->id.map_version : 0};
    };
    inputs_.missions.can_assign = [this](const std::string& robot, const std::string& map) {
        return inputs_.availability.permits_motion(robot, map);
    };
    inputs_.missions.map_writable = [this](const std::string& map) {
        return !stopped_ && !inputs_.documents.editing(map) && !inputs_.documents.uncertain(map);
    };
    inputs_.missions.on_assignment_change = [this](const std::string& id) {
        asio::post(inputs_.io, [this, id] {
            auto it = sessions_.find(id);
            if (!stopped_ && it != sessions_.end()) it->second->synchronize();
        });
    };
    inputs_.fleet.submit = [this](snapshots::LiveState state, PlanningFleet::Applied done) {
        return inputs_.runtime.post_state(std::move(state), std::move(done));
    };
    inputs_.fleet.on_sample = [this](MapPlanningContext& map, const snapshots::LiveState& sample) {
        const auto it = sessions_.find(sample.facts.map_id);
        if (it != sessions_.end()) it->second->sample(map, sample);
    };
    inputs_.fleet.on_profile = [this](const auto& id) {
        auto& fleet = inputs_.availability;
        fleet.recompute(id);
        if (const auto* status = fleet.live_status(id, fleet.traffic_instance())) inputs_.alarms.on_robot(id, status);
    };
    inputs_.availability.on_traffic_epoch = [this] {
        if (!inputs_.availability.assessment_fleet_ready() || inputs_.availability.traffic_instance() != instance_)
            for (auto& [id, session] : sessions_) session->disconnect();
        schedule();
    };
    inputs_.availability.on_link_loss = [this](const auto& map, const auto& robot) {
        auto it = sessions_.find(map);
        if (it != sessions_.end()) it->second->lost(robot);
    };
    const auto done = [this](std::exception_ptr error) {
        if (!error || stopped_) return;
        disconnected();
        spdlog::error("[planning] control loop failed, dispatch suspended");
    };
    asio::co_spawn(inputs_.io, watch(), done);
    asio::co_spawn(inputs_.io, monitor(), done);
}

void PlanningControl::prepared(const std::string& id) {
    if (stopped_) return;
    auto it = sessions_.find(id);
    if (it == sessions_.end()) {
        auto session = std::make_shared<MapSession>(inputs_, id);
        session->attach();
        sessions_.emplace(id, std::move(session));
    } else {
        it->second->synchronize();
    }
    schedule();
}

void PlanningControl::reconfigure() {
    if (stopped_) return;
    inputs_.runtime.reconfigure(inputs_.config.service);
    for (auto& [id, session] : sessions_) session->reconfigure();
    timer_.cancel();
    schedule();
}

void PlanningControl::schedule() {
    if (queued_ || stopped_) return;
    queued_ = true;
    asio::post(inputs_.io, [this] {
        queued_ = false;
        if (!stopped_) refresh();
    });
}

service::Board PlanningControl::service_status(const std::string& map, snapshots::ClockSample now) const {
    const auto session = sessions_.find(map);
    if (stopped_ || session == sessions_.end()) return {};
    return session->second->service_status(now);
}

void PlanningControl::refresh() {
    for (auto& [id, session] : sessions_) session->refresh(instance_);
}

void PlanningControl::update(const std::string& instance, const fms::dispatch::v1::MissionStatusUpdate& event) {
    if (stopped_) return;
    if (event.has_snapshot()) {
        instance_ = instance;
        schedule();
        return;
    }
    if (instance != instance_ || !event.has_status()) return;
    auto* job = inputs_.missions.find(event.status().mission_id());
    if (!job) return;
    auto it = sessions_.find(job->map_id);
    if (it != sessions_.end()) it->second->status(event.status());
}

void PlanningControl::disconnected() {
    instance_.clear();
    for (auto& [id, session] : sessions_) session->disconnect();
}

asio::awaitable<void> PlanningControl::watch() {
    while (!stopped_) {
        stream_ = std::make_unique<dispatch::MissionStream>(inputs_.services.grpc_context);
        const auto result = co_await dispatch::watch_missions(inputs_.services, *stream_,
            [this](const auto& instance, const auto& event) { update(instance, event); });
        stream_.reset();
        if (stopped_) co_return;
        disconnected();
        spdlog::warn("[planning] mission stream closed: {}", result.error_message());
        retry_.expires_after(std::chrono::seconds{1});
        co_await retry_.async_wait(asio::as_tuple(asio::use_awaitable));
    }
}

asio::awaitable<void> PlanningControl::monitor() {
    while (!stopped_) {
        timer_.expires_after(inputs_.config.service.traffic.planning_review_interval);
        co_await timer_.async_wait(asio::as_tuple(asio::use_awaitable));
        if (!stopped_) refresh();
    }
}

void PlanningControl::stop() {
    stopped_ = true;
    if (stream_) stream_->context().TryCancel();
    retry_.cancel();
    timer_.cancel();
    disconnected();
    inputs_.runtime.stop();
    sessions_.clear();
}

asio::awaitable<grpc::Status> PlanningControl::cancel(std::string mission) {
    auto* job = inputs_.missions.find(mission);
    if (!job || job->finished()) co_return grpc::Status{grpc::StatusCode::NOT_FOUND, "no active mission"};
    const auto it = sessions_.find(job->map_id);
    if (stopped_ || it == sessions_.end())
        co_return grpc::Status{grpc::StatusCode::UNAVAILABLE, "map unavailable"};
    it->second->cancel(*job);
    co_return grpc::Status::OK;
}

RouteApi::Assessment PlanningControl::assess(const std::string& mission, const std::string& robot) const {
    const auto* job = inputs_.missions.find(mission);
    if (job) {
        const auto it = sessions_.find(job->map_id);
        if (it != sessions_.end()) return it->second->assess(*job, robot);
    }
    return {false, "no active mission on a prepared map", {}, 0, "MISSION_UNAVAILABLE"};
}

} // namespace fleet_control::planning
