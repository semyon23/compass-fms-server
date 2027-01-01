#include "../include/FleetRegistry.hpp"
#include <cmath>
#include "spdlog/spdlog.h"
#include "../include/VdaTopics.hpp"
#include <google/protobuf/util/time_util.h>
#include <boost/uuid/random_generator.hpp>
#include <boost/uuid/uuid_io.hpp>
#include <boost/asio/as_tuple.hpp>
#include <boost/asio/use_awaitable.hpp>


FleetRegistry::FleetRegistry(asio::io_context& io_context, Outbox& outbox, RobotStatusHub& status_hub, MissionStatusHub& mission_hub,
                  DatabaseWriter& database, SessionTiming timing)
    : recovery_(boost::uuids::to_string(boost::uuids::random_generator()())),
      io_context_(io_context), outbox_(outbox), status_hub_(status_hub), mission_hub_(mission_hub), database_(database), timing_(timing) {}

AddResult FleetRegistry::add(const std::string& robot_id, const std::string& manufacturer,
                             const std::string& serial_number, const std::string& registration) {
    if (RobotSession* existing = find(robot_id)) {
        if (existing->status().registration_id() == registration &&
            existing->manufacturer() == manufacturer && existing->serial_number() == serial_number) {
            return AddResult::AlreadyExists;
        }
        return AddResult::Conflict;
    }
    if (find_by_vda(manufacturer, serial_number)) {
        return AddResult::Conflict;
    }
    auto session = std::make_shared<RobotSession>(io_context_, outbox_, status_hub_, mission_hub_, database_, timing_, robot_id, manufacturer, serial_number, registration);
    sessions_[robot_id] = session;
    session->start();
    spdlog::info("[registry] robot {} added, total {}", robot_id, sessions_.size());
    return AddResult::Added;
}

asio::awaitable<void> FleetRegistry::restore(StartupInventory inventory) {
    for (const auto& record : inventory.snapshot.robots()) {
        if (stopping_) co_return;

        const auto& s = record.spec();
        auto session = std::make_shared<RobotSession>(
            io_context_, outbox_, status_hub_, mission_hub_, database_, timing_,
            s.robot_id(), s.manufacturer(), s.serial_number(), s.registration_id());

        sessions_.emplace(s.robot_id(), session);

        std::string mission;
        auto it = inventory.occupied.find(s.robot_id());
        if (it != inventory.occupied.end()) mission = it->second;

        co_await session->start_restored(record, std::move(mission));
    }

    if (!stopping_) {
        inventory_.emplace(std::move(inventory));
        start_probes();
    }
}


void FleetRegistry::start_probes() {
    const auto& inv = *inventory_;
    using Execution = RecoveryProbe::Execution;

    std::map<std::string, const Execution*> heads, grants;
    for (const auto& e : inv.snapshot.active_missions()) {
        heads.emplace(e.mission().robot_id(), &e);
    }
    for (const auto& e : inv.snapshot.last_grants()) {
        grants.emplace(e.mission().mission_id(), &e);
    }

    for (const auto& record : inv.snapshot.robots()) {
        const auto& spec = record.spec();
        const auto& id = spec.robot_id();
        if (inv.deleting.contains(id)) continue;

        auto& p = probes_[id];
        p.robot = &spec;

        const auto it = heads.find(id);
        if (inv.consistent && it != heads.end()) {
            const auto& e = *it->second;
            for (const auto& n : e.mission().nodes()) {
                if (n.id() != e.status().current_node_id() || !n.has_move() ||
                    e.status().state() != fms::v1::MISSION_STATE_RUNNING) {
                    continue;
                }
                if (auto g = grants.find(e.mission().mission_id()); g != grants.end()) {
                    p.head = &e;
                    p.grant = g->second;
                }
            }
        }

        find(id)->observe_recovery([this, id](const auto* state) {
            return observe(id, state);
        });
        queue_.add(id, ProbeQueue::Clock::now());
    }

    pump_probes();
}

void FleetRegistry::pump_probes() {
    if (stopping_ || timer_armed_) return;

    const auto now = ProbeQueue::Clock::now();
    for (const auto& id : queue_.take(now)) {
        auto& p = probes_.at(id);
        p.token = "recovery-" + boost::uuids::to_string(boost::uuids::random_generator()());
        if (!find(id)->request_probe(p.token)) queue_.retry(id, now);
    }

    if (queue_.empty()) return;
    timer_armed_ = true;
    probe_timer_.expires_after(std::chrono::milliseconds(200));
    probe_timer_.async_wait([this](boost::system::error_code ec) {
        timer_armed_ = false;
        if (!ec) pump_probes();
    });
}

bool FleetRegistry::observe(const std::string& id, const vda5050::State* state) {
    using D = move_recovery::Decision;
    auto& p = probes_.at(id);
    const auto now = ProbeQueue::Clock::now();

    if (p.decision && p.decision->decision == D::Conflict) return false;

    auto retry = [&] {
        p.reset();
        queue_.retry(id, now);
        pump_probes();
    };

    if (!state) {
        retry();
        return false;
    }

    if (!queue_.live(id, now) || !p.acknowledged(*state)) return false;
    queue_.remove(id);

    if (!p.head) {
        p.unclaimed_motion = !inventory_->occupied.contains(id) &&
            (state->driving || !vda5050::is_idle(*state));
        if (p.unclaimed_motion) {
            recovery_.reject_startup();
            retry();
            return false;
        }
        return true;
    }

    auto* session = find(id);
    if (!session) return false;

    // После потери связи новый stateRequest подтверждает свежесть.
    // Существующий экземпляр миссии сам проверит маршрут и текущий прогресс.
    if (session->mission()) return true;

    auto restored = ActiveMission::restore_move(
        *p.robot, *p.head, *p.grant, p.token, *state, now,
        google::protobuf::util::TimeUtil::GetCurrentTime());

    if (restored && session->attach_move(std::move(*restored),
                                         p.head->checkpoint_version())) {
        spdlog::info("[recovery] robot={} mission={} result=Attach reason=matched",
                     id, p.head->mission().mission_id());
        return true;
    }

    // На успешном пути сверка выполняется один раз, внутри restore_move().
    // Здесь различаем отстающий update и постоянное противоречие.
    auto result = move_recovery::reconcile(*p.robot, *p.head, *p.grant, p.token, state);
    if (result.decision == D::Wait) {
        retry();
        return false;
    }
    if (result.decision == D::Attach) {
        result = {D::Conflict, "cannot restore execution or its deadline", {}};
    }
    p.decision = result;
    recovery_.reject_startup();
    spdlog::warn("[recovery] robot={} mission={} result=Conflict reason={}",
                 id, p.head->mission().mission_id(), result.reason);
    return false;
}

RecoveryRobotView FleetRegistry::recovery_robot(const std::string& id, const RobotSession& session) const {
    RecoveryRobotView r;
    const auto& s = session.status();
    r.mission = s.mission_id();
    const auto* mission = session.mission();
    const bool fresh = !session.awaiting_live_state() && s.has_observed_order() &&
                       s.connection() == fms::v1::CONNECTION_STATE_ONLINE;
    r.blocked = !fresh || session.saving_order() || inventory_->deleting.contains(id);
    if (!r.mission.empty() && (!mission || mission->status().state() != fms::v1::MISSION_STATE_RUNNING))
        r.blocked = true;
    const auto probe = probes_.find(id);
    if (probe != probes_.end()) {
        const auto& p = probe->second;
        r.conflict = p.unclaimed_motion ||
            (p.decision && p.decision->decision == move_recovery::Decision::Conflict);
    }
    if (mission && mission->recovery_hold() != ActiveMission::RecoveryHold::None)
        r.conflict = true;
    if (fresh && (s.driving() || !s.observed_order().idle())) {
        const auto* order = mission ? mission->tracker() : nullptr;
        if (!order || s.observed_order().order_id() != order->order_id() ||
            s.observed_order().update_id() > order->sent_update_id()) r.conflict = true;
    }
    return r;
}

std::map<std::string, RecoveryRobotView> FleetRegistry::recovery_robots() const {
    std::map<std::string, RecoveryRobotView> robots;
    for (const auto& [id, session] : sessions_)
        robots.emplace(id, recovery_robot(id, *session));
    return robots;
}

RobotSession::MotionGuard FleetRegistry::motion_guard(const fms::dispatch::v1::MotionScope& scope,
    const fms::v1::Mission& mission, bool extending) {
    using namespace fms::v1;
    const auto* session = find(scope.robot_id());
    if (stopping_ || !inventory_ || !inventory_->consistent || !session || session->saving_order() ||
        scope.registration_id() != session->status().registration_id() ||
        !status_hub_.motion_epoch().peers_unchanged(inventory_robot_epoch_, scope.robot_id()) ||
        !status_hub_.motion_epoch().peers_unchanged(scope.robot_epoch(), scope.robot_id()) ||
        scope.robot_id() != mission.robot_id() || mission.nodes_size() != 1) return {};
    const auto& step = mission.nodes(0);
    if (!step.has_move() || step.on_failure() == FAILURE_ACTION_RETRY || !step.move().has_released_nodes() ||
        step.move().nodes_size() == 0 || (!extending && step.move().released_nodes() != 1) ||
        std::ranges::any_of(step.move().nodes(), [](const auto& n) { return n.actions_size() != 0; }) ||
        std::ranges::any_of(step.move().edges(), [](const auto& e) { return e.actions_size() != 0; })) return {};
    auto permit = recovery_.acquire(scope, mission.mission_id(), extending, RecoveryInventory::Clock::now());
    if (!permit) return {};
    return [this, permit, owner = session->shared_from_this(), epoch = session->observation_epoch(),
            peer_epoch = status_hub_.motion_epoch().current(), start = step.move().nodes(0), step_id = step.id()] {
        const auto& robot = permit->scope.robot_id();
        if (RecoveryInventory::Clock::now() >= permit->expires || stopping_ || !inventory_ ||
            !status_hub_.motion_epoch().peers_unchanged(peer_epoch, robot) ||
            !inventory_->consistent || inventory_->deleting.contains(robot) || find(robot) != owner.get() ||
            owner->observation_epoch() != epoch || owner->awaiting_live_state() || owner->checkpoint_pending())
            return false;
        const auto live = recovery_robot(robot, *owner);
        const auto& s = owner->status();
        if (live.conflict || !s.has_observed_order() || s.connection() != CONNECTION_STATE_ONLINE ||
            !s.localized() || !s.has_pose() || s.pose().map_id() != start.map_id() || s.paused() ||
            !s.has_safety() || s.safety().field_violation() || s.safety().emergency_stop() != EMERGENCY_STOP_NONE ||
            (s.operating_mode() != OPERATING_MODE_AUTOMATIC && s.operating_mode() != OPERATING_MODE_SEMIAUTOMATIC) ||
            std::ranges::any_of(s.errors(), [](const auto& e) {
                return e.level() == ERROR_LEVEL_FATAL || e.level() == ERROR_LEVEL_CRITICAL;
            })) return false;
        const auto* active = owner->mission();
        if (active && (active->done() || active->canceling() || active->mission_id() != permit->mission ||
            active->current_step().id() != step_id || active->status().steps(0).attempts() != 1)) return false;
        const auto& seen = s.observed_order();
        if (!permit->extending)
            return (!active || active->order_needed()) && s.mission_id().empty() && seen.idle() && !s.driving() &&
                   s.last_node_id() == start.node_id() &&
                   std::hypot(s.pose().x() - start.x(), s.pose().y() - start.y()) <= 0.5;
        if (!active || !active->tracker() || seen.idle() || s.mission_id() != permit->mission ||
            active->status().state() != MISSION_STATE_RUNNING) return false;
        const auto* tracker = active->tracker();
        const auto& move = active->status().steps(0).move();
        return tracker->phase() == OrderTracker::Phase::Accepted && tracker->order_id() == seen.order_id() &&
               tracker->sent_update_id() == seen.update_id() && tracker->confirmed_update_id() == seen.update_id() &&
               move.revision() == move.confirmed_revision() && move.update_rejected().empty() &&
               seen.node_sequence() % 2 == 0 && seen.node_sequence() / 2 == move.last_node_index() &&
               s.last_node_id() == move.last_node_id();
    };
}

const ActiveMission* FleetRegistry::observed_mission(const fms::dispatch::v1::GetMissionRequest& request) {
    if (stopping_ || !inventory_ || !recovery_.identifies_active(request, RecoveryInventory::Clock::now()))
        return nullptr;
    const auto& robot = request.expected_robot_id();
    const auto* session = find(robot);
    if (!session || !session->mission()) return nullptr;
    const auto live = recovery_robot(robot, *session);
    const auto& mission = *session->mission();
    if (live.blocked || live.conflict || live.mission != request.mission_id() ||
        mission.mission_id() != request.mission_id() || mission.mission().robot_id() != robot)
        return nullptr;
    const auto* tracker = mission.tracker();
    const auto& observed = session->status().observed_order();
    if (!tracker || tracker->order_id() != observed.order_id() ||
        tracker->sent_update_id() != observed.update_id()) return nullptr;
    return &mission;
}

asio::awaitable<grpc::Status> FleetRegistry::recovery_inventory(
    fms::dispatch::v1::GetRecoveryInventoryResponse& out) {
    if (!inventory_) {
        out = recovery_.snapshot();
        co_return grpc::Status::OK;
    }
    // Dispatch runs on one executor. Overlapping readers share one storage read.
    auto read = reading_;
    if (read) {
        co_await read->done.async_wait(asio::as_tuple(asio::use_awaitable));
    } else {
        read = std::make_shared<RecoveryRead>(io_context_);
        reading_ = read;
        const auto read_started = RecoveryInventory::Clock::now();
        try {
            fms::database::v1::LoadDispatchSnapshotResponse stored;
            read->status = co_await database_.load_snapshot(stored, true);
            if (read->status.ok()) {
                if (!stored.has_recovery() || stored.has_snapshot()) {
                    read->status = grpc::Status{grpc::StatusCode::FAILED_PRECONDITION,
                                                "compact recovery inventory unavailable"};
                } else {
                    const auto robot_epoch = status_hub_.motion_epoch().current();
                    recovery_.update(stored.recovery(), recovery_robots(), inventory_->consistent, read_started,
                                     robot_epoch != inventory_robot_epoch_);
                    inventory_robot_epoch_ = robot_epoch;
                    read->reply = recovery_.snapshot();
                }
            }
        } catch (const std::exception& error) {
            read->status = grpc::Status{grpc::StatusCode::INTERNAL, error.what()};
        }
        if (!read->status.ok()) recovery_.read_failed();
        reading_.reset();
        read->done.expires_at(asio::steady_timer::clock_type::now());
    }
    if (read->status.ok()) out = read->reply;
    co_return read->status;
}

bool FleetRegistry::remove(const std::string& robot_id) {
    auto it = sessions_.find(robot_id);
    if (it == sessions_.end()) {
        return false;
    }
    it->second->abort_mission("robot " + robot_id + " was removed");   // 6
    it->second->stop();

    queue_.remove(robot_id);
    probes_.erase(robot_id);

    sessions_.erase(it);

    if (inventory_) inventory_->deleting.erase(robot_id);

    status_hub_.remove(robot_id);
    spdlog::info("[registry] robot {} removed, total {}", robot_id, sessions_.size());
    return true;
}

void FleetRegistry::stop_all() {
    stopping_ = true;
    probe_timer_.cancel();
    for (auto& [id, session] : sessions_) {
        session->stop();
    }
    sessions_.clear();
}

RobotSession* FleetRegistry::find(const std::string& robot_id) {
    auto it = sessions_.find(robot_id);
    return it == sessions_.end() ? nullptr : it->second.get();
}

RobotSession* FleetRegistry::find_by_mission(const std::string& mission_id) {
    for (auto& [id, session] : sessions_) {
        if (session->mission() && session->mission()->mission_id() == mission_id) {
            return session.get();
        }
    }
    return nullptr;
}

bool FleetRegistry::post(const std::string& manufacturer, const std::string& serial_number, VdaMessage message) {
    RobotSession* session = find_by_vda(manufacturer, serial_number);
    if (!session) {
        return false;
    }
    return session->post(std::move(message));
}

RobotSession* FleetRegistry::find_by_vda(const std::string& manufacturer, const std::string& serial_number) {
    for (auto& [id, session] : sessions_) {
        if (session->manufacturer() == manufacturer && session->serial_number() == serial_number) {
            return session.get();
        }
    }
    return nullptr;
}
