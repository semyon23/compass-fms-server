#include "../include/RobotSession.hpp"
#include <algorithm>
#include <stdexcept>
#include <boost/asio/as_tuple.hpp>
#include <boost/asio/co_spawn.hpp>
#include <boost/asio/detached.hpp>
#include <boost/asio/use_awaitable.hpp>

#include "spdlog/spdlog.h"
#include "../include/VdaTopics.hpp"
#include "../include/RobotStatusBuilder.hpp"
#include "../include/RecoveryProbe.hpp"
#include "../include/OperatorEvidence.hpp"
#include <boost/uuid/random_generator.hpp>
#include <boost/uuid/uuid_io.hpp>
#include "../include/OrderBuilder.hpp"
#include <google/protobuf/util/message_differencer.h>
#include <google/protobuf/util/time_util.h>
#include <limits>
using google::protobuf::util::TimeUtil;

namespace {
std::int64_t dispatch_tick_us() {
    return std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}
} // namespace

std::string action_error(const vda5050::State& state, const vda5050::ActionState& action_state) {
    for (const auto& error : state.errors) {
        if (!error.error_references) {
            continue;
        }
        for (const auto& reference : *error.error_references) {
            if (reference.reference_key == "actionId" && reference.reference_value == action_state.action_id) {
                return error.error_description.value_or(error.error_type);
            }
        }
    }
    return action_state.action_result.value_or("no details");
}

// Номер для actionId — общий на все сессии: id не повторится, даже если робота удалили
// и сразу добавили снова (новая сессия в ту же секунду). Старт от времени — не повторится
// и после перезапуска dispatch (до 1000 action'ов в секунду).
std::uint64_t next_action_number() {
    static std::uint64_t number = static_cast<std::uint64_t>(std::time(nullptr)) * 1000;
    return ++number;
}

// DB-4: поля, которые меняются почти в каждом state — в базу их пишем не чаще раза в 5 с
fms::v1::RobotStatus without_frequent_fields(fms::v1::RobotStatus status) {
    status.clear_pose();
    status.clear_last_state_at();
    status.clear_order_timing();
    // Номер каждого State нужен в потоке, но не должен инициировать запись в БД.
    if (status.has_observed_order()) status.mutable_observed_order()->clear_sample();
    status.mutable_power()->clear_state_of_charge();
    status.mutable_power()->clear_voltage();
    status.mutable_power()->clear_range();
    return status;
}

// DB-4: MessageDifferencer, а не сравнение SerializeAsString(): порядок map при сериализации не гарантирован
bool important_change(const fms::v1::RobotStatus& saved, const fms::v1::RobotStatus& current) {
    return !google::protobuf::util::MessageDifferencer::Equals(without_frequent_fields(saved),
                                                               without_frequent_fields(current));
}

RobotSession::RobotSession(asio::io_context& io_context, Outbox& outbox, RobotStatusHub& status_hub, MissionStatusHub& mission_hub,
                           DatabaseWriter& database, SessionTiming timing, std::string robot_id, std::string manufacturer, std::string serial_number,
                 const std::string& registration)
    : io_context_(io_context),
      outbox_(outbox),
      status_hub_(status_hub),
      mission_hub_(mission_hub),
      database_(database),
      timing_(timing),
      robot_id_(std::move(robot_id)),
      manufacturer_(std::move(manufacturer)),
      serial_number_(std::move(serial_number)),
      state_topic_(robot_topic(manufacturer_, serial_number_, "state")),
      connection_topic_(robot_topic(manufacturer_, serial_number_, "connection")),
      factsheet_topic_(robot_topic(manufacturer_, serial_number_, "factsheet")),
      inbox_(io_context, 100),
      watchdog_timer_(io_context),
      instant_actions_header_id_(static_cast<std::uint32_t>(std::time(nullptr))),
      order_header_id_(static_cast<std::uint32_t>(std::time(nullptr))) {
    status_.set_robot_id(robot_id_);
    status_.set_registration_id(registration);
    status_.set_connection(fms::v1::CONNECTION_STATE_UNKNOWN);
}

void RobotSession::start() {
    request(MqttAction::Subscribe, state_topic_);
    request(MqttAction::Subscribe, connection_topic_);
    request(MqttAction::Subscribe, factsheet_topic_);

    request_observation();
    publish_status();
    start_loops();
}

asio::awaitable<void> RobotSession::start_restored(
    const fms::database::v1::RobotRecord& record, std::string mission) {
    if (record.has_status() && record.status().registration_id() == status_.registration_id()) status_ = record.status();
    if (status_.has_charging_stop()) last_charging_stop_ = status_.charging_stop().mission_id();
    invalidate_observation();
    status_.set_connection(fms::v1::CONNECTION_STATE_UNKNOWN);
    status_.set_mission_id(std::move(mission));
    awaiting_live_state_ = true;
    status_hub_.publish(status_);
    start_loops();
    for (const auto* topic : {&state_topic_, &connection_topic_, &factsheet_topic_}) {
        MqttRequest sub{MqttAction::Subscribe, *topic, {}};
        auto [ec] = co_await outbox_.async_send(boost::system::error_code{}, std::move(sub),
                                                asio::as_tuple(asio::use_awaitable));
        if (stopped_) co_return;
        if (ec) throw boost::system::system_error(ec);
    }
}

void RobotSession::start_loops() {
    auto log_if_failed = [id = robot_id_](std::exception_ptr error) {
        if (!error) return;
        try {
            std::rethrow_exception(error);
        } catch (const std::exception& e) {
            spdlog::error("[{}] session coroutine failed: {}", id, e.what());
        }
    };

    asio::co_spawn(io_context_, [self = shared_from_this()] { return self->run(); }, log_if_failed);
    asio::co_spawn(io_context_, [self = shared_from_this()] { return self->watchdog(); }, log_if_failed);
}


bool RobotSession::request_probe(const std::string& id) {
    if (send_instant_action(vda5050::action_type::kStateRequest, {}, id).empty()) {
        return false;
    }

    // Срок жизни запроса восстановления отслеживает ProbeQueue.
    pending_actions_.erase(id);
    return true;
}


bool RobotSession::attach_move(ActiveMission mission, std::uint64_t checkpoint_version) {
    if (stopped_ || mission_ || !awaiting_live_state_ ||
        checkpoint_version == 0 ||
        checkpoint_version >= static_cast<std::uint64_t>(
            std::numeric_limits<std::int64_t>::max()) ||
        mission.mission_id() != status_.mission_id() ||
        mission.mission().robot_id() != robot_id_) {
        return false;
        }

    mission_ = std::make_unique<ActiveMission>(std::move(mission));
    checkpoint_version_ = checkpoint_version;
    return true;
}

void RobotSession::invalidate_observation() {
    abandon_operator_actions();
    ++observation_epoch_;
    status_.clear_observed_order();
    status_.clear_order_timing();
    observed_header_.reset();
    observation_token_.clear();
    observation_deadline_ = {};
}

void RobotSession::request_observation() {
    const auto now = std::chrono::steady_clock::now();
    if (observer_ || awaiting_live_state_ || observed_header_ || now < observation_deadline_) return;
    const auto token = "state-" + boost::uuids::to_string(boost::uuids::random_generator()());
    if (request_probe(token)) observation_token_ = token;
    observation_deadline_ = now + std::chrono::seconds(5);
}

void RobotSession::lost_probe_state() {
    const bool was_observed = status_.has_observed_order();
    invalidate_observation();
    if (was_observed) status_hub_.publish(status_);
    if (!observer_ || awaiting_live_state_ || (mission_ && mission_->done())) return;

    awaiting_live_state_ = true;
    recovery_header_.reset();
    probe_state_at_.reset();
    observer_(nullptr);
}

void RobotSession::stop() {
    abandon_operator_actions();
    observer_ = {};
    stopped_ = true;
    request(MqttAction::Unsubscribe, state_topic_);
    request(MqttAction::Unsubscribe, connection_topic_);
    request(MqttAction::Unsubscribe, factsheet_topic_);
    inbox_.close();
    watchdog_timer_.cancel();
}

bool RobotSession::post(VdaMessage message) {
    return inbox_.try_send(boost::system::error_code{}, std::move(message));
}

asio::awaitable<void> RobotSession::run() {
    spdlog::info("[{}] session started ({} / {})", robot_id_, manufacturer_, serial_number_);
    while (true) {
        auto received = co_await inbox_.async_receive(asio::as_tuple(asio::use_awaitable));
        auto& [ec, message] = received;
        if (ec || stopped_) {
            break;
        }
        handle(message);
    }
    spdlog::info("[{}] session stopped", robot_id_);
}

void RobotSession::check_order_acknowledgement(std::chrono::steady_clock::time_point now) {
    if (!observed_header_ || !mission_ || mission_->done() || mission_->canceling() || now < next_order_probe_)
        return;
    const auto* tracker = mission_->tracker();
    if (!tracker || (!mission_->awaiting_drop_confirmation() &&
                     !tracker->acknowledgement_due(now, timing_.order_ack_timeout))) return;

    // Молчание не означает отказ. Запрашиваем только State, не повторяем order.
    request_probe("order-" + boost::uuids::to_string(boost::uuids::random_generator()()));
    next_order_probe_ = now + timing_.order_ack_timeout;
}

asio::awaitable<void> RobotSession::watchdog() {
    while (true) {
        watchdog_timer_.expires_after(std::chrono::seconds(1));
        co_await watchdog_timer_.async_wait(asio::as_tuple(asio::use_awaitable));
        if (stopped_) {
            break;
        }

        const auto now = std::chrono::steady_clock::now();
        const bool online = status_.connection() == fms::v1::CONNECTION_STATE_ONLINE;
        const bool silent = now - last_state_time_ >= timing_.connection_timeout;

        if (probe_state_at_ && now - *probe_state_at_ >= timing_.state_timeout) {
            lost_probe_state();
        }

        if (observed_header_ && now >= observation_deadline_) {
            lost_probe_state();
            publish_status();
        }
        if (online && !silent) {
            request_observation();
            check_order_acknowledgement(now);
        }
        if (online && silent) {
            status_.set_connection(fms::v1::CONNECTION_STATE_STALE);
            spdlog::warn("[{}] no state for {} ms, robot is STALE", robot_id_, timing_.connection_timeout.count());
            publish_status();   // DB-4
        }

        if (!checkpoint_pending_ && !cancel_preparing_ && mission_ &&
            mission_->on_tick(now)) {
            on_mission_changed();
        }
    }
}


void RobotSession::handle(const VdaMessage& message) {

    if (message.payload.empty()) {
        return;
    }

    try {
        if (message.topic == factsheet_topic_) {
            const auto time = TimeUtil::GetCurrentTime();
            factsheet_attempt_ = std::max({factsheet_attempt_ + 1, status_.factsheet_revision() + 1,
                                           static_cast<std::int64_t>(TimeUtil::TimestampToMicroseconds(time))});
            *status_.mutable_factsheet_attempt_at() = time;
            status_.clear_factsheet_error();
            status_.clear_factsheet_error_field();
        }
        auto json = nlohmann::json::parse(message.payload);

        if (message.topic == state_topic_) {
            auto state = json.get<vda5050::State>();
            if (state.header.manufacturer != manufacturer_ || state.header.serial_number != serial_number_)
                return;
            if (observed_header_ && std::chrono::steady_clock::now() >= observation_deadline_) {
                lost_probe_state();
                request_observation();
            }
            const bool registry_probe = awaiting_live_state_;
            bool attached_now = false;

            if (observer_ || awaiting_live_state_) {
                if (awaiting_live_state_) {
                    const bool already_attached = static_cast<bool>(mission_);
                    if (!observer_ || !observer_(&state)) return;

                    attached_now = !already_attached && static_cast<bool>(mission_);
                    recovery_header_.reset();
                }

                if (recovery_header_ && state.header.header_id <= *recovery_header_) {
                    return;
                }
                recovery_header_ = state.header.header_id;

                if (status_.mission_id().empty()) {
                    observer_ = {};
                    recovery_header_.reset();
                    probe_state_at_.reset();
                } else {
                    probe_state_at_ = std::chrono::steady_clock::now();
                }
            }

            if (observed_header_ && state.header.header_id <= *observed_header_) return;
            if (registry_probe || observed_header_ ||
                RecoveryProbe::acknowledged_token(observation_token_, state)) {
                observation_token_.clear();
                observed_header_ = state.header.header_id;
                observation_deadline_ = std::chrono::steady_clock::now() + timing_.state_timeout;
                fill_observed_order(state, observation_epoch_, status_);
                status_.mutable_observed_order()->mutable_sample()->set_received_tick_us(dispatch_tick_us());
            }
            fill_status(state, status_);
            *status_.mutable_last_state_at() = TimeUtil::GetCurrentTime();
            awaiting_live_state_ = false;
            if (observed_header_ && *observed_header_ == state.header.header_id) record_order_ack(status_);
            check_instant_actions(state);
            if (attached_now) {
                on_mission_changed();
            } else if (!checkpoint_pending_ && !cancel_preparing_ && mission_ &&
                       mission_->on_state(state, observed_header_.has_value())) {
                if (mission_->order_needed() && !mission_->current_step().after_drop_load_id().empty())
                    exchange_epoch_ = observation_epoch_;
                if (mission_->status().state() == fms::v1::MISSION_STATE_CANCELED &&
                    !state.driving) {
                    for (const auto &action: state.instant_action_states) {
                        if (action.action_id == cancel_id_ &&
                            action.action_status == vda5050::ActionStatus::Finished) {
                            stopped_after_cancel_ = true;
                        }
                    }
                }
                on_mission_changed();
            }

            last_state_time_ = std::chrono::steady_clock::now();
            if (status_.connection() == fms::v1::CONNECTION_STATE_STALE) {
                status_.set_connection(fms::v1::CONNECTION_STATE_ONLINE);
            }
            log_status();
        } else if (message.topic == connection_topic_) {
            auto connection = json.get<vda5050::Connection>();
            const auto next = to_proto(connection.connection_state);
            const auto previous = status_.connection();
            if (next != fms::v1::CONNECTION_STATE_ONLINE ||
                (previous != next && previous != fms::v1::CONNECTION_STATE_UNKNOWN &&
                 previous != fms::v1::CONNECTION_STATE_UNSPECIFIED))
                lost_probe_state();
            status_.set_connection(next);
            if (previous != next) last_state_time_ = std::chrono::steady_clock::now();
            log_status();
        } else if (message.topic == factsheet_topic_) {
            const auto sheet = json.get<vda5050::Factsheet>();
            if (sheet.header.manufacturer != manufacturer_ || sheet.header.serial_number != serial_number_) {
                status_.set_factsheet_error_field("manufacturer/serialNumber");
                throw std::invalid_argument("factsheet identity mismatch");
            }
            save_factsheet(message.payload, sheet);
        }
    } catch (const std::exception& e) {
        if (message.topic == factsheet_topic_) {
            status_.set_factsheet_error("INVALID_FACTSHEET");
            if (status_.factsheet_error_field().empty()) status_.set_factsheet_error_field("factsheet");
        }
        count_invalid_message(message.topic, e.what());
    }

    publish_status();   // DB-4
}

// DB-4: в стрим — всегда; в базу — сразу, если изменилось важное, иначе не чаще раза в 5 с
void RobotSession::publish_status() {
    status_hub_.publish(status_);
    if (awaiting_live_state_) return;

    auto now = std::chrono::steady_clock::now();
    if (important_change(saved_status_, status_) || now - saved_at_ >= std::chrono::seconds(5)) {
        saved_status_ = status_;
        auto stored = status_;
        stored.clear_observed_order();
        stored.clear_order_timing();
        database_.save_status(stored);
        saved_at_ = now;
    }
}

// DB-4: control, увидев новое factsheet_received_at, читает factsheet из базы — он уже должен быть там
void RobotSession::save_factsheet(std::string json, const vda5050::Factsheet& sheet) {
    const auto revision = factsheet_attempt_;
    const auto received_at = TimeUtil::MillisecondsToTimestamp(
        TimeUtil::TimestampToMilliseconds(status_.factsheet_attempt_at()));
    const auto& positions = sheet.load_specification.load_positions;
    const auto load_slots = positions ? static_cast<std::uint32_t>(positions->size()) : 0u;
    const auto radius = traffic_body_radius(sheet);
    asio::co_spawn(
        io_context_,
        [self = shared_from_this(), json = std::move(json), received_at, revision, load_slots, radius]() -> asio::awaitable<void> {
            const bool saved = co_await self->database_.save_factsheet(
                self->robot_id_, json, received_at, self->status_.registration_id(), revision);
            if (self->stopped_ || self->status_.factsheet_revision() >= revision) co_return;
            if (!saved) {
                if (self->factsheet_attempt_ == revision) {
                    self->status_.set_factsheet_error("STORAGE_UNCONFIRMED");
                    self->publish_status();
                }
                co_return;
            }
            *self->status_.mutable_factsheet_received_at() = received_at;
            self->status_.set_factsheet_revision(revision);
            self->status_.set_load_slots(load_slots);
            if (radius) self->status_.set_traffic_body_radius(*radius);
            else self->status_.clear_traffic_body_radius();
            self->publish_status();
        },
        asio::detached);
}

bool RobotSession::send(const std::string& kind, std::string payload) {
    return request(MqttAction::Publish, robot_topic(manufacturer_, serial_number_, kind), std::move(payload));
}

bool RobotSession::request(MqttAction action, const std::string& topic, std::string payload) {
    bool ok = outbox_.try_send(boost::system::error_code{}, MqttRequest{action, topic, std::move(payload)});
    if (!ok) {
        spdlog::warn("[{}] mqtt queue full or closed, request for {} dropped", robot_id_, topic);
    }
    return ok;
}

void RobotSession::log_status() const{
    spdlog::info("[{}] {} {} node={} battery={:.0f}% driving={} paused={} errors={}",
                  robot_id_,
                  fms::v1::ConnectionState_Name(status_.connection()),
                  fms::v1::OperatingMode_Name(status_.operating_mode()),
                  status_.last_node_id(),
                  status_.power().state_of_charge(),
                  status_.driving(),
                  status_.paused(),
                  status_.errors_size());
}


void RobotSession::count_invalid_message(const std::string& topic, const std::string& error){
    auto* protocol = status_.mutable_protocol();
    protocol->set_invalid_messages(protocol->invalid_messages() + 1);
    protocol->set_last_error(error);
    *protocol->mutable_last_error_at() = TimeUtil::GetCurrentTime();
    spdlog::warn("[{}] invalid message on {}: {}", robot_id_, topic, error);
}

std::string RobotSession::pause(const std::string& id) {
    return send_instant_action(vda5050::action_type::kStartPause, {}, id);
}

bool RobotSession::stop_charging(const std::string& mission_id) {
    if (mission_id.empty() || stopped_ || !status_.power().charging() || status_.driving() ||
        std::chrono::steady_clock::now() - last_state_time_ >= timing_.state_timeout) return false;
    if (last_charging_stop_ == mission_id) return true;
    const auto id = send_instant_action("stopCharging");
    if (id.empty()) return false;
    auto* command = status_.mutable_charging_stop();
    command->Clear();
    command->set_action_id(id);
    command->set_mission_id(mission_id);
    command->set_observation_epoch(observation_epoch_);
    *command->mutable_sent_at() = TimeUtil::GetCurrentTime();
    publish_status();
    last_charging_stop_ = mission_id;
    return true;
}

std::string RobotSession::resume(const std::string& id) {
    return send_instant_action(vda5050::action_type::kStopPause, {}, id);
}

bool RobotSession::operator_observation_current(std::uint64_t epoch) const {
    return !stopped_ && !awaiting_live_state_ && observed_header_ && observation_epoch_ == epoch &&
           std::chrono::steady_clock::now() < observation_deadline_;
}

std::string RobotSession::initialize_position(const fms::v1::Pose& pose, const std::string& last_node_id,
                                              const std::string& id) {
    return send_instant_action(vda5050::action_type::kInitializePosition, {
        {"x", pose.x()},
        {"y", pose.y()},
        {"theta", pose.theta()},
        {"mapId", pose.map_id()},
        {"lastNodeId", last_node_id},
    }, id);
}

namespace {

using ActionReport = fms::database::v1::OperatorActionReport;

ActionReport operator_report(const fms::v1::RobotStatus& status, const std::string& id,
                             const std::string& operation, ActionReport::Outcome outcome) {
    ActionReport report;
    report.set_robot_id(status.robot_id());
    report.set_registration_id(status.registration_id());
    report.set_command_id(id);
    report.set_operation(operation);
    report.set_outcome(outcome);
    *report.mutable_at() = TimeUtil::GetCurrentTime();
    return report;
}

std::string operator_name(const std::string& type) {
    if (type == vda5050::action_type::kStartPause) return "PAUSE";
    if (type == vda5050::action_type::kStopPause) return "RESUME";
    if (type == vda5050::action_type::kInitializePosition) return "POSITION";
    return {};
}

} // namespace

void RobotSession::abandon_operator_actions() {
    std::erase_if(pending_actions_, [&](const auto& entry) {
        const auto& [id, pending] = entry;
        if (pending.operation.empty()) return false;
        auto report = operator_report(status_, id, pending.operation, ActionReport::UNKNOWN);
        report.set_reason_code("OBSERVATION_LOST");
        report.set_reason("Session ended before completion");
        database_.save_action(std::move(report));
        return true;
    });
}

std::string RobotSession::send_instant_action(const std::string& action_type,std::vector<vda5050::ActionParameter> parameters, std::string id) {
    vda5050::InstantActions message;

    message.header.header_id = ++instant_actions_header_id_;
    message.header.timestamp = vda5050::make_timestamp();
    message.header.manufacturer = manufacturer_;
    message.header.serial_number = serial_number_;

    vda5050::Action action;
    action.action_type = action_type;
    const auto operation = id.empty() ? std::string{} : operator_name(action_type);
    action.action_id = id.empty()
     ? robot_id_ + "-" + action_type + "-" + std::to_string(next_action_number())
     : std::move(id);
    action.blocking_type = vda5050::BlockingType::None;
    if (!parameters.empty()) {
        action.action_parameters = std::move(parameters);
    }
    message.actions.push_back(action);
    if (!send("instantActions", nlohmann::json(message).dump())) {
        return {};
    }
    pending_actions_[action.action_id] = {action_type, operation};
    if (!operation.empty())
        database_.save_action(operator_report(status_, action.action_id, operation, ActionReport::SENT));
    spdlog::info("[{}] {} sent ({})", robot_id_, action_type, action.action_id);
    return action.action_id;
}

void RobotSession::check_instant_actions(const vda5050::State& state) {
    for (const auto& action_state : state.instant_action_states) {
        auto it = pending_actions_.find(action_state.action_id);
        if (it == pending_actions_.end()) {
            continue;
        }

        auto& pending = it->second;
        const bool finished = action_state.action_status == vda5050::ActionStatus::Finished;
        const bool failed = action_state.action_status == vda5050::ActionStatus::Failed;
        if (pending.type == "stopCharging" && pending.operation.empty()) {
            if (!record_charging_stop(action_state, state.header.header_id, status_)) continue;
            if (failed) status_.mutable_charging_stop()->set_error(action_error(state, action_state));
        }
        if (!pending.operation.empty()) {
            if (!observed_header_ || *observed_header_ != state.header.header_id ||
                !operator_evidence::matches(state, action_state, pending.type)) continue;
            if (pending.acknowledged && !finished && !failed) continue;
            const auto outcome = finished ? ActionReport::SUCCEEDED : failed ? ActionReport::FAILED
                                                                            : ActionReport::ACKNOWLEDGED;
            auto report = operator_report(status_, action_state.action_id, pending.operation, outcome);
            *report.mutable_at() = status_.last_state_at();
            report.set_state_header_id(state.header.header_id);
            report.set_observation_epoch(observation_epoch_);
            if (failed) {
                report.set_reason_code("ACTION_FAILED");
                report.set_reason(action_error(state, action_state));
            }
            database_.save_action(std::move(report));
            pending.acknowledged = true;
        }
        if (finished) spdlog::info("[{}] {} confirmed", robot_id_, pending.type);
        if (failed) spdlog::warn("[{}] {} failed: {}", robot_id_, pending.type, action_error(state, action_state));
        if (finished || failed) pending_actions_.erase(it);
    }
}

fms::database::v1::SaveMissionExecutionRequest RobotSession::checkpoint(
    const ActiveMission& source) {
    fms::database::v1::SaveMissionExecutionRequest request;
    auto* e = request.mutable_execution();
    *e->mutable_mission() = source.mission();
    *e->mutable_status() = source.status();
    e->set_checkpoint_version(++checkpoint_version_);
    e->set_cancel_action_id(cancel_id_);
    e->set_stopped_after_cancel(stopped_after_cancel_);
    if (const auto* tail = source.tail_revision()) *e->mutable_tail_revision() = *tail;
    return request;
}

asio::awaitable<bool> RobotSession::persist(
    fms::database::v1::SaveMissionExecutionRequest request) {
    asio::steady_timer retry(io_context_);
    for (;;) {
        auto result = co_await database_.save_execution(request);
        if (result.ok()) co_return true;

        if (result.error_code() != grpc::StatusCode::UNAVAILABLE &&
            result.error_code() != grpc::StatusCode::DEADLINE_EXCEEDED) {
            spdlog::error("[{}] checkpoint {} rejected: {}", robot_id_,
                          request.execution().checkpoint_version(), result.error_message());
            co_return false;
            }

        retry.expires_after(std::chrono::seconds(1));
        co_await retry.async_wait(asio::use_awaitable);
    }
}

asio::awaitable<bool> RobotSession::start_mission(
    const fms::v1::Mission& mission, fms::v1::MissionStatus& initial_status, MotionGuard guard) {
    unpublished_update_.reset();
    checkpoint_version_ = 0;
    cancel_id_.clear();
    stopped_after_cancel_ = false;
    stored_wait_.clear();
    mission_ = std::make_unique<ActiveMission>(mission, std::chrono::steady_clock::now());

    bool sent;
    if (mission_->order_needed()) {
        saving_order_ = true;
        sent = co_await send_step_order(std::move(guard));
        saving_order_ = false;
    } else {
        stored_wait_ = mission_->current_step().id();
        checkpoint_pending_ = true;
        sent = co_await persist(checkpoint(*mission_));
        checkpoint_pending_ = false;
        if (stopped_ || !mission_ || mission_->done()) {
            if (mission_ && mission_->done()) on_mission_changed();
            co_return false;
        }
    }

    if (!sent) {
        if (mission_ && mission_->mission_id() == mission.mission_id() &&
            !mission_->canceling() && !cancel_preparing_ && !mission_->done()) {
            mission_->abort(fms::v1::MISSION_ERROR_CODE_INTERNAL, "order not published");
            on_mission_changed();
            }
        co_return false;
    }

    initial_status = mission_->status();
    status_.set_mission_id(mission.mission_id());
    publish_status();
    mission_hub_.publish(mission_->status());
    spdlog::info("[{}] mission {} started, {} steps", robot_id_,
                 mission.mission_id(), mission.nodes_size());
    co_return true;
}

void RobotSession::on_mission_changed() {
    if (checkpoint_pending_ || cancel_preparing_) return;

    using Hold = ActiveMission::RecoveryHold;
    const auto hold = mission_->recovery_hold();

    if (hold != Hold::None) {
        const char* reason = "unknown";
        switch (hold) {
            case Hold::Deadline:         reason = "deadline"; break;
            case Hold::NextStep:         reason = "next step"; break;
            case Hold::FailedOrder:      reason = "failed order"; break;
            case Hold::ConflictingState: reason = "conflicting state"; break;
            case Hold::None:             break;
        }

        status_hub_.publish(status_, true);
        spdlog::warn("[recovery] robot={} mission={} held: {}",
                     robot_id_, mission_->mission_id(), reason);
        publish_mission_change();
        return;
    }

    if (mission_->done() || (mission_->current_step().has_wait() &&
                             stored_wait_ != mission_->current_step().id())) {
        checkpoint_pending_ = true;
        auto record = checkpoint(*mission_);
        const bool final = mission_->done();

        if (final && mission_->status().error().code() == fms::v1::MISSION_ERROR_CODE_TIMEOUT) {
            send_instant_action(vda5050::action_type::kCancelOrder);
        }
        if (!final) stored_wait_ = mission_->current_step().id();

        asio::co_spawn(io_context_,
            [self = shared_from_this(), record = std::move(record), final]()
                -> asio::awaitable<void> {
                if (!(co_await self->persist(record))) co_return;
                self->checkpoint_pending_ = false;
                if (final) self->publish_mission_change();
                else self->on_mission_changed();
            }, asio::detached);
        return;
    }

    if (mission_->order_needed()) {
        if (saving_order_) return;
        saving_order_ = true;

        asio::co_spawn(io_context_, [self = shared_from_this()]() -> asio::awaitable<void> {
            const bool sent = co_await self->send_step_order();
            self->saving_order_ = false;
            if (!self->mission_ || self->stopped_) co_return;
            if (!sent && !self->cancel_preparing_ && self->mission_->order_needed()) {
                self->mission_->abort(fms::v1::MISSION_ERROR_CODE_INTERNAL, "order not published");
            }
            self->on_mission_changed();
        }, asio::detached);
        return;
    }

    publish_mission_change();
}

void RobotSession::publish_mission_change() {
    const auto& status = mission_->status();
    const auto& step = status.steps(mission_->current_index());

    std::string progress;
    if (step.has_move()) {
        progress = ", node " + std::to_string(step.move().last_node_index() + 1) + "/" +
                   std::to_string(step.move().total_nodes());
    }
    spdlog::info("[{}] mission {} {}, step {} {}{}{}", robot_id_, status.mission_id(),
                 fms::v1::MissionState_Name(status.state()), step.node_id(),
                 fms::v1::StepState_Name(step.state()), progress,
                 status.has_error() ? " — " + status.error().message() : "");

    mission_hub_.publish(status);
    if (mission_->done()) {
        observer_ = {};
        recovery_header_.reset();
        probe_state_at_.reset();
        mission_.reset();
        status_.clear_mission_id();
        if (!stopped_) publish_status();
    }
}

asio::awaitable<bool> RobotSession::cancel_mission() {
    if (cancel_preparing_ || checkpoint_pending_ || mission_->done()) co_return false;

    cancel_preparing_ = true;
    cancel_id_ = robot_id_ + "-cancelOrder-" + std::to_string(next_action_number());

    auto proposed = *mission_;
    proposed.cancel(cancel_id_, std::chrono::steady_clock::now());
    if (!(co_await persist(checkpoint(proposed)))) co_return false;

    asio::steady_timer retry(io_context_);
    while (!stopped_ && mission_ && !mission_->done()) {
        if (!send_instant_action(vda5050::action_type::kCancelOrder, {}, cancel_id_).empty()) {
            mission_->cancel(cancel_id_, std::chrono::steady_clock::now());
            cancel_preparing_ = false;
            on_mission_changed();
            co_return true;
        }
        retry.expires_after(std::chrono::seconds(1));
        co_await retry.async_wait(asio::use_awaitable);
    }

    cancel_preparing_ = false;
    if (mission_ && mission_->done()) on_mission_changed();
    co_return false;
}

void RobotSession::abort_mission(const std::string &message) {
    if (!mission_) {
        return;
    }

    send_instant_action(vda5050::action_type::kCancelOrder);
    mission_->abort(fms::v1::MISSION_ERROR_CODE_ROBOT_REMOVED, message);
    on_mission_changed();
}

asio::awaitable<bool> RobotSession::send_step_order(MotionGuard guard) {
    if (cancel_preparing_ || !mission_ || !mission_->order_needed()) co_return false;

    const auto& node = mission_->current_step();
    const auto id = mission_->current_order_id();
    auto order = node.has_move() ? build_move_order(id, node.move())
                                 : build_action_order(id, node.action(), status_);

    auto proposed = *mission_;
    proposed.order_sent(order, std::chrono::steady_clock::now());
    if (!(co_await save_and_send(order, proposed, std::move(guard)))) co_return false;

    mission_->order_sent(order, std::chrono::steady_clock::now());
    spdlog::info("[{}] mission {}: step {} order {} queued", robot_id_, mission_->mission_id(),
                 mission_->current_step().id(), id);
    co_return true;
}

std::optional<std::uint32_t> RobotSession::unpublished_revision() const {
    if (!unpublished_update_ || saving_order() || !mission_ ||
        mission_->canceling() || mission_->done() || !mission_->tracker()) return {};
    const auto& e = unpublished_update_->execution();
    const auto i = mission_->current_index();
    const auto* tracker = mission_->tracker();
    if (e.mission().mission_id() != mission_->mission_id() || e.mission().robot_id() != robot_id_ ||
        i >= e.status().steps_size() || !e.status().steps(i).has_move() ||
        e.order().mission_node_id() != mission_->current_step().id() ||
        e.order().order_id() != tracker->order_id() || e.order().order_update_id() == 0 ||
        e.order().order_update_id() - 1 != tracker->sent_update_id()) return {};
    const auto revision = e.status().steps(i).move().revision();
    const auto& before = mission_->status().steps(i).move();
    if (!revision || revision - 1 != before.revision() || before.revision() != before.confirmed_revision())
        return {};
    return revision;
}

const fms::database::v1::MoveTailRevision* RobotSession::unpublished_tail_revision() const {
    if (unpublished_update_ && unpublished_update_->execution().has_tail_revision())
        return &unpublished_update_->execution().tail_revision();
    return nullptr;
}

bool RobotSession::can_replace_tail() const {
    using namespace fms::v1;
    if (stopped_ || awaiting_live_state_ || !mission_ || mission_->done() || mission_->canceling() ||
        mission_->recovery_hold() != ActiveMission::RecoveryHold::None ||
        !mission_->current_step().has_move() || !status_.has_observed_order() ||
        !status_.has_pose() || !status_.localized() || status_.driving() ||
        status_.connection() != CONNECTION_STATE_ONLINE ||
        std::chrono::steady_clock::now() >= observation_deadline_) return false;

    const auto* tracker = mission_->tracker();
    const auto released = mission_->released_nodes();
    const auto& route = mission_->current_step().move();
    if (!tracker || tracker->phase() != OrderTracker::Phase::Accepted ||
        !released || released > static_cast<std::uint32_t>(route.nodes_size())) return false;
    const auto& step = mission_->status().steps(mission_->current_index());
    const auto& move = step.move();
    const auto& seen = status_.observed_order();
    const auto& boundary = route.nodes(static_cast<int>(released - 1));
    // Сверяем текущий заказ и индекс. Один nodeId может повторяться в маршруте.
    return move.waiting_for_release() && move.revision() == move.confirmed_revision() &&
           move.update_rejected().empty() && move.last_node_index() == released - 1 &&
           !seen.idle() && seen.order_id() == tracker->order_id() && seen.update_id() == tracker->sent_update_id() &&
           seen.update_id() == tracker->confirmed_update_id() &&
           seen.node_sequence() % 2 == 0 && seen.node_sequence() / 2 == released - 1 &&
           status_.last_node_id() == boundary.node_id() && status_.pose().map_id() == boundary.map_id();
}

asio::awaitable<std::optional<std::chrono::system_clock::time_point>>
RobotSession::save_and_send(vda5050::Order order, const ActiveMission& proposed, MotionGuard guard) {
    fms::database::v1::SaveMissionExecutionRequest request;
    if (unpublished_update_) {
        const auto& saved = unpublished_update_->execution();
        if (saved.order().order_id() == order.order_id && saved.order().order_update_id() == order.order_update_id) {
            using Equal = google::protobuf::util::MessageDifferencer;
            const auto* tail = proposed.tail_revision();
            if (!Equal::Equals(saved.mission(), proposed.mission()) ||
                saved.has_tail_revision() != (tail != nullptr) ||
                (tail && !Equal::Equals(saved.tail_revision(), *tail)))
                co_return std::nullopt;
            if (!guard) co_return std::nullopt;
            request = *unpublished_update_;
        } else {
            unpublished_update_.reset();
        }
    }
    if (!request.has_execution()) {
        order.header.header_id = ++order_header_id_;
        order.header.timestamp = vda5050::make_timestamp();
        order.header.manufacturer = manufacturer_;
        order.header.serial_number = serial_number_;
        request = checkpoint(proposed);
        auto* saved = request.mutable_execution()->mutable_order();
        saved->set_order_id(order.order_id);
        saved->set_order_update_id(order.order_update_id);
        saved->set_mission_node_id(proposed.current_step().id());
        saved->set_sent_order_json(nlohmann::json(order).dump());
        // A revoked admission can leave the exact update durable but unpublished.
        if (guard && order.order_update_id != 0) unpublished_update_ = request;
    }
    const auto& payload = request.execution().order().sent_order_json();
    const auto id = proposed.mission_id();
    const auto valid = [&] {
        return (!guard || guard()) && !stopped_ && !cancel_preparing_ && mission_ && mission_->mission_id() == id &&
               !mission_->done() && !mission_->canceling() &&
               mission_->current_order_id() == order.order_id &&
               (proposed.current_step().after_drop_load_id().empty() ||
                (!awaiting_live_state_ && exchange_epoch_ == observation_epoch_ && observed_header_ &&
                 proposed.exchange_confirmation() == observed_header_ &&
                 std::chrono::steady_clock::now() < observation_deadline_)) &&
               (order.order_update_id != 0 || order.nodes.front().node_id == status_.last_node_id()) &&
               status_.connection() == fms::v1::CONNECTION_STATE_ONLINE;
    };

    try {
        asio::steady_timer retry(io_context_);
        while (valid()) {
            auto result = co_await database_.save_execution(request);
            if (!valid()) co_return std::nullopt;

            if (result.ok()) {
                while (valid()) {
                    if (send("order", payload)) {
                        // send() принимает сообщение в исходящую очередь MQTT.
                        const auto queued = std::chrono::system_clock::now();
                        auto* timing = status_.mutable_order_timing();
                        timing->Clear();
                        timing->set_queued_tick_us(dispatch_tick_us());
                        *timing->mutable_queued_at() = TimeUtil::MicrosecondsToTimestamp(
                            std::chrono::duration_cast<std::chrono::microseconds>(queued.time_since_epoch()).count());
                        timing->set_mission_id(proposed.mission_id());
                        timing->set_order_id(order.order_id);
                        timing->set_update_id(order.order_update_id);
                        timing->set_observation_epoch(observation_epoch_);
                        status_hub_.publish(status_, true);
                        unpublished_update_.reset();
                        co_return queued;
                    }
                    retry.expires_after(std::chrono::seconds(1));
                    co_await retry.async_wait(asio::use_awaitable);
                }
                co_return std::nullopt;
            }

            if (result.error_code() != grpc::StatusCode::UNAVAILABLE &&
                result.error_code() != grpc::StatusCode::DEADLINE_EXCEEDED) {
                spdlog::error("[{}] execution snapshot rejected: {}", robot_id_, result.error_message());
                co_return std::nullopt;
            }

            retry.expires_after(std::chrono::seconds(1));
            co_await retry.async_wait(asio::as_tuple(asio::use_awaitable));
        }
    } catch (const std::exception& error) {
        spdlog::error("[{}] execution write for {} failed: {}", robot_id_, order.order_id, error.what());
    }
    co_return std::nullopt;
}

// Подготовить новую ревизию, сохранить её до MQTT и применить после постановки update в очередь.
asio::awaitable<bool> RobotSession::extend_mission(std::uint32_t revision, fms::v1::MoveStep move,
                                                   std::string tail_request, fms::v1::MoveProgress& progress,
                                                   MotionGuard guard) {
    if (saving_order() || !mission_ || mission_->done() || !mission_->tracker()) co_return false;

    const OrderTracker* tracker = mission_->tracker();
    const std::uint32_t old_released = mission_->released_nodes();
    if (!tail_request.empty()) {
        // Проверка повторно выполняется после ожидания БД и перед публикацией.
        guard = [this, epoch = observation_epoch_, old_released, revision,
                 admission = std::move(guard)] {
            return (!admission || admission()) && observation_epoch_ == epoch && can_replace_tail() &&
                   mission_->released_nodes() == old_released &&
                   mission_->status().steps(mission_->current_index()).move().revision() == revision - 1;
        };
        if (!guard()) co_return false;
    }
    auto proposed = *mission_;
    proposed.extend(revision, move, tail_request);
    if (!tail_request.empty() || move.released_nodes() > old_released) {
        auto update = build_move_update(tracker->order_id(), tracker->sent_update_id() + 1,
                                        move, static_cast<int>(old_released));

        saving_order_ = true;
        const auto queued = co_await save_and_send(update, proposed, std::move(guard));
        saving_order_ = false;
        if (!queued) {
            if (mission_ && mission_->order_needed()) on_mission_changed();
            co_return false;
        }

        mission_->extend(revision, move, tail_request);
        mission_->update_sent(update);
        const auto queued_us = std::chrono::duration_cast<std::chrono::microseconds>(
            queued->time_since_epoch()).count();
        spdlog::info("[{}] mission {}: step {} order {} update {} sent, released {}/{} nodes "
                     "step_attempt={} move_revision={} mqtt_queued_unix_us={}",
                     robot_id_, mission_->mission_id(), mission_->current_step().id(),
                     update.order_id, update.order_update_id, move.released_nodes(), move.nodes_size(),
                     mission_->status().steps(mission_->current_index()).attempts(), revision, queued_us);
    } else {
        checkpoint_pending_ = true;
        const bool ok = co_await persist(checkpoint(proposed));
        checkpoint_pending_ = false;

        if (mission_->done()) {
            on_mission_changed();
            co_return false;
        }
        if (!ok) co_return false;
        mission_->extend(revision, move, tail_request);
    }
    progress = mission_->status().steps(mission_->current_index()).move();
    mission_hub_.publish(mission_->status());
    co_return true;
}
