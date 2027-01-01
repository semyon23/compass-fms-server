#include "AvailabilityTracker.hpp"

#include <boost/asio/as_tuple.hpp>
#include <boost/asio/co_spawn.hpp>
#include <boost/asio/use_awaitable.hpp>
#include <google/protobuf/util/message_differencer.h>
#include <spdlog/spdlog.h>
#include <google/protobuf/util/time_util.h>

#include "fleet/Availability.hpp"
#include "fleet/PlanningFleet.hpp"
#include "fleet/PlanningObservations.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace dbv1 = fms::database::v1;
using Registry = dbv1::RobotRegistry::Stub;

namespace {

std::string describe(const dbv1::RobotAvailability& availability) {
    std::string text = dbv1::AvailabilityState_Name(availability.state()).substr(sizeof("AVAILABILITY_STATE_") - 1);
    for (int i = 0; i < availability.reasons_size(); ++i) {
        text += (i == 0 ? " (" : ", ") + availability.reasons(i).code();
    }
    return availability.reasons_size() > 0 ? text + ")" : text;
}

}  // namespace

AvailabilityTracker::AvailabilityTracker(asio::io_context& io_context, Services& services, Locate locate,
                                         fleet_control::planning::PlanningFleet& planning,
                                         double low_battery_percent, double traffic_margin, std::chrono::milliseconds state_timeout)
    : io_context_(io_context),
      services_(services),
      locate_(std::move(locate)),
      planning_(planning),
      low_battery_percent_(low_battery_percent),
      traffic_margin_(traffic_margin),
      state_timeout_(state_timeout),
      wakeup_(io_context, 1),
      retry_timer_(io_context) {}

void AvailabilityTracker::start() {
    asio::co_spawn(io_context_, write_loop(), [](std::exception_ptr error) {
        if (!error) return;
        try {
            std::rethrow_exception(error);
        } catch (const std::exception& e) {
            spdlog::error("[availability] writer failed: {}", e.what());
        }
    });
}

void AvailabilityTracker::stop() {
    stopped_ = true;
    wakeup_.close();
    retry_timer_.cancel();
}

// ==================================================================== входы

void AvailabilityTracker::on_status(const fms::v1::RobotStatus& status) {
    Robot& robot = robots_[status.robot_id()];
    if (robot.status_from_stream && robot.traffic_epoch == traffic_epoch_ && robot.status &&
        fleet_control::planning::snapshots::older_reading(status, *robot.status)) return;
    const std::optional<fms::v1::RobotStatus> before = robot.status;
    robot.status = status;
    robot.status_from_stream = true;
    robot.traffic_epoch = traffic_epoch_;
    planning_.status(status);
    if (on_status_change && !robot.deleting) {
        on_status_change(status.robot_id(), before ? &*before : nullptr, status);
    }
    update(status.robot_id());
}

void AvailabilityTracker::on_robot(const dbv1::RobotRecord& record) {
    const std::string& robot_id = record.spec().robot_id();
    ++roster_revision_;
    planning_.registered(record.spec());
    Robot& robot = robots_[robot_id];
    robot.deleting = record.spec().lifecycle() == dbv1::ROBOT_LIFECYCLE_PENDING_DELETE;
    if (!robot.status_from_stream && record.has_status()) {
        robot.status = record.status();
    }
    update(robot_id);
}

void AvailabilityTracker::set_deleting(const std::string& robot_id) {
    ++roster_revision_;
    planning_.exclude(robot_id);
    robots_[robot_id].deleting = true;
    update(robot_id);
    if (on_robot_removed) on_robot_removed(robot_id);   // M-5: тревоги удаляемого — снять и подтвердить
}

void AvailabilityTracker::set_traffic_registry_ready(bool ready) {
    planning_.registry_ready(ready);
    if (traffic_registry_ready_ == ready) return;
    traffic_registry_ready_ = ready;
    if (on_traffic_epoch) on_traffic_epoch();
}

void AvailabilityTracker::set_traffic_instance(const std::string& instance) {
    ++roster_revision_;
    planning_.open_stream(instance);
    traffic_instance_ = instance;
    robot_epoch_ = 0;
    ++traffic_epoch_;
    if (on_traffic_epoch) on_traffic_epoch();
}

void AvailabilityTracker::set_dispatch_connected(bool connected) {
    if (on_dispatch) on_dispatch(connected);
    if (dispatch_connected_ != connected && on_traffic_epoch) on_traffic_epoch();
    dispatch_connected_ = connected;

    if (!connected) {
        traffic_registry_ready_ = false;
    }

    for (auto& [robot_id, robot] : robots_) {
        if (!connected) {
            robot.status_from_stream = false;   // статусы устарели; после переподключения придёт свежий снимок
        }
        update(robot_id);
    }
}

void AvailabilityTracker::recompute_all() {
    for (const auto& [robot_id, robot] : robots_) {
        update(robot_id);   // пишет только изменившиеся
    }
}

void AvailabilityTracker::keep_only(const std::set<std::string>& robot_ids) {
    planning_.keep_only(robot_ids);
    std::erase_if(robots_, [&](const auto& item) { return !robot_ids.contains(item.first); });
    std::erase_if(current_, [&](const auto& item) { return !robot_ids.contains(item.first); });
    std::erase_if(pending_, [&](const auto& item) { return !robot_ids.contains(item.first); });
    if (on_keep_only) on_keep_only(robot_ids);
}

void AvailabilityTracker::remove(const std::string& robot_id) {
    ++roster_revision_;
    planning_.exclude(robot_id);
    robots_.erase(robot_id);
    current_.erase(robot_id);
    pending_.erase(robot_id);   // в базе робота уже нет или вот-вот не будет — писать нечего
    if (on_robot_removed) on_robot_removed(robot_id);
}

std::vector<AvailabilityTracker::IdleRobot> AvailabilityTracker::idle_robots() const {
    std::vector<IdleRobot> idle;
    for (const auto& [robot_id, availability] : current_) {
        if (availability.state() != dbv1::AVAILABILITY_STATE_IDLE) {
            continue;
        }
        auto robot = robots_.find(robot_id);
        if (robot == robots_.end() || !live_status(robot_id) || !robot->second.status->has_pose() ||
            robot->second.status->driving() || !robot->second.status->observed_order().idle()) {
            continue;   // IDLE без позы не бывает, но не полагаемся
        }
        const auto& status = *robot->second.status;
        idle.push_back({robot_id, status.pose().map_id(), status.last_node_id()});
    }
    return idle;
}

// ==================================================================== расчёт и запись

void AvailabilityTracker::update(const std::string& robot_id) {
    const Robot& robot = robots_[robot_id];
    dbv1::RobotAvailability availability;
    if (robot.deleting) {
        availability.set_state(dbv1::AVAILABILITY_STATE_DELETING);
    } else if (!dispatch_connected_) {
        availability.set_state(dbv1::AVAILABILITY_STATE_OFFLINE);
        auto* reason = availability.add_reasons();
        reason->set_code("DISPATCH_UNAVAILABLE");
        reason->set_message("fms has no connection to fleet_dispatch");
    } else {
        const auto* status = robot.status ? &*robot.status : nullptr;
        const MapLocation position = status && status->has_pose()
            ? locate_(status->pose().map_id(), status->last_node_id())
            : MapLocation{std::unexpected(LocationIssue::UnknownMap)};
        availability = availability_of(status, low_battery_percent_, position);
    }

    planning_.availability(robot_id, availability);
    auto it = current_.find(robot_id);
    if (it != current_.end() && google::protobuf::util::MessageDifferencer::Equals(it->second, availability)) {
        return;   // не изменилась — писать нечего
    }

    if (on_availability) {
        on_availability(robot_id, it == current_.end() ? nullptr : &it->second, availability);
    }

    spdlog::info("[availability] {}: {}", robot_id, describe(availability));
    current_[robot_id] = availability;
    pending_[robot_id] = availability;
    wakeup_.try_send(boost::system::error_code{});   // false — сигнал уже лежит
    if (availability.state() == dbv1::AVAILABILITY_STATE_IDLE && on_idle) {
        on_idle();
    }
}

asio::awaitable<void> AvailabilityTracker::write_loop() {
    while (!stopped_) {
        if (pending_.empty()) {
            auto [ec] = co_await wakeup_.async_receive(asio::as_tuple(asio::use_awaitable));
            if (ec) {
                break;   // stop()
            }
            continue;
        }

        auto batch = std::move(pending_);
        pending_.clear();
        bool retry = false;
        for (auto& [robot_id, availability] : batch) {
            dbv1::SaveRobotAvailabilityRequest request;
            request.set_robot_id(robot_id);
            *request.mutable_availability() = availability;
            dbv1::SaveRobotAvailabilityResponse response;
            grpc::Status status =
                co_await services_.call<&Registry::PrepareAsyncSaveRobotAvailability>(*services_.registry, request, response);

            if (status.error_code() == grpc::StatusCode::UNAVAILABLE ||
                status.error_code() == grpc::StatusCode::DEADLINE_EXCEEDED) {
                pending_.try_emplace(robot_id, std::move(availability));   // за это время могла прийти новее — она важнее
                retry = true;
            } else if (!status.ok() && status.error_code() != grpc::StatusCode::NOT_FOUND) {   // NOT_FOUND: робот удалён
                spdlog::warn("[availability] {} not saved: {}", robot_id, status.error_message());
            }
        }

        if (retry && !stopped_) {
            retry_timer_.expires_after(std::chrono::seconds(2));
            co_await retry_timer_.async_wait(asio::as_tuple(asio::use_awaitable));
        }
    }
}

const fms::v1::RobotStatus* AvailabilityTracker::live_status(const std::string& id) const {
    const auto it = robots_.find(id);
    if (!dispatch_connected_ || it == robots_.end() || it->second.deleting ||
        !it->second.status_from_stream || !it->second.status) return nullptr;
    const auto& s = *it->second.status;
    if (s.connection() != fms::v1::CONNECTION_STATE_ONLINE || !s.has_observed_order() || !s.has_last_state_at())
        return nullptr;
    using google::protobuf::util::TimeUtil;
    const auto age_ms = TimeUtil::TimestampToMilliseconds(TimeUtil::GetCurrentTime()) -
                        TimeUtil::TimestampToMilliseconds(s.last_state_at());
    return age_ms >= -2000 && age_ms < state_timeout_.count() ? &s : nullptr;
}

const fms::v1::RobotStatus* AvailabilityTracker::live_status(const std::string& id, const std::string& instance) const {
    const auto it = robots_.find(id);
    if (instance.empty() || instance != traffic_instance_ || it == robots_.end() ||
        it->second.traffic_epoch != traffic_epoch_) return nullptr;
    return live_status(id);
}

bool AvailabilityTracker::assessment_fleet_ready() const {
    if (traffic_instance_.empty() || !traffic_inventory_ready()) return false;
    for (const auto& [id, robot] : robots_)
        if (robot.traffic_epoch != traffic_epoch_) return false;
    return true;
}

bool AvailabilityTracker::traffic_inventory_ready() const {
    if (!dispatch_connected_ || !traffic_registry_ready_) {
        return false;
    }

    for (const auto& [id, robot] : robots_) {
        if (!robot.status || !robot.status_from_stream) {
            return false;
        }
    }

    return true;
}

std::vector<traffic::TrafficOccupant> AvailabilityTracker::traffic_occupants() const {
    std::vector<traffic::TrafficOccupant> result;
    result.reserve(robots_.size());

    for (const auto& [id, robot] : robots_) {
        traffic::TrafficOccupant item;
        item.robot = id;
        item.radius.reset();

        if (robot.status && robot.status_from_stream) {
            const auto& status = *robot.status;
            const auto* live = live_status(id);

            if (status.has_pose()) {
                item.map = status.pose().map_id();
            }
            if (status.has_traffic_body_radius() && std::isfinite(status.traffic_body_radius()) &&
                status.traffic_body_radius() > 0) {
                item.radius = std::max(status.traffic_body_radius(), status.traffic_load_radius()) + traffic_margin_;
            }
            // Снимок из БД и позиция для отрисовки не подтверждают выход корпуса из проезда.
            if (live && live->has_pose() && live->localized() &&
                std::isfinite(live->pose().x()) && std::isfinite(live->pose().y())) {
                item.pose.emplace(traffic::ObservedTrafficPose{live->pose().x(), live->pose().y(),
                    live->observed_order().order_id(), live->observed_order().node_sequence()});
            }

            item.node = status.last_node_id();
            const auto point = locate_(item.map, item.node);
            item.stationary = live && status.observed_order().idle() && point && stopped_at(status, *point);
            item.has_mission = !status.mission_id().empty();
        }

        result.push_back(std::move(item));
    }

    return result;
}
