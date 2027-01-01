#pragma once

#include "fleet_database.pb.h"
#include "fleet_dispatch.pb.h"
#include "planning/MapPlanningContext.hpp"

#include <google/protobuf/timestamp.pb.h>

#include <cstdint>
#include <expected>
#include <optional>
#include <string_view>
#include <utility>
#include <variant>

namespace fleet_control::planning::dispatch {

using Request = std::variant<fms::dispatch::v1::AddMissionRequest, fms::dispatch::v1::ExtendMissionRequest>;

// Protobuf остаётся в адаптере. До установки резерва запрос не доступен для отправки.
class PreparedRequest {
public:
    [[nodiscard]] static std::expected<PreparedRequest, Issue>
    start(const Offers& offers, std::string_view robot, fms::dispatch::v1::AddMissionRequest prototype = {});

    [[nodiscard]] static std::expected<PreparedRequest, Issue>
    update(const Offers& offers, std::string_view robot, const fms::dispatch::v1::GetMissionResponse& current,
           std::uint32_t expected_add_attempt);

    [[nodiscard]] std::expected<fms::database::v1::ControlCommandRecord, Issue> journal(const Ticket& ticket) const;
    [[nodiscard]] MapResult<Request> take(MapPlanningContext& map, const Ticket& ticket,
                                          const fms::database::v1::StoredControlCommand& stored,
                                          snapshots::Milliseconds now);

    // Вызываются владельцем карты для того же запроса, который был передан в транспорт.
    [[nodiscard]] MapResult<Handling> acknowledge(MapPlanningContext& map, const Ticket& ticket,
        const fms::dispatch::v1::AddMissionResponse& reply, snapshots::Milliseconds now);
    [[nodiscard]] MapResult<Handling> acknowledge(MapPlanningContext& map, const Ticket& ticket,
        const fms::dispatch::v1::ExtendMissionResponse& reply, snapshots::Milliseconds now);
    [[nodiscard]] MapResult<Handling> observe(MapPlanningContext& map, const Ticket& ticket,
        std::string_view instance, const fms::v1::MissionStatus& status, snapshots::Milliseconds now);
    [[nodiscard]] fms::dispatch::v1::GetMissionRequest observation_request() const;
    [[nodiscard]] bool acknowledged() const { return acknowledged_; }
    [[nodiscard]] MapResult<Handling> reconcile(MapPlanningContext& map, const Ticket& ticket,
        const fms::dispatch::v1::GetMissionResponse& current, snapshots::Milliseconds now);

private:
    struct StartTimes {
        google::protobuf::Timestamp mission;
        google::protobuf::Timestamp step;
    };

    PreparedRequest(const Offers& offers, Draft draft, Request message, std::uint32_t add_attempt,
                    fms::v1::MoveStep effective)
        : environment_(offers.environment), draft_(std::move(draft)), message_(std::move(message)),
          add_attempt_(add_attempt), effective_(std::move(effective)) {}

    [[nodiscard]] bool matches(const MapPlanningContext& map, const Ticket& ticket) const;
    [[nodiscard]] std::optional<StartTimes> start_times(const fms::v1::MissionStatus& status) const;
    [[nodiscard]] MapResult<Handling> confirm_delivery(MapPlanningContext& map, const Ticket& ticket,
        std::optional<StartTimes> started, snapshots::Milliseconds now);
    [[nodiscard]] MapResult<Handling> report(MapPlanningContext& map, const Ticket& ticket,
        const fms::v1::MissionStatus& status, snapshots::Milliseconds now, RobotReply::Source source) const;

    std::shared_ptr<const traffic_planning_core::PlanningEnvironment> environment_;
    Draft draft_;
    Request message_;
    std::uint32_t add_attempt_;
    fms::v1::MoveStep effective_;
    Ticket sent_;
    std::optional<StartTimes> started_;
    std::optional<fms::v1::MissionStatus> early_status_;
    bool acknowledged_{};
};

} // namespace fleet_control::planning::dispatch
