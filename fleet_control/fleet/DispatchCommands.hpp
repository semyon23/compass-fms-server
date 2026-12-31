#pragma once

#include "fleet_dispatch.pb.h"
#include "planning/MapPlanningContext.hpp"

#include <cstdint>
#include <expected>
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

    [[nodiscard]] MapResult<Request> take(MapPlanningContext& map, const Ticket& ticket,
                                          snapshots::Milliseconds now) const;

private:
    PreparedRequest(const Offers& offers, Draft draft, Request message)
        : environment_(offers.environment), draft_(std::move(draft)), message_(std::move(message)) {}

    std::shared_ptr<const traffic_planning_core::PlanningEnvironment> environment_;
    Draft draft_;
    Request message_;
};

} // namespace fleet_control::planning::dispatch
