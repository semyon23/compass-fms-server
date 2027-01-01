#pragma once

#include "fleet/CommandChannel.hpp"
#include "missions/Mission.hpp"
#include "services/Services.hpp"

#include <boost/asio/any_io_executor.hpp>
#include <boost/asio/io_context.hpp>

namespace fleet_control::planning::dispatch {

struct StartInput {
    Mission mission;
    robot::RobotProfile profile;
    robot::RobotObservation observation;
    runtime::Search search;
};

using StartLookup = std::function<std::optional<StartInput>(const Command&)>;

// Сервисы и оба исполнителя принадлежат Control. После остановки приёма дождаться корутин и пула.
[[nodiscard]] Transport planning_transport(Services& services, boost::asio::io_context& control,
                                            boost::asio::any_io_executor worker, StartLookup lookup);

// Передавать команды и получать State через одного владельца карты.
[[nodiscard]] CommandChannel map_channel(runtime::PlanningRuntime& runtime, std::string map_id,
                                         runtime::Clock clock, AdmissionLookup access,
                                         Reply<DeliveryEvent> report, Transport transport);

using MissionStream = agrpc::ClientRPC<&fms::dispatch::v1::FleetDispatch::Stub::PrepareAsyncStreamMissionStatus>;
using MissionUpdate = std::function<void(const std::string&, const fms::dispatch::v1::MissionStatusUpdate&)>;

// Одна подписка на все карты. Владелец отменяет через stream.context().TryCancel().
// Новый снимок и разрыв потока обрабатывает владелец восстановления.
boost::asio::awaitable<grpc::Status> watch_missions(Services& services, MissionStream& stream, MissionUpdate receive);

} // namespace fleet_control::planning::dispatch
