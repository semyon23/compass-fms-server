#pragma once

#include "assignment/ServiceSchedule.hpp"
#include "missions/MissionStore.hpp"

namespace fleet_control::planning::service {

// Запись выполняется в Control после reserve. Владельца карты удерживаем до ответа Database.
[[nodiscard]] boost::asio::awaitable<std::vector<grpc::Status>>
persist(std::shared_ptr<ServiceSchedule> schedule, MissionStore& missions, std::vector<Mission> jobs);

[[nodiscard]] assignment::Deferred synchronize(ServiceSchedule& schedule, MapPlanningContext& map,
                                                 const requirements::Stations& rules, MissionStore& missions,
                                                 runtime::Clock clock);

} // namespace fleet_control::planning::service
