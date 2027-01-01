#include "services/ServiceMissions.hpp"

namespace fleet_control::planning::service {

boost::asio::awaitable<std::vector<grpc::Status>>
persist(std::shared_ptr<ServiceSchedule> schedule, MissionStore& missions, std::vector<Mission> jobs) {
    std::vector<grpc::Status> results;
    for (auto& job : jobs) {
        missions.identify_map(job);
        auto status = co_await missions.create(job, [owner = std::weak_ptr{schedule}](const Mission& missing) {
            if (const auto active = owner.lock()) active->creation_failed(missing);
        });
        // Тайм-аут не доказывает отсутствие документа. Его сверяет MissionStore.
        if (status.error_code() == grpc::StatusCode::INVALID_ARGUMENT && !missions.known(job.id))
            schedule->creation_failed(job);
        results.push_back(std::move(status));
    }
    co_return results;
}

assignment::Deferred synchronize(ServiceSchedule& schedule, MapPlanningContext& map,
                                  const requirements::Stations& rules, MissionStore& missions, runtime::Clock clock) {
    const auto& catalog = missions.catalog();
    auto gate = schedule.gate(map, catalog, rules, clock);
    // changed удаляет завершённую запись. Между проверкой и отменой поток Control не уступаем.
    std::vector<std::string> ids;
    for (const auto* job : catalog.services_on(map.environment().id.map_id)) ids.push_back(job->id);
    for (const auto& id : ids) {
        auto* job = missions.find(id);
        if (job && !gate(*job) && schedule.withdraw(map, *job, clock()))
            missions.changed(*job, "SERVICE_NO_LONGER_NEEDED");
    }
    return assignment::synchronize(map, rules, catalog,
        [&missions](const auto& decisions) { return missions.bind(decisions); }, std::move(gate));
}

} // namespace fleet_control::planning::service
