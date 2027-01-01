#include "api/TrafficApi.hpp"
#include "api/ApiCommon.hpp"
#include "api/TrafficJson.hpp"
#include "api/PlanningMetricsJson.hpp"
#include "missions/MissionStore.hpp"

#include <boost/uuid/random_generator.hpp>
#include <boost/uuid/uuid_io.hpp>
#include <charconv>

namespace fleet_control::planning::api {

TrafficApi::TrafficApi(MapStore& maps, PlanningMaps& planning, PlanningFleet& fleet, const MissionStore& missions,
                       ReadServices services, PlanningFleet::Clock now,
                       snapshots::Milliseconds timeout, ApiRouter& router)
    : maps_(maps), planning_(planning), fleet_(fleet), missions_(missions),
      services_(std::move(services)), now_(std::move(now)), timeout_(timeout),
      instance_(boost::uuids::to_string(boost::uuids::random_generator{}())) {
    router.add_route(http::verb::get, "/api/fms/traffic",
                     [this](const HttpRequest& req, const PathParams&) { return read(req, View::Traffic); });
    router.add_route(http::verb::get, "/api/fms/planning/metrics",
                     [this](const HttpRequest& req, const PathParams&) { return read(req, View::Metrics); });
}

asio::awaitable<HttpResponse> TrafficApi::read(const HttpRequest& req, View view) {
    const auto id = query_param(req, "mapId").value_or("");
    if (!valid_id(id))
        co_return error_response(req, http::status::bad_request, "INVALID_INPUT", "A valid mapId is required");
    if (!maps_.loaded() || maps_.uncertain(id) || maps_.editing(id))
        co_return error_response(req, http::status::service_unavailable, "UNAVAILABLE", "Map is being synchronized");
    if (!maps_.find(id))
        co_return error_response(req, http::status::not_found, "MAP_NOT_FOUND", "Map not found");
    const auto instance = maps_.instance(id);
    const auto app = maps_.application(id);
    const auto* context = planning_.context(id);
    if (!context || !app.active || instance.empty())
        co_return error_response(req, http::status::service_unavailable, "MAP_NOT_ACTIVE", "No active map");
    if (query_param(req, "expectedMapInstanceId").value_or(instance) != instance)
        co_return error_response(req, http::status::conflict, "INVALID_STATE", "Map was replaced");
    if (const auto expected = query_param(req, "expectedMapVersion")) {
        std::uint64_t version{};
        const auto* end = expected->data() + expected->size();
        const auto parsed = std::from_chars(expected->data(), end, version);
        if (parsed.ec != std::errc{} || parsed.ptr != end || !version)
            co_return error_response(req, http::status::bad_request, "INVALID_INPUT", "Invalid map version");
        if (version != app.active->id.map_version)
            co_return error_response(req, http::status::conflict, "VERSION_CONFLICT", "Active map version changed");
    }
    if (view == View::Metrics) {
        const auto query = metrics_query(query_param(req, "from"), query_param(req, "to"), query_param(req, "cycleId"));
        if (!query)
            co_return error_response(req, http::status::bad_request, "INVALID_INPUT", "Invalid period or cycleId");
        if (query_param(req, "expectedInstanceId").value_or(instance_) != instance_ ||
            context->environment().id != app.active->id)
            co_return error_response(req, http::status::conflict, "INVALID_STATE", "Planning context changed");
        auto data = planning_metrics(context->timeline(), context->environment().id, *query, now_().wall);
        if (query->cycle && data.at("cycle").is_null())
            co_return error_response(req, http::status::not_found, "CYCLE_NOT_FOUND", "Cycle outside available data");
        data["instanceId"] = instance_;
        data["mapInstanceId"] = instance;
        auto response = json_response(req, http::status::ok, data.dump());
        response.set(http::field::cache_control, "no-store");
        co_return response;
    }
    // Один проход по потоку Control без приостановки между чтением карты и реестра.
    TrafficSnapshot snapshot{instance_, ++revision_, instance, now_(), timeout_, context->traffic_frame(),
                             fleet_.traffic_roster(id)};
    for (const auto& [robot, journey] : snapshot.frame.journeys) {
        const auto* job = missions_.catalog().latest(journey.mission);
        const auto member = snapshot.roster.members.find(robot);
        if (!job || job->map_id != id || job->robot_id != robot || job->trace.map_instance != instance ||
            member == snapshot.roster.members.end() || job->trace.registration.empty() ||
            job->trace.registration != member->second.registration || job->trace.attempt_id.empty()) continue;
        snapshot.attempts.emplace(journey.mission, job->trace.attempt_id);
    }
    snapshot.services = services_(id, snapshot.captured);
    if (const auto* rules = planning_.stations(snapshot.frame.environment->id)) snapshot.station_rules = *rules;
    else snapshot.services.reconciled = false;
    collect_visits(snapshot, missions_.catalog().active_on(id), missions_.loaded());
    auto response = json_response(req, http::status::ok, traffic_json(snapshot).dump());
    response.set(http::field::cache_control, "no-store");
    co_return response;
}

} // namespace fleet_control::planning::api
