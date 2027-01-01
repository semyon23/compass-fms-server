#include "RouteApi.hpp"
#include <nlohmann/json.hpp>
#include <utility>

RouteApi::RouteApi(Read read, Assess assess, ApiRouter& router)
    : read_(std::move(read)), assess_(std::move(assess)) {
    router.add_route(http::verb::get, "/api/fms/routes/recovery-assessment",
        [this](const HttpRequest& req, const PathParams&) -> asio::awaitable<HttpResponse> {
            const auto mission = query_param(req, "missionId").value_or("");
            const auto robot = query_param(req, "robotId").value_or("");
            if (mission.empty() || robot.empty())
                co_return error_response(req, http::status::bad_request, "INVALID_INPUT",
                                         "missionId and robotId are required");
            const auto answer = assess_(mission, robot);
            nlohmann::json body = {{"granted", answer.granted}, {"reason", answer.reason},
                                   {"reasonCode", answer.reason_code.empty() ? nlohmann::json(nullptr)
                                                                               : nlohmann::json(answer.reason_code)},
                                   {"instanceId", answer.instance}, {"revision", answer.revision}};
            auto response = json_response(req, http::status::ok, body.dump());
            response.set(http::field::cache_control, "no-store");
            co_return response;
        });
    router.add_route(http::verb::get, "/api/fms/routes",
        [this](const HttpRequest& req, const PathParams&) { return list(req); });
}

asio::awaitable<HttpResponse> RouteApi::list(const HttpRequest& req) {
    const std::string map_id = query_param(req, "mapId").value_or("");

    nlohmann::json items = nlohmann::json::array();
    for (const auto& route : read_(map_id)) {
        items.push_back({
            {"robotId", route.robot_id},
            {"mapId", route.map_id},
            {"mapVersion", route.map_version},
            {"mapInstanceId", route.map_instance_id.empty() ? nlohmann::json(nullptr) : nlohmann::json(route.map_instance_id)},
            {"registrationId", route.registration_id.empty() ? nlohmann::json(nullptr) : nlohmann::json(route.registration_id)},
            {"missionId", route.mission_id},
            {"stepIndex", route.step_index},
            {"progressSource", route.progress_source},
            {"released", {{"nodes", route.nodes}, {"edges", route.edges}}},
            {"planned", {{"nodes", route.planned_nodes}, {"edges", route.planned_edges}}},
            {"goals", route.goals},
            {"nextMissionId", route.next_mission_id.empty() ? nlohmann::json(nullptr)
                                                            : nlohmann::json(route.next_mission_id)},
        });
    }
    co_return json_response(req, http::status::ok, nlohmann::json{{"items", items}}.dump());
}
