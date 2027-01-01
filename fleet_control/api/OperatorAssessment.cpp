#include "api/OperatorApi.hpp"
#include "api/ApiCommon.hpp"
#include "fleet/RobotMapPolicy.hpp"
#include "fleet/PlanningObservations.hpp"
#include "maps/PlanningMaps.hpp"

#include <google/protobuf/util/time_util.h>
#include <nlohmann/json.hpp>
#include <chrono>
#include <format>

namespace fleet_control::planning::api {
namespace {

using nlohmann::json;

bool matches_planning(const MapPlanningContext& map, const fms::v1::RobotStatus& status,
                      const std::string& instance, MissionStore& missions) {
    const auto* seen = map.observation(status.robot_id());
    const auto& order = status.observed_order();
    if (!seen || seen->state.stamp.session.dispatch_instance != instance ||
        seen->state.stamp.session.observation_epoch != order.sample().observation_epoch() ||
        seen->state.stamp.header_id != order.sample().header_id() ||
        seen->state.facts.order_id != order.order_id() || seen->state.facts.order_update != order.update_id() ||
        seen->state.facts.node_sequence != order.node_sequence()) return false;
    const auto* binding = map.binding(status.robot_id());
    if (!binding) return status.mission_id().empty() && !order.sample().route_pending();
    const auto* job = missions.find(binding->mission.mission_id);
    return job && job->robot_id == status.robot_id() && job->state == "RUNNING" && job->id == status.mission_id();
}

json permission(const std::string& code) {
    return {{"allowed", code.empty()}, {"reasonCode", code.empty() ? json(nullptr) : json(code)}};
}

} // namespace

OperatorApi::Assessment OperatorApi::assess(const std::string& robot) const {
    Assessment result;
    result.registration = fleet_.registration(robot);
    result.dispatch = fleet_.traffic_instance();
    const auto* spec = fleet_.operator_spec(robot);
    if (spec) result.map = spec->assigned_map_id();
    result.map_instance = maps_.instance(result.map);
    if (const auto* published = maps_.find(result.map)) result.version = published->version;
    const auto* context = planning_.context(result.map);
    const auto review = context ? context->robot_review(robot) : MapPlanningContext::RobotReview{};
    if (review.interruption)
        result.recovery = std::format("{}/{}/{}/{}", instance_, result.map_instance, result.registration,
                                      review.interruption->loss.source.sequence);

    OperatorFacts facts;
    facts.online = fleet_.online(robot);
    facts.working_map = context && maps_.active(result.map) && !maps_.editing(result.map) &&
                        !maps_.uncertain(result.map) && !result.map_instance.empty();
    facts.recovering = context && context->recovering(robot);
    facts.mismatch = review.mismatch;
    facts.synchronized = context && context->inventory_ready() && !context->has_replacement() &&
                         !review.protected_execution && fleet_.traffic_inventory_ready();
    const auto* status = fleet_.live_status(robot, result.dispatch);
    facts.fresh = spec && status && status->observed_order().has_sample() && robot_map::after_assignment(*spec, *status);
    if (facts.fresh) {
        const auto& sample = status->observed_order().sample();
        result.epoch = sample.observation_epoch();
        result.header = sample.header_id();
        result.received = google::protobuf::util::TimeUtil::ToString(status->last_state_at());
        facts.paused = status->paused();
        facts.localized = status->localized() && status->pose().map_id() == result.map;
        if (facts.localized && !review.verified) facts.synchronized = false;
        facts.busy = robot_map::busy(*status) || !status->observed_order().idle() || sample.vx() != 0. ||
                     sample.vy() != 0. || sample.omega() != 0. || !missions_.operator_available(robot) ||
                     (context && context->binding(robot));
        if (context && facts.recovering && status->last_node_id().empty() && context->inputs_available() &&
            fleet_.traffic_inventory_ready() && !snapshots::motion_blocked_except_pause(*status)) {
            using google::protobuf::util::TimeUtil;
            const snapshots::StateStamp stamp{{result.dispatch, sample.observation_epoch()}, sample.header_id(),
                snapshots::WallTime{snapshots::Milliseconds{TimeUtil::TimestampToMilliseconds(status->last_state_at())}},
                result.registration};
            facts.initial_position = context->initial_position_ready(
                robot, stamp, std::chrono::floor<snapshots::Milliseconds>(std::chrono::system_clock::now()));
        }
        facts.safe_to_resume = context && context->inputs_available() && review.verified &&
                               fleet_.permits_motion(robot, result.map) && !snapshots::motion_blocked_except_pause(*status) &&
                               matches_planning(*context, *status, result.dispatch, missions_);
    }
    result.decision = decide_operator_actions(facts);
    result.id = std::format("{}/{}/{}/{}/{}/{}/{}/{}", instance_, result.registration, result.map_instance,
                            result.version, result.dispatch, result.epoch, result.recovery, result.decision.stage);
    if (facts.fresh)
        result.id += std::format("/{}/{}/{}", status->mission_id(), status->observed_order().order_id(),
                                 status->observed_order().update_id());
    return result;
}

asio::awaitable<HttpResponse> OperatorApi::recovery(const HttpRequest& req, std::string robot) {
    const auto view = assess(robot);
    if (view.registration.empty())
        co_return error_response(req, http::status::not_found, "NOT_FOUND", "Robot not registered");
    if (query_param(req, "expectedRegistrationId").value_or(view.registration) != view.registration)
        co_return error_response(req, http::status::conflict, "REGISTRATION_CHANGED", "Reload the robot");
    const auto& decision = view.decision;
    const json body{{"robotId", robot}, {"registrationId", view.registration}, {"assessmentId", view.id},
                    {"recoveryId", view.recovery.empty() ? json(nullptr) : json(view.recovery)},
                    {"stage", decision.stage}, {"fresh", view.header.has_value()},
                    {"lastStateAt", view.header ? json(view.received) : json(nullptr)},
                    {"headerId", view.header ? json(*view.header) : json(nullptr)},
                    {"mapId", view.map.empty() ? json(nullptr) : json(view.map)},
                    {"mapInstanceId", view.map_instance.empty() ? json(nullptr) : json(view.map_instance)},
                    {"mapVersion", view.version ? json(view.version) : json(nullptr)},
                    {"actions", {{"pause", permission(decision.pause)}, {"resume", permission(decision.resume)},
                                 {"position", permission(decision.position)}}}};
    auto response = json_response(req, http::status::ok, body.dump());
    response.set(http::field::cache_control, "no-store");
    co_return response;
}

} // namespace fleet_control::planning::api
