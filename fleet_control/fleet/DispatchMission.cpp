#include "fleet/DispatchMission.hpp"

#include "fleet/DispatchRoute.hpp"
#include "missions/MissionLoads.hpp"

#include <google/protobuf/util/json_util.h>

namespace fleet_control::planning::dispatch {
namespace {

namespace api = fms::v1;

bool append_actions(api::RouteNode& node, const nlohmann::json& actions) {
    if (!actions.is_array()) return false;
    for (const auto& source : actions) {
        auto* action = node.add_actions();
        action->set_action_type(source.at("actionType").get<std::string>());
        if (source.contains("actionId")) action->set_action_id(source.at("actionId").get<std::string>());
        api::BlockingType blocking{};
        if (!api::BlockingType_Parse("BLOCKING_TYPE_" + source.value("blockingType", std::string{"HARD"}), &blocking))
            return false;
        action->set_blocking_type(blocking);
        if (source.contains("descriptor")) action->set_descriptor_(source.at("descriptor").get<std::string>());
        if (!source.contains("actionParameters")) continue;
        const auto& fields = source.at("actionParameters");
        if (!fields.is_array()) return false;
        for (const auto& field : fields) {
            auto* parameter = action->add_parameters();
            parameter->set_key(field.at("key").get<std::string>());
            if (!google::protobuf::util::JsonStringToMessage(field.at("value").dump(), parameter->mutable_value()).ok())
                return false;
        }
    }
    return true;
}

} // namespace

std::expected<PreparedRequest, Issue>
prepare_start(const Offers& offers, const Mission& job, const robot::RobotProfile& profile,
              const robot::RobotObservation& observation, std::uint32_t add_attempt,
              traffic_planning_core::GroupSearchOptions options) {
    const auto selected = offers.commands.find(job.robot_id);
    if (!offers.environment || selected == offers.commands.end() || !selected->second ||
        job.map_id != offers.environment->id.map_id || job.robot_id != profile.identity.robot_id ||
        job.state != "ASSIGNED" || job.current_step) return std::unexpected(Issue::WrongAssignment);
    const auto& start = *selected->second;
    const auto& request = start.binding.mission;
    if (job.id != request.mission_id || job.steps.size() != request.requirements.steps.size() ||
        job.queued_at() != request.queued_at.time_since_epoch().count()) return std::unexpected(Issue::WrongAssignment);
    const auto legs = assignment::forecast_steps(*offers.environment, start.binding, start.next,
                                                  profile, observation, options);
    if (!legs) return std::unexpected(Issue::WrongRoute);

    fms::dispatch::v1::AddMissionRequest prototype;
    prototype.set_attempt(add_attempt);
    for (std::size_t i = 0; i < job.steps.size(); ++i) {
        const auto& source = job.steps[i];
        if (source.node_id != request.requirements.steps[i].target_id) return std::unexpected(Issue::WrongAssignment);
        auto* item = prototype.mutable_mission()->add_nodes();
        item->set_id(assignment::Step{i}.id());
        item->set_name(source.node_id);
        if (source.exchange_pick) {
            if (!i || !legs->at(i).edges.empty() || legs->at(i - 1).arrival != legs->at(i).arrival)
                return std::unexpected(Issue::WrongRoute);
            item->set_after_drop_load_id(std::string(mission_loads::load_id(job.steps[i - 1].actions.at(0))));
        }
        auto* move = item->mutable_move();
        if (i == 0) {
            // Полный первый путь берётся только из подтверждённого предложения карты.
            move->add_nodes()->set_node_id(legs->front().arrival);
        } else {
            auto forecast = route::future(*offers.environment, legs->at(i), start.next.start_position_tolerance_m);
            if (!forecast) return std::unexpected(forecast.error());
            *move = std::move(*forecast);
        }
        try {
            if (!append_actions(*move->mutable_nodes(move->nodes_size() - 1), source.actions))
                return std::unexpected(Issue::UnsupportedAction);
        } catch (const nlohmann::json::exception&) {
            return std::unexpected(Issue::UnsupportedAction);
        }
    }
    return PreparedRequest::start(offers, job.robot_id, std::move(prototype));
}

} // namespace fleet_control::planning::dispatch
