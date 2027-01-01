#include "planning/assignment/Itinerary.hpp"

#include "traffic_planning_core/TrafficPlanner.hpp"

#include <algorithm>
#include <map>
#include <utility>

namespace fleet_control::planning::assignment {
namespace {

namespace traffic = traffic_planning_core;
namespace mission = mission_planning_core;
using Layer = std::map<std::string, Leg>;

bool project(std::vector<robot::ObservedLoad>& loads, const mission::MissionStep& step) {
    for (const auto& operation : step.load_operations) {
        const auto& expected = operation.load;
        if (operation.action == mission::LoadAction::Pick) {
            loads.push_back({expected, {}});
            continue;
        }
        const auto matches = [&](const robot::ObservedLoad& load) {
            const auto& actual = load.cargo;
            return (expected.load_id.empty() || actual.load_id == expected.load_id) &&
                   (expected.load_type.empty() || actual.load_type == expected.load_type) &&
                   (!expected.position || actual.position == expected.position);
        };
        if (std::ranges::count_if(loads, matches) != 1) return false;
        loads.erase(std::ranges::find_if(loads, matches));
    }
    return true;
}

std::optional<Leg> forecast(const traffic::PlanningEnvironment& environment, const Binding& binding,
                            double tolerance, traffic::RobotState robot, const std::string& origin,
                            const mission::Candidate& goal, traffic::GroupSearchOptions options) {
    if (origin == goal.arrival_node_id) return Leg{origin, origin, {}, {}};
    const auto& graph = environment.network();
    const auto node = graph.nodes.find(origin);
    if (node == graph.nodes.end()) return {};
    // У будущего участка собственный снимок на момент старта. Время в нём не продвигается.
    constexpr traffic::Milliseconds observation_lifetime{1};
    robot.node_id = origin;
    robot.stationary = traffic::StationaryObservation{1, {}, observation_lifetime, node->second.point.position};
    traffic::PlanningSnapshot snapshot;
    snapshot.id = binding.source;
    snapshot.robots.push_back(std::move(robot));
    const auto timing = traffic::RoutingWindow::for_route(binding.waiting_allowance, traffic::StopContext{}, tolerance);
    snapshot.movements.push_back({goal.mission_id, goal.robot_id, goal.target_id, timing,
                                  traffic::MissionPriority::Normal, goal.arrival_node_id});

    // В изолированной копии нужны маршрут и ограничения скорости. Резервы этого расчёта не применяем.
    const auto result = traffic::TrafficPlanner{}.plan({environment, snapshot, {}, {}, options,
                                                        traffic::AdmissionOptions{}});
    if (!result || result->plans.size() != 1) return {};
    const auto& plan = result->plans.front();
    if (plan.decision != traffic::Decision::Start || plan.origin != origin || plan.edges.empty() ||
        graph.edges.at(plan.edges.back()).edge.to != goal.arrival_node_id) return {};
    Leg leg{origin, goal.arrival_node_id, plan.edges, plan.speed_limits_mps};
    leg.limits_mps.insert(leg.limits_mps.end(), plan.horizon_speed_limits_mps.begin(),
                          plan.horizon_speed_limits_mps.end());
    if (leg.edges.size() != leg.limits_mps.size()) return {};
    return leg;
}

const std::string& approach(const std::vector<Layer>& layers, std::size_t step, std::string node,
                            const traffic::ExecutionState& first) {
    while (step > 0) {
        const auto& prior = layers[step].at(node);
        if (!prior.edges.empty()) return prior.edges.back();
        node = prior.origin;
        --step;
    }
    return first.edges.back();
}

std::vector<Leg> unwind(const std::vector<Layer>& layers) {
    std::vector<Leg> legs(layers.size());
    auto node = layers.back().begin()->first;
    for (auto i = layers.size(); i > 0; --i) {
        const auto& leg = layers[i - 1].at(node);
        legs[i - 1] = leg;
        node = leg.origin;
    }
    return legs;
}

} // namespace

std::optional<std::vector<Leg>>
forecast_steps(const traffic::PlanningEnvironment& environment, const Binding& binding,
               const traffic::ExecutionState& first_path, const robot::RobotProfile& profile,
               robot::RobotObservation observation, traffic::GroupSearchOptions options) {
    const auto& steps = binding.mission.requirements.steps;
    const auto first = binding.destination();
    if (!first || binding.step.index || binding.step.attempt != 1 || !observation.loads ||
        first->robot_id != observation.robot_id || environment.id != binding.source.environment ||
        first_path.id.environment != environment.id || first_path.id.robot_id != first->robot_id ||
        first_path.id.order_id != binding.step.order(binding.mission.mission_id) ||
        first_path.id.step_id != binding.step.id() || first_path.id.revision || first_path.edges.empty()) return {};
    const auto end = environment.network().edges.find(first_path.edges.back());
    if (end == environment.network().edges.end() || end->second.edge.to != first->arrival_node_id) return {};

    // Каждый слой содержит только подъезды, достижимые от конкретного предыдущего узла.
    std::vector<Layer> layers(steps.size());
    layers[0].emplace(first->arrival_node_id, Leg{first_path.origin, first->arrival_node_id, {}, {}});
    for (std::size_t i = 1; i < steps.size(); ++i) {
        if (!project(*observation.loads, steps[i - 1])) return {};
        const auto inputs = robot::prepare_robot(profile, observation);
        if (!inputs || !inputs->assignment) return {};
        auto motion = inputs->motion;
        if (std::ranges::contains(steps[i].load_operations, mission::LoadAction::Pick, &mission::LoadOperation::action)) {
            if (profile.geometry.possible_loads.empty()) return {};
            motion.geometry->pending_loads = profile.geometry.possible_loads;
        }
        // Повторно проверяем требования конкретного подъезда с прогнозной загрузкой этого робота.
        auto candidate = *inputs->assignment;
        candidate.availability = mission::Availability::Ready;
        candidate.allowed_mission_types = {binding.mission.type};
        candidate.start_node_id = layers[i - 1].begin()->first;
        auto job = binding.mission;
        job.requirements.steps = {steps[i]};
        job.requirements.steps.front().continues_visit = false;
        const mission::AssignmentSnapshot sample{{environment.id.map_id, environment.id.map_version,
            binding.source.sequence}, job.queued_at, {std::move(candidate)}, {std::move(job)}, {}};
        const auto eligible = mission::MissionPlanner{}.prepare_candidates(sample);
        if (!eligible) return {};
        for (const auto& goal : eligible->candidates) {
            for (const auto& [origin, prior] : layers[i - 1]) {
                if (steps[i].continues_visit && goal.arrival_node_id != origin) continue;
                motion.incoming_edge_id = approach(layers, i - 1, origin, first_path);
                auto leg = forecast(environment, binding, first_path.stop_margin_m(), motion, origin, goal, options);
                if (!leg) continue;
                layers[i].emplace(goal.arrival_node_id, std::move(*leg));
                break;
            }
        }
        if (layers[i].empty()) return {};
    }
    return unwind(layers);
}

} // namespace fleet_control::planning::assignment
