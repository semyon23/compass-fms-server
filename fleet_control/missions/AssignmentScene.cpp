#include "missions/MissionRunner.hpp"
#include "assignment/CandidateEvaluation.hpp"

#include <algorithm>
#include <chrono>
#include <format>
#include <utility>

traffic::AssignmentTraffic MissionRunner::assignment_traffic(const Graph& graph) const {
    const auto occupants = traffic_availability_->traffic_occupants();
    std::optional<traffic::DetourTiming> timing;
    if (const auto* planner = maps_.timed_detour(graph.map_id)) {
        timing.emplace(traffic::DetourTiming{
            *planner,
            [this, &graph, planner, now = now_ms()](const traffic::ProtectedRoute& peer) {
                return detour_observation(graph, peer, planner->forecast, now);
            },
            std::chrono::steady_clock::now()});
    }
    traffic::AssignmentTraffic snapshot(graph, occupants, traffic_routes_, timing ? &*timing : nullptr);

    for (const auto* mission : missions_.active()) {
        if (mission->map_id != graph.map_id || mission->state == "QUEUED" ||
            is_next(mission->id)) continue;

        const auto saved = plans_.find(mission->id);
        if (saved == plans_.end() || saved->second.traffic_version != graph.version) continue;

        const auto step = static_cast<std::size_t>(mission->current_step.value_or(0));
        const auto& plan = saved->second;
        if (step >= plan.routes.size() || step >= plan.edges.size() ||
            step >= plan.progress.size()) continue;

        const auto& nodes = plan.routes[step];
        const auto& edges = plan.edges[step];
        std::size_t released = plan.progress[step].released_nodes();
        if (const auto held = traffic_routes_.find(mission->robot_id);
            held != traffic_routes_.end() &&
            held->second.key == mission->id + "/" + std::to_string(journal_attempt(mission->id)) +
                                "/s" + std::to_string(step)) {
            released = std::max(released, held->second.nodes.size());
        }
        if (nodes.empty() || edges.size() != nodes.size() - 1 ||
            !released || released >= nodes.size()) continue;

        // Проверяем только участок от последнего уже выданного узла.
        const auto start = graph.find_node(nodes[released - 1]);
        if (!start) continue;
        routing::Route tail{{*start}, {}, 0};
        for (auto i = released; i < nodes.size(); ++i) {
            const auto node = graph.find_node(nodes[i]);
            const auto edge = graph.edge_index.find(edges[i - 1]);
            if (!node || edge == graph.edge_index.end()) break;
            tail.nodes.push_back(*node);
            tail.edges.push_back(edge->second);
        }
        snapshot.note_intent(mission->robot_id, tail, 1);
    }
    return snapshot;
}

// Показываем очереди те же планы, что и при продлении base. Для неподтверждённой
// замены остаётся фактический резерв. Новый путь не становится прогнозом выезда.
bool MissionRunner::with_assignment_candidates(const Graph& graph, const traffic::AssignmentTraffic& traffic,
    const std::function<void(const assignment::CandidateEvaluator&)>& visit) {
    const auto* planner = maps_.timed_detour(graph.map_id);
    if (!planner) return false;

    std::vector<Mission*> active;
    std::map<std::string_view, GrantCandidate> moves;
    std::map<std::string_view, const GrantCandidate*> candidates;
    for (auto* job : missions_.active()) {
        if (job->map_id != graph.map_id || job->state == "QUEUED" || is_next(job->id)) continue;
        const auto saved = plans_.find(job->id);
        // У только что назначенного робота ещё может не быть плана AddMission.
        // Его намерение уже записано в снимке назначения.
        if (saved == plans_.end()) {
            if (job->state != "ASSIGNED" || traffic_routes_.contains(job->robot_id)) return false;
            continue;
        }
        auto& plan = saved->second;
        const auto step = static_cast<std::size_t>(job->current_step.value_or(0));
        if (plan.traffic_version != graph.version || step >= plan.routes.size() ||
            step >= plan.edges.size() || step >= plan.progress.size() || step >= job->steps.size() ||
            plan.routes[step].size() != plan.edges[step].size() + 1) return false;
        active.push_back(job);
        const auto base = traffic_routes_.find(job->robot_id);
        if (base == traffic_routes_.end()) {
            if (job->state == "RUNNING") return false;
            continue;
        }
        if (base->second.key != std::format("{}/{}/s{}", job->id, journal_attempt(job->id), step)) return false;
        if (plan.status_instance != mission_stream_instance_ || extensions_.contains(job->id)) continue;
        auto& move = moves.emplace(job->robot_id, GrantCandidate{job, &plan, step}).first->second;
        candidates.emplace(job->robot_id, &move);
    }

    const auto passages = traffic_passages(active);
    const auto opposing = opposing_requests(active, {});
    const auto can_stop = [&](const auto& path, auto at, std::string_view replaced) {
        const auto node = path.nodes[at];
        const bool final = at == path.edges.size();
        if (!final && !passages.can_wait(graph.map_id, graph.nodes[node].id, path.robot, replaced)) return false;
        const auto it = candidates.find(path.robot);
        // Свободный робот уже прошёл допуск к рабочей точке. Соседу сохраняем
        // проверку выезда его текущего шага, включая следующий участок.
        if (it == candidates.end()) return !traffic_routes_.contains(path.robot);
        const auto& c = *it->second;
        return stop_admitted(*c.mission, *c.plan, c.step, node, final, false);
    };
    return with_passage_routes(graph, opposing, candidates, [&](auto routes) {
        bool visited = false;
        const auto compare = [&](auto& router, auto fleet, auto exits) {
            visited = true;
            const traffic::RouteScene scene{graph, router, planner->grant_window, fleet, traffic_routes_, exits, can_stop};
            visit(assignment::CandidateEvaluator(scene, routes, traffic));
            return true;
        };
        if (!with_joint_exits(graph, {}, compare)) return false;
        if (visited) return true;
        auto* router = maps_.router(graph.map_id);
        const auto fleet = traffic_availability_->traffic_occupants();
        return router && compare(*router, std::span(fleet), std::span<const traffic::RequiredDeparture>{});
    });
}
