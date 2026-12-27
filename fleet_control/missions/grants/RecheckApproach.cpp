#include "missions/GrantRoute.hpp"
#include "missions/grants/ReservedExit.hpp"

#include <format>

traffic::ExitStatus MissionRunner::GrantRoute::read_exit(const traffic::ProtectedRoute& exit) const {
    using traffic::ExitStatus;
    const auto it = std::ranges::find_if(pass.active, [&](const auto* m) {
        // Пауза сохраняет резерв. Проверяем его владельца, не назначая ему движение.
        return m->robot_id == exit.robot && m->current_step &&
            (m->state == "RUNNING" || m->state == "PAUSED");
    });
    if (it == pass.active.end()) return ExitStatus::Unknown;
    const auto& m = **it;
    if (m.transit_yield || m.map_id != exit.map || m.priority != job.mission->priority) return ExitStatus::Unknown;

    const auto step = static_cast<std::size_t>(*m.current_step);
    const auto p = runner.plans_.find(m.id);
    const auto* state = runner.live_traffic_state(exit.robot);
    if (!state || p == runner.plans_.end() ||
        exit.key != std::format("{}/{}/s{}", m.id, runner.journal_attempt(m.id), step))
        return ExitStatus::Unknown;
    const auto& plan = p->second;
    if (plan.status_instance != runner.mission_stream_instance_ || plan.traffic_version != exit.version ||
        step >= plan.step_attempts.size() || plan.step_attempts[step] != 1 ||
        step >= plan.progress.size()) return ExitStatus::Unknown;

    const auto command = runner.extensions_.find(m.id);
    return traffic::exit_status(*job.graph, exit, m.id, step, plan.progress[step], *state,
        command == runner.extensions_.end() ? nullptr : &command->second, job.decision_tick, pass.now);
}

bool MissionRunner::GrantRoute::recheck_exit_approach() {
    using traffic::ExitStatus;
    if (!job.at_boundary || !detour_router || allowed.granted || allowed.wait || allowed.detour ||
        allowed.blocking_robot.empty() || job.mission->transit_yield ||
        !pass.snapshot.healthy(job.current.robot)) return false;

    const auto read = [this](const auto& exit) { return read_exit(exit); };
    if (!pass.passages) pass.passages.emplace(runner.traffic_passages(pass.active));
    auto choice = traffic::ExitApproach::find(*job.graph, *detour_router, job.timed->grant_window,
        *pass.passages, pass.snapshot.occupants(), pass.reservations.held(), job.current,
        job.wanted, allowed.blocking_robot, read);
    if (!choice) return false;

    const auto& [route, count] = choice->approach;
    const auto prefix = std::span(route.nodes).first(count + 1);
    if (runner.joint_cycle_.blocker({*job.graph, pass.snapshot.occupants()}, job.current.robot, prefix))
        return false;
    if (!runner.stop_admitted(*job.mission, job.plan, job.step, route.nodes[count], false, false)) return false;
    const bool waiting = choice->status == ExitStatus::AwaitingState;
    pass.capture.observe([&](nlohmann::json& f) {
        f["exit_recheck"] = {{"peer", choice->peer}, {"pending", waiting}, {"stop", route.nodes[count]}};
    });
    if (!waiting) {
        if (job.can_wait(route.nodes[count])) propose_approach(std::move(choice->approach));
        return false;
    }

    // До подтверждения защищаем только подъезд на один проход. Команды нет.
    runner.joint_cycle_.hold(job.current, prefix);
    runner.passage_order_.postpone(job.mission->id, traffic::PassageOrder::Wait::Approach);
    job.plan.base_wait.note("peer_state", choice->peer);
    pass.capture.finish(*job.graph, std::span(job.wanted.nodes).subspan(job.old_size - 1),
                        pass.opposing, job.mission->robot_id);
    return true;
}
