#include "missions/MissionRunner.hpp"
#include "missions/BaseLog.hpp"
#include "missions/PassHistory.hpp"
#include "missions/TrafficPreparation.hpp"

#include <algorithm>
#include <format>
#include <set>
#include <stdexcept>
#include <utility>

std::vector<const Mission*> MissionRunner::sync_traffic_bases(std::span<Mission* const> active) {
    std::set<std::string> owners;
    for (const auto* mission : active)
        if (mission->state != "QUEUED") owners.insert(mission->robot_id);

    base_manager_.release_finished(owners);

    std::vector<const Mission*> transit_moves;
    for (auto* mission : active) {
        if (mission->state == "QUEUED" || is_next(mission->id)) continue;
        const auto plan = plans_.find(mission->id);
        if (plan == plans_.end()) throw std::runtime_error("traffic plan missing");
        const int step = mission->current_step.value_or(0);
        if (step < 0) throw std::runtime_error("invalid traffic current step");

        // Учитываем и выданные пути роботов на паузе.
        track_traffic(*mission, plan->second, static_cast<std::size_t>(step));
        if (mission->transit_yield) transit_moves.push_back(mission);
    }
    return transit_moves;
}

std::vector<MissionRunner::GrantCandidate> MissionRunner::grant_candidates(
    std::span<Mission* const> active, traffic::GrantWait::Clock::time_point tick) {
    std::vector<GrantCandidate> ordered;
    ordered.reserve(active.size());
    for (auto* mission : active) {
        if (mission->state != "RUNNING" || !mission->current_step) continue;
        auto& plan = plans_.at(mission->id);
        const auto step = static_cast<std::size_t>(*mission->current_step);
        const auto position = plan.boundary_position(step);
        const auto input = traffic::StepSnapshot::read(plan.progress.at(step),
            plan.status_instance == mission_stream_instance_, extensions_.contains(mission->id));

        // Учитываем время ожидания и прибытие даже при незавершённой отправке.
        plan.grant_wait.observe(position, input.waiting, tick, mission_stream_epoch_);
        if (input.waiting) plan.grant_wait.confirm_passage(traffic_routes_);
        plan.grant_block.observe(position, input.waiting);
        observe_point_arrival(*mission, plan, step);
        if (!input.can_review) continue;
        ordered.push_back({mission, &plan, step, position.attempt, plan.grant_wait.rank(mission->priority, tick),
                           mission->assigned_at_ms.value_or(mission->created_at_ms), input});
    }
    std::ranges::sort(ordered, [](const auto& a, const auto& b) {
        if (a.rank != b.rank) return a.rank > b.rank;
        if (a.assigned_at != b.assigned_at) return a.assigned_at < b.assigned_at;
        return a.mission->id < b.mission->id;
    });
    return ordered;
}

MissionRunner::RequestIndex MissionRunner::index_requests(std::span<const GrantCandidate> ordered) {
    // Индекс хранит позиции и адреса кандидатов. Строим его после сортировки.
    RequestIndex index;
    for (std::size_t i = 0; i < ordered.size(); ++i) {
        const auto& entry = ordered[i];
        const std::string_view map = entry.mission->map_id;
        const auto goal = entry.progress_at_start.index_approach(
            index.intersections, map, entry.plan->routes[entry.step], i);
        if (goal) index.waiting_goals.emplace(std::pair{map, *goal}, &entry);
    }
    return index;
}

MissionRunner::OpposingRequests MissionRunner::opposing_requests(
    std::span<Mission* const> active, std::span<const GrantCandidate> ordered) {
    OpposingRequests requests;
    const auto add = [&](const GrantCandidate& entry, std::size_t anchor) {
        const auto& path = entry.plan->routes[entry.step];
        for (auto index = anchor; index + 1 < path.size() &&
             index - anchor < traffic::GrantWindow::intersection_lookahead; ++index) {
            requests.emplace(OpposingKey{entry.mission->map_id, path[index], path[index + 1]}, entry);
        }
    };

    // Индексируем направление каждого ближайшего ребра по карте.
    for (const auto& entry : ordered) {
        if (const auto anchor = entry.progress_at_start.opposing_anchor()) add(entry, *anchor);
    }

    for (auto* mission : active) {
        if (mission->state != "RUNNING" || !mission->current_step ||
            extensions_.contains(mission->id)) continue;
        auto& plan = plans_.at(mission->id);
        const auto step = static_cast<std::size_t>(*mission->current_step);
        const auto next = step + 1;
        if (plan.status_instance != mission_stream_instance_ || next >= plan.routes.size() ||
            plan.routes[next].size() < 2 || !mission->steps[step].actions.empty()) continue;

        const auto& progress = plan.progress[step];
        const auto& base = traffic_routes_.at(mission->robot_id);
        if (progress.revision() != progress.confirmed_revision() || !progress.update_rejected().empty() ||
            progress.released_nodes() != base.nodes.size() || !reaches_step_end(plan, step, base) ||
            plan.routes[step].back() != plan.routes[next].front()) continue;

        // Текущий base доводит робота до начала следующего шага.
        // У будущей заявки пока нет своей попытки и времени ожидания.
        add({mission, &plan, next, 0, {mission->priority, 0},
             mission->assigned_at_ms.value_or(mission->created_at_ms)}, 0);
    }
    return requests;
}

traffic::TrafficPassages MissionRunner::traffic_passages(std::span<Mission* const> active) const {
    using Part = traffic::TrafficPassages::Part;
    traffic::TrafficPassages passages;
    for (const auto* peer : active) {
        if (peer->state == "QUEUED" || is_next(peer->id)) continue;
        const auto& plan = plans_.at(peer->id);
        const auto step = static_cast<std::size_t>(peer->current_step.value_or(0));
        if (step < plan.routes.size()) {
            const auto& progress = plan.progress[step];
            passages.add_active_step(peer->map_id, peer->robot_id, plan.routes, {
                .step = step,
                .reached = progress.last_node_index(),
                .released = progress.released_nodes(),
                // Направление для попутной выдачи берём из текущего подключения.
                .use_tail_directions = peer->state == "RUNNING" &&
                    plan.status_instance == mission_stream_instance_
            });
        }
        // До подтверждения учитываем и возможный остаток уже выбранной замены.
        const auto extension = extensions_.find(peer->id);
        if (extension != extensions_.end()) {
            const auto& request = extension->second.request();
            if (request.has_replace_tail() && request.move_node_id() == std::format("s{}", step))
                for (const auto& node : request.replace_tail().nodes())
                    passages.add(peer->map_id, node.node_id(), peer->robot_id, Part::Retained);
        }
    }
    return passages;
}

void MissionRunner::track_traffic(const Mission& mission, const Plan& plan, std::size_t step,
                                  traffic::BaseManager::History completed) {
    if (step >= plan.progress.size() || step >= plan.routes.size() || step >= plan.edges.size())
        throw std::runtime_error("traffic step outside plan");
    const auto* graph = maps_.find(mission.map_id);
    if (!graph || graph->version != plan.traffic_version)
        throw std::runtime_error("traffic map version changed");
    base_manager_.track(*graph, {mission.id, mission.robot_id, journal_attempt(mission.id), step,
        plan.progress[step], plan.routes[step], plan.edges[step], step + 1 == plan.routes.size(),
        next_moving_step(plan, step) == plan.routes.size()}, completed);
}

// Обновляем сведения о миссиях до проверки готовности. Таймер ожидания не перезапускаем.
traffic::PassHistory::Approaches MissionRunner::begin_traffic_pass(
    std::span<Mission* const> active, traffic::PassHistory& history, bool early) {
    refresh_drop_documents(active);
    const auto running = [&](const std::string& id) {
        const auto* mission = missions_.find(id);
        return mission && mission->state == "RUNNING";
    };
    passage_order_.begin(mission_stream_epoch_, running);
    const auto inactive = [&](const auto& entry) { return !running(entry.first); };
    std::erase_if(traffic_wait_reason_, inactive);
    std::erase_if(detour_waits_, inactive);
    return history.begin(running, early, [&](const std::string& peer) {
        return extensions_.contains(peer);
    });
}

const fms::v1::RobotStatus* MissionRunner::live_traffic_state(const std::string& robot) const {
    return traffic_availability_->live_status(robot, mission_stream_instance_);
}

void MissionRunner::recover_traffic_pass(std::span<Mission* const> active, std::int64_t now) {
    const traffic::GroupTurnPause pause{waiting_plans_, traffic_routes_, mission_stream_epoch_,
                                        traffic::GrantClock::now()};
    const bool closing = !passage_order_.empty() && !checkpoint_jobs_.empty() &&
                         traffic_inputs_ready({}) && uncertain_.empty();
    const auto held_keys = passage_order_.pause(pause, closing, checkpoint_jobs_,
        [&](const auto& id) { return journal_attempt(id); },
        [&](const auto& id) { return traffic::TrafficSnapshot::usable_at(live_traffic_state(id), now).has_value(); });
    for (auto& [mission_id, plan] : plans_) plan.grant_block.reset();
    traffic::recover_one(active, traffic_routes_, held_keys,
        [&](const Mission& m) { return queue_recovery_extension(m); });
}

MissionRunner::TrafficPass MissionRunner::prepare_traffic_pass(
    std::span<Mission* const> active, std::int64_t now, traffic::PassHistory& history) {
    auto transit = sync_traffic_bases(active);
    auto snapshot = history.start_snapshot(mission_stream_epoch_, now,
        traffic_availability_->traffic_occupants(), traffic_routes_,
        [&](const auto& id) { return live_traffic_state(id); });

    // Все заявки получают одну отметку времени. Индексы строим после сортировки.
    const auto tick = traffic::GrantWait::Clock::now();
    auto ordered = grant_candidates(active, tick);
    auto requests = index_requests(ordered);
    auto opposing = opposing_requests(active, ordered);
    passage_order_.sync(traffic_routes_);
    return {std::move(transit), std::move(snapshot), tick, std::move(ordered),
            std::move(requests), std::move(opposing)};
}

void MissionRunner::publish_waits(std::span<const GrantCandidate> ordered) const {
    // После пробного отказа другая ветвь этого же прохода могла установить резерв.
    const auto now = traffic::GrantClock::now();
    for (const auto& c : ordered) {
        if (!c.plan->base_wait.active()) continue;
        if (extensions_.contains(c.mission->id)) c.plan->base_wait.note("queued");
        c.plan->base_wait.publish(now, traffic::wait_log(c.mission->id, c.mission->robot_id));
    }
}

void MissionRunner::watch_extension(const GrantCandidate& leader, const traffic::ProtectedRoute& before,
                                    const traffic::AppliedBase& result, traffic::PassHistory& history) {
    if (detour_waits_.empty()) return;
    const auto& [after, command] = result;
    const auto issued = traffic::ExitConfirmation::Clock::now();
    for (const auto& [id, wait] : detour_waits_) {
        // У одного лидера может быть несколько ожидающих с разными сроками.
        if (history.confirmations.contains(id) || (wait.blocker != after.robot &&
            (!wait.queue || !wait.queue->members.contains(after.robot)))) continue;
        const auto* other = missions_.find(id);
        const auto plan = plans_.find(id);
        if (!other || !other->current_step || plan == plans_.end()) continue;
        const auto step = static_cast<std::size_t>(*other->current_step);
        if (step >= plan->second.progress.size()) continue;
        auto tracking = traffic::ExitConfirmation::follow(issued, wait, plan->second.progress[step].revision(),
            before, after, command, leader.step, leader.step_attempt, mission_stream_epoch_);
        if (!tracking) continue;
        traffic_wakeup_.watch(after.robot, tracking->until);
        history.confirmations.emplace(id, std::move(*tracking));
    }
}
