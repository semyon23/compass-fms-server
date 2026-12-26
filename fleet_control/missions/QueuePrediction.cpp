#include "missions/GrantRoute.hpp"
#include "traffic/QueueRecheck.hpp"
#include "traffic/GroupPassage.hpp"
#include <format>

std::optional<traffic::DepartureOrder> MissionRunner::GrantRoute::arrival_queue(
    const traffic::FollowingQueue::Link& head) {
    const auto& saved = job.plan.queue_wait;
    if (!saved || !job.at_boundary || !job.progress.waiting_for_release()) return {};
    const auto until = job.plan.following_review.deadline(job.current);
    if (!until || job.decision_tick >= *until) return {};
    const auto* order = saved->arrival_order(job.wanted, *allowed.detour, head, job.progress.revision(),
        pass.reservations.base(head.robot), pass.branches.epoch);
    if (!order) return {};
    // Для повторной проверки участников нужны и дальние заявки.
    pass.index_candidates();
    return *order;
}

std::optional<traffic::DepartureOrder> MissionRunner::GrantRoute::predict_queue(
    const traffic::FollowingQueue::Link& head) const {
    using Queue = traffic::FollowingQueue;
    // Без подтверждённого выезда держим прежний порядок проверок.
    if (pass.ordered.size() < 2 || !head.free_edges || head.state != Queue::State::Moving || !head.has_exit ||
        head.direction != Queue::Direction::Other || head.occupied != head.progress ||
        !head.revision || !can_review_following()) return {};
    const auto& owner = pass.reservations.base(head.robot);
    if (owner.key != head.key || pass.branches.in_group(owner) ||
        !traffic::QueueRecheck::shares_lane(owner, job.wanted)) return {};

    pass.index_candidates();
    std::vector<traffic::ReadyPassage> stopped;
    const traffic::DepartureOrder none{};
    for (const auto& c : pass.ordered) {
        const auto& m = *c.mission;
        if (m.map_id != owner.map || m.robot_id == owner.robot ||
            m.current_step != static_cast<int>(c.step) || c.plan->traffic_version != owner.version) continue;
        const auto& base = pass.reservations.base(m.robot_id);
        if (base.reached != base.edges.size() || base.nodes.empty() || base.map != owner.map ||
            base.version != owner.version) continue;
        if (!traffic::QueueRecheck::shares_lane(owner, requested_path(*job.graph, c, base))) continue;
        // Отказ одного участника отменяет весь прогноз.
        const auto& progress = c.plan->progress.at(c.step);
        if (progress.released_nodes() != base.nodes.size() || progress.last_node_index() != base.reached ||
            base.key != std::format("{}/{}/s{}", m.id, runner.journal_attempt(m.id), c.step)) return {};
        auto member = stopped_member(none, {base.robot, base.key, base.reached, {}});
        if (!member || stopped.size() + 1 >= traffic::max_passage_group) return {};
        stopped.push_back(std::move(*member));
    }
    const traffic::QueueRecheck scene{*job.graph, job.timed->grant_window,
                                      pass.snapshot.occupants(), pass.reservations.held()};
    if (!pass.passages) pass.passages.emplace(runner.traffic_passages(pass.active));
    return scene.predict(owner, head.revision, pass.branches.epoch, stopped,
        [&](const auto& path, std::size_t end) {
            const auto& c = *pass.candidates.at(path.robot);
            const auto node = path.nodes[end];
            return pass.passages->can_wait(path.map, job.graph->nodes[node].id, path.robot) &&
                runner.stop_admitted(*c.mission, *c.plan, c.step, node, end == path.edges.size(), false);
        });
}
