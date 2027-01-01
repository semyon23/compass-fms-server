#include "fleet/RecoverySnapshot.hpp"

#include "missions/DispatchStatus.hpp"

#include <google/protobuf/util/message_differencer.h>

#include <algorithm>
#include <utility>

namespace fleet_control::planning::dispatch {
namespace {

// Шаг с действиями на месте не меняет направление прибытия.
std::optional<std::string> completed_approach(const Checkpoint& cp, int count, const std::string& node,
                                            const traffic_planning_core::PlanningEnvironment& environment) {
    const auto& route = cp.executed_mission();
    if (count > route.nodes_size() || count > cp.status().steps_size()) return {};
    for (int i = count - 1; i >= 0; --i) {
        const auto& step = cp.status().steps(i);
        const auto& move = route.nodes(i).move();
        const auto& progress = step.move();
        const int end = move.edges_size();
        if (step.state() != fms::v1::STEP_STATE_COMPLETED || route.nodes(i).id() != step.node_id() ||
            !step.has_move() || move.nodes_size() != end + 1 || move.nodes(end).node_id() != node ||
            move.nodes(end).map_id() != environment.id.map_id || progress.last_node_id() != node ||
            std::cmp_not_equal(progress.last_node_index(), end) || progress.released_nodes() <= progress.last_node_index())
            return {};
        if (!end) continue;
        const auto& edge = move.edges(end - 1).edge_id();
        const auto found = environment.network().edges.find(edge);
        if (found == environment.network().edges.end() || found->second.edge.to != node ||
            found->second.edge.from != move.nodes(end - 1).node_id()) return {};
        return edge;
    }
    return {};
}

bool matches_visit(const PreviousVisit& previous, const snapshots::LiveState& state,
                   const traffic_planning_core::PlanningEnvironment& environment) {
    const auto& [visit, cp] = previous;
    const auto& facts = state.facts;
    const auto& status = cp.status();
    const auto& route = cp.executed_mission();
    const auto& robot = state.robot.motion.robot_id;
    if (visit.registration.empty() || visit.registration != state.stamp.registration ||
        visit.map != environment.id.map_id || visit.map_version != environment.id.map_version ||
        cp.kind() != Checkpoint::CONFIRMED_TERMINAL || !cp.checkpoint_version() ||
        cp.mission_id() != visit.mission_id || cp.robot_id() != robot || status.robot_id() != robot ||
        status.mission_id() != visit.mission_id || status.state() != fms::v1::MISSION_STATE_COMPLETED ||
        route.robot_id() != robot || route.mission_id() != visit.mission_id ||
        !status.steps_size() || status.steps_size() != route.nodes_size()) return false;
    const auto& last = status.steps(status.steps_size() - 1);
    return !facts.order_id.empty() && cp.grant_order() == facts.order_id && cp.grant_step() == last.node_id() &&
           cp.has_grant_update() && cp.grant_update() == facts.order_update && facts.node_sequence % 2 == 0 &&
           last.move().last_node_index() == facts.node_sequence / 2;
}

bool compatible(const Inventory& view, const std::string& instance) {
    if (instance.empty() || view.instance_id() != instance || !view.revision() ||
        view.state() != Inventory::READY || !view.has_live_restrictions()) return false;
    const std::set<std::string> robots(view.robots().begin(), view.robots().end());
    if (robots.contains("") || std::cmp_not_equal(robots.size(), view.robots_size())) return false;
    std::set<std::string> assignments;
    std::set<std::string> owners;
    for (const auto& job : view.missions()) {
        if (!robots.contains(job.robot_id()) || job.mission_id().empty() || !job.has_add_attempt() ||
            !assignments.insert(job.mission_id()).second || !owners.insert(job.robot_id()).second) return false;
    }
    const auto known = [&](const std::string& id) { return robots.contains(id); };
    return std::ranges::all_of(view.blocked_robots(), known) &&
           std::ranges::all_of(view.live_restrictions().robots(), known);
}

bool agrees(const Mission& job, const mission_planning_core::MissionRequest& request,
            const Checkpoint& cp, const std::string& map) {
    if (job.id != cp.mission_id() || job.robot_id != cp.robot_id() || job.map_id != map ||
        request.mission_id != job.id || job.queued_at() != request.queued_at.time_since_epoch().count() ||
        job.steps.size() != request.requirements.steps.size()) return false;
    if (cp.kind() != Checkpoint::CONFIRMED_TERMINAL && job.state != "RUNNING" && job.state != "ASSIGNED")
        return false;
    for (std::size_t i = 0; i < job.steps.size(); ++i)
        if (job.steps[i].node_id != request.requirements.steps[i].target_id) return false;
    return !job.finished() || (cp.kind() == Checkpoint::CONFIRMED_TERMINAL &&
                               dispatch_status::matches_final(job, cp.status()));
}

} // namespace

SnapshotResult collect(const RecoveryQuery& query, const Inventory& inventory, const OpenJournal& journal) {
    if (!compatible(inventory, query.instance)) return std::unexpected(RecoveryFault::IncompatibleDispatch);
    RecoverySnapshot snapshot{inventory, {}};
    for (const auto& robot : query.robots) snapshot.robots.try_emplace(robot);
    // Даже исключённый из реестра робот мог сохранить выданный путь на этой карте.
    if (query.discover) {
        for (const auto& stored : journal.commands())
            if (stored.command().map_id() == query.map) snapshot.robots.try_emplace(stored.command().robot_id());
    }
    std::map<std::string, std::string> owners;
    std::set<std::string> ids;
    for (const auto& stored : journal.commands()) {
        const auto& row = stored.command();
        if (stored.resolved() || stored.cancelled_before_send() || row.command_id().empty() ||
            row.robot_id().empty() || row.mission_id().empty() || row.map_id().empty() ||
            !ids.insert(row.command_id()).second) return std::unexpected(RecoveryFault::InvalidJournal);
        auto [owner, inserted] = owners.try_emplace(row.mission_id(), row.robot_id());
        if (!inserted && owner->second != row.robot_id()) return std::unexpected(RecoveryFault::ConflictingAssignment);
        auto robot = snapshot.robots.find(row.robot_id());
        if (robot == snapshot.robots.end()) continue;
        auto& read = robot->second;
        if (row.map_id() != query.map || (!read.commands.empty() &&
            (read.commands.front().command().mission_id() != row.mission_id() ||
             read.commands.front().command().attempt() != row.attempt())))
            read.failure = RecoveryFault::ConflictingAssignment;
        read.commands.push_back(stored);
    }
    if (query.discover) {
        for (const auto& job : inventory.missions()) {
            const auto found = owners.find(job.mission_id());
            // Без журнала и привязки к известной карте область риска неизвестна.
            if (found == owners.end() && !query.robots.contains(job.robot_id()))
                return std::unexpected(RecoveryFault::InvalidJournal);
            if (found != owners.end() && found->second != job.robot_id())
                return std::unexpected(RecoveryFault::ConflictingAssignment);
        }
    }
    return snapshot;
}

bool consistent(const RecoveryQuery& query, const RecoverySnapshot& snapshot,
                const Inventory& inventory, const OpenJournal& journal) {
    // Ревизия Dispatch меняется и при смене сессии, даже если список роботов не изменился.
    using google::protobuf::util::MessageDifferencer;
    if (!MessageDifferencer::Equals(snapshot.inventory, inventory)) return false;
    auto latest = collect(query, inventory, journal);
    if (!latest || latest->robots.size() != snapshot.robots.size()) return false;
    for (const auto& [id, read] : snapshot.robots) {
        const auto found = latest->robots.find(id);
        if (found == latest->robots.end()) return false;
        const auto same_command = [](const auto& a, const auto& b) { return MessageDifferencer::Equals(a, b); };
        if (!std::ranges::equal(read.commands, found->second.commands, same_command)) return false;
    }
    return true;
}

std::optional<fms::dispatch::v1::GetMissionRequest>
live_request(const Checkpoint& checkpoint, const std::string& instance) {
    if (checkpoint.kind() != Checkpoint::ACTIVE || !checkpoint.has_add_attempt() ||
        !checkpoint.has_grant_update() || checkpoint.grant_step().empty()) return {};
    for (const auto& step : checkpoint.status().steps()) {
        if (step.node_id() != checkpoint.grant_step() || !step.has_move()) continue;
        // Квитанция робота может появиться в Dispatch позже сохранения самой выдачи.
        if (!step.move().update_rejected().empty()) return {};
        fms::dispatch::v1::GetMissionRequest request;
        request.set_mission_id(checkpoint.mission_id());
        request.set_expected_robot_id(checkpoint.robot_id());
        request.set_expected_add_attempt(checkpoint.add_attempt());
        request.set_expected_instance_id(instance);
        return request;
    }
    return {};
}

std::expected<Verified, RecoveryFault>
verify_execution(const recovery::Ticket& ticket, const Inventory& inventory, const ExecutionRead& read,
                 snapshots::LiveState state, const traffic_planning_core::PlanningEnvironment& environment,
                 const RecoveryInput* input) {
    if (read.failure) return std::unexpected(*read.failure);
    if (!ticket || !compatible(inventory, ticket->dispatch_instance))
        return std::unexpected(RecoveryFault::IncompatibleDispatch);
    if (read.commands.empty()) {
        if (input || read.document || read.live || read.checkpoint.has_status())
            return std::unexpected(RecoveryFault::InvalidJournal);
        if (const auto& job = read.unissued; job &&
            (job->state != "ASSIGNED" || job->service || job->current_step || job->started_at_ms ||
             !job->trace.command.is_null() || job->trace.registration.empty() ||
             job->trace.registration != state.stamp.registration || job->robot_id != state.robot.motion.robot_id ||
             job->map_id != environment.id.map_id || job->trace.map_version != environment.id.map_version))
            return std::unexpected(RecoveryFault::ConflictingAssignment);
        if (read.previous && matches_visit(*read.previous, state, environment)) {
            const auto& cp = read.previous->final;
            state.robot.motion.incoming_edge_id = completed_approach(cp, cp.status().steps_size(),
                                                                    state.facts.node_id, environment);
        }
        auto parked = recover_parked(ticket, {inventory, {}}, std::move(state));
        if (!parked) return std::unexpected(RecoveryFault::UnconfirmedExecution);
        return Verified{std::move(*parked), {}};
    }
    const auto& cp = read.checkpoint;
    if (!input || !read.document || !agrees(*read.document, input->request, cp, environment.id.map_id) ||
        !agrees(input->document, input->request, cp, environment.id.map_id))
        return std::unexpected(RecoveryFault::MissingMission);
    if (!cp.has_grant_update() || cp.accepted_add().empty() || !cp.has_executed_mission())
        return std::unexpected(RecoveryFault::IncompatibleDispatch);
    auto rows = read.commands;
    if (!journal::normalize_legacy(rows, input->document, environment, input->legacy.get()))
        return std::unexpected(RecoveryFault::InvalidJournal);
    // Пока State подтверждает старую base, сохраняем защиту неподтверждённого продления.
    const auto* live = read.live && state.facts.order_id == cp.grant_order() &&
        state.facts.order_update == cp.grant_update() ? &*read.live : nullptr;
    auto evidence = recover_execution(ticket, {inventory, rows}, std::move(state), environment, input->request, cp, live);
    if (!evidence) return std::unexpected(RecoveryFault::UnconfirmedExecution);
    const auto& proof = std::get<recovery::Execution>(evidence->authority);
    if (!proof.move.confirmed_visit && proof.binding.step.index)
        evidence->state.robot.motion.incoming_edge_id = completed_approach(
            cp, static_cast<int>(proof.binding.step.index), proof.move.confirmed_node, environment);
    const auto& status = live ? live->status() : cp.status();
    if (!dispatch_status::project(input->document, status))
        return std::unexpected(RecoveryFault::ConflictingAssignment);
    return Verified{std::move(*evidence), status};
}

} // namespace fleet_control::planning::dispatch
