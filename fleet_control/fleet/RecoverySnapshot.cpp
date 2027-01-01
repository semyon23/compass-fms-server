#include "fleet/RecoverySnapshot.hpp"

#include "missions/DispatchStatus.hpp"

#include <google/protobuf/util/message_differencer.h>

#include <algorithm>
#include <utility>

namespace fleet_control::planning::dispatch {
namespace {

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
        request.mission_id != job.id || job.created_at_ms != request.queued_at.time_since_epoch().count() ||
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
        // Пока робот подтверждает прошлое обновление, Dispatch не удостоверит новый путь через GetMission.
        if (step.move().revision() != step.move().confirmed_revision()) return {};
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
    auto evidence = recover_execution(ticket, {inventory, rows}, std::move(state), environment, input->request, cp,
                                      read.live ? &*read.live : nullptr);
    if (!evidence) return std::unexpected(RecoveryFault::UnconfirmedExecution);
    const auto& status = read.live ? read.live->status() : cp.status();
    if (!dispatch_status::project(input->document, status))
        return std::unexpected(RecoveryFault::ConflictingAssignment);
    return Verified{std::move(*evidence), status};
}

} // namespace fleet_control::planning::dispatch
