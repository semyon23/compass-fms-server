#include "fleet/RecoveryCycle.hpp"

#include <algorithm>
#include <chrono>
#include <utility>

namespace fleet_control::planning::dispatch {
namespace {

struct Slot {
    recovery::Ticket ticket;
    std::optional<snapshots::LiveState> sample;
    std::optional<ExecutionRead> read;
    std::shared_ptr<const Inventory> inventory;
    snapshots::Milliseconds read_at{};
    std::optional<fms::v1::MissionStatus> status;
    std::string verified_command;
    bool held{};
    bool published{};
    bool closing{};
    std::uint64_t close_attempt{};
};

using Pending = std::shared_ptr<Slot>;

} // namespace

struct RecoveryCycle::State : std::enable_shared_from_this<State> {
    RecoveryOwner owner;
    RecoveryTransport transport;
    CommandChannel commands;
    std::map<std::string, Pending> slots;
    std::shared_ptr<const Inventory> latest;
    snapshots::Milliseconds read_started{};
    bool discover{};
    std::uint64_t sequence{};
    bool reading{};

    State(RecoveryOwner hooks, RecoveryTransport rpc, CommandChannel channel)
        : owner(std::move(hooks)), transport(std::move(rpc)), commands(std::move(channel)) {}

    void invalidate() {
        latest.reset();
        ++sequence;
        reading = false;
    }

    void track(const recovery::Ticket& ticket) {
        const auto& id = ticket->loss.robot_id;
        commands.suspend(id);
        auto slot = std::make_shared<Slot>();
        slot->ticket = ticket;
        slots[id] = std::move(slot);
    }

    void receive(MapPlanningContext& map, SnapshotResult snapshot);
    void verify(MapPlanningContext& map, Slot& slot);
    void applied(MapPlanningContext& map, const Pending& slot);
    void finalize(const Pending& slot, Closure request);
};

RecoveryCycle::RecoveryCycle(RecoveryOwner owner, RecoveryTransport transport, CommandChannel commands)
    : state_(std::make_shared<State>(std::move(owner), std::move(transport), std::move(commands))) {}

bool RecoveryCycle::pending(const std::string& robot) const {
    return state_->slots.contains(robot);
}

MapResult<> RecoveryCycle::restart(MapPlanningContext& map, const std::string& instance,
                                    std::span<const std::string> roster, recovery::Cause cause) {
    state_->invalidate();
    map.require_inventory(true);
    auto tickets = map.restart(instance, roster, state_->owner.clock().elapsed, cause);
    if (!tickets) return std::unexpected(tickets.error());
    state_->slots.clear();
    state_->discover = true;
    for (const auto& [id, ticket] : *tickets) state_->track(ticket);
    return {};
}

MapResult<> RecoveryCycle::interrupt(MapPlanningContext& map, const std::string& robot, recovery::Cause cause) {
    auto ticket = map.interrupt(robot, map.dispatch_instance(), state_->owner.clock().elapsed, cause);
    if (!ticket) return std::unexpected(ticket.error());
    state_->invalidate();
    state_->track(*ticket);
    return {};
}

void RecoveryCycle::departed(const std::string& robot) {
    state_->invalidate();
    state_->slots.erase(robot);
}

void RecoveryCycle::disconnect(MapPlanningContext& map) {
    state_->invalidate();
    state_->slots.clear();
    map.require_inventory(true);
}

const Inventory* RecoveryCycle::inventory() const {
    // Срок снимка совпадает с RecoveryInventory в Dispatch и начинается до отправки запроса.
    if (!state_->latest) return nullptr;
    const auto age = state_->owner.clock().elapsed - state_->read_started;
    if (age < snapshots::Milliseconds::zero() || age >= std::chrono::seconds(3)) return nullptr;
    return state_->latest.get();
}

void RecoveryCycle::refresh(MapPlanningContext& map) {
    if (state_->reading) return;
    std::vector<std::string> held;
    for (const auto& [id, slot] : state_->slots)
        if (slot->held && map.recovered(slot->ticket)) held.push_back(id);
    for (const auto& id : held) {
        if (!interrupt(map, id, recovery::Cause::Recheck)) state_->owner.report(id, RecoveryFault::StaleState);
    }
    RecoveryQuery query{map.environment().id.map_id, map.dispatch_instance(), {}, state_->discover};
    for (const auto& [id, slot] : state_->slots) {
        if (map.recovered(slot->ticket) || map.recovery_staged(slot->ticket)) continue;
        slot->read.reset();
        slot->inventory.reset();
        if (!state_->commands.journal_ready(id)) {
            state_->commands.review(id);
            if (!state_->commands.journal_ready(id)) continue;
        }
        query.robots.insert(id);
    }
    reviewed(map);
    if (query.robots.empty() && !query.discover) return;

    state_->latest.reset();
    state_->read_started = state_->owner.clock().elapsed;
    state_->reading = true;
    const auto serial = ++state_->sequence;
    state_->transport.read(std::move(query), [weak = state_->weak_from_this(), serial](SnapshotResult result) {
        auto self = weak.lock();
        if (!self || serial != self->sequence || !self->reading) return;
        const bool posted = self->owner.post([weak, serial, result = std::move(result)](MapPlanningContext& owner) mutable {
            auto current = weak.lock();
            if (!current || serial != current->sequence || !current->reading) return;
            current->reading = false;
            current->receive(owner, std::move(result));
        });
        if (!posted) {
            self->reading = false;
            self->owner.report({}, RecoveryFault::OwnerUnavailable);
        }
    });
}

void RecoveryCycle::State::receive(MapPlanningContext& map, SnapshotResult snapshot) {
    if (!snapshot) {
        for (const auto& [id, slot] : slots) map.clear_initial_position(slot->ticket);
        owner.report({}, snapshot.error());
        return;
    }
    if (map.dispatch_instance() != snapshot->inventory.instance_id()) {
        for (const auto& [id, slot] : slots) map.clear_initial_position(slot->ticket);
        owner.report({}, RecoveryFault::ChangedSnapshot);
        return;
    }
    if (discover) {
        for (const auto& [id, read] : snapshot->robots) {
            if (slots.contains(id)) continue;
            auto ticket = map.interrupt(id, map.dispatch_instance(), owner.clock().elapsed,
                                        recovery::Cause::MissingJournal);
            if (!ticket) {
                owner.report(id, RecoveryFault::InvalidJournal);
                return;
            }
            track(*ticket);
        }
        discover = false;
        map.require_inventory(false);
    }
    auto inventory = std::make_shared<const Inventory>(std::move(snapshot->inventory));
    latest = inventory;
    for (auto& [id, read] : snapshot->robots) {
        const auto found = slots.find(id);
        if (found == slots.end() || !commands.journal_ready(id) || !map.recovering(id)) continue;
        auto& slot = *found->second;
        slot.inventory = inventory;
        slot.read_at = owner.clock().elapsed;
        slot.read = std::move(read);
        verify(map, slot);
    }
}

void RecoveryCycle::observed(MapPlanningContext& map, const snapshots::LiveState& sample) {
    const auto& robot = sample.robot.motion.robot_id;
    const auto found = state_->slots.find(robot);
    if (found == state_->slots.end() || !map.recovering(robot)) return;
    auto& slot = *found->second;
    if (sample.stamp.session.dispatch_instance != slot.ticket->dispatch_instance) return;
    if (slot.sample) {
        const auto& previous = slot.sample->stamp;
        if (sample.stamp.session.observation_epoch < previous.session.observation_epoch ||
            (sample.stamp.session == previous.session && sample.stamp.header_id <= previous.header_id)) return;
    }
    slot.sample = sample;
    state_->verify(map, slot);
}

void RecoveryCycle::State::verify(MapPlanningContext& map, Slot& slot) {
    if (!slot.read || !slot.sample) return;
    const auto& id = slot.ticket->loss.robot_id;
    const auto& read = *slot.read;
    const auto deny = [&](RecoveryFault reason) {
        map.clear_initial_position(slot.ticket);
        if (reason == RecoveryFault::InvalidJournal || reason == RecoveryFault::MissingMission ||
            reason == RecoveryFault::ConflictingAssignment || reason == RecoveryFault::UnconfirmedExecution)
            map.recovery_mismatch(slot.ticket);
        owner.report(id, reason);
    };
    if (read.failure) {
        deny(*read.failure);
        return;
    }
    const auto expected = owner.assigned(id);
    if (!expected) {
        deny(expected.error());
        return;
    }
    const auto& unissued = read.unissued;
    if (unissued && (!*expected || **expected != unissued->id || !owner.requeue || map.binding(id) ||
                     slot.ticket->cause != recovery::Cause::Restart || !read.commands.empty())) {
        deny(RecoveryFault::ConflictingAssignment);
        return;
    }
    if (*expected && !unissued && (!read.document || read.document->id != **expected)) {
        deny(RecoveryFault::ConflictingAssignment);
        return;
    }
    std::optional<RecoveryInput> input;
    if (read.document) input = owner.input(*read.document, map.environment());
    const auto now = owner.clock();
    if (now.elapsed - slot.read_at > owner.timeout) {
        deny(RecoveryFault::ChangedSnapshot);
        return;
    }
    auto checked = verify_execution(slot.ticket, *slot.inventory, read, *slot.sample, map.environment(),
                                    input ? &*input : nullptr);
    if (!checked) {
        deny(checked.error());
        return;
    }
    // Preserve the interruption and its traffic protection until a State confirms a node.
    const auto& restricted = slot.inventory->live_restrictions().robots();
    const auto inventory_expiry = now.wall + std::chrono::seconds(3) - (now.elapsed - read_started);
    if (!*expected && std::ranges::contains(slot.inventory->robots(), id) && !std::ranges::contains(restricted, id) &&
        map.stage_initial_position(slot.ticket, checked->evidence, now, owner.timeout, inventory_expiry)) return;

    const auto* execution = std::get_if<recovery::Execution>(&checked->evidence.authority);
    const bool held = execution && execution->held();
    const auto verified_command = execution && !held ? execution->command_id : std::string{};
    auto result = map.stage_recovery(slot.ticket, std::move(checked->evidence), now, owner.timeout);
    if (!result) {
        deny(RecoveryFault::StaleState);
        return;
    }
    slot.status = std::move(checked->status);
    slot.verified_command = verified_command;
    slot.held = held;
}

void RecoveryCycle::reviewed(MapPlanningContext& map) {
    std::vector<Pending> verified;
    for (const auto& [id, slot] : state_->slots)
        if (map.recovered(slot->ticket)) verified.push_back(slot);
    for (const auto& slot : verified) state_->applied(map, slot);
}

void RecoveryCycle::State::applied(MapPlanningContext& map, const Pending& slot) {
    const auto& id = slot->ticket->loss.robot_id;
    if (slot->closing || slot->held) return;
    const auto* completion = map.recovered_completion(id);
    if (slot->status && !slot->published) {
        if (!owner.publish(*slot->status, completion ? completion->checkpoint_version : 0, slot->verified_command)) {
            owner.report(id, RecoveryFault::ConflictingAssignment);
            return;
        }
        slot->published = true;
    }
    if (!completion) {
        if (slot->read && slot->read->unissued && !slot->published) {
            if (!owner.requeue(*slot->read->unissued)) {
                owner.report(id, RecoveryFault::ConflictingAssignment);
                return;
            }
            slot->published = true;
        }
        if (commands.resume(map, slot->ticket)) slots.erase(id);
        else owner.report(id, RecoveryFault::UnconfirmedExecution);
        return;
    }
    auto request = closure_request(map, id);
    if (request && slot->status) finalize(slot, std::move(*request));
    else owner.report(id, RecoveryFault::CloseFailed);
}

void RecoveryCycle::State::finalize(const Pending& slot, Closure request) {
    slot->closing = true;
    const auto attempt = ++slot->close_attempt;
    transport.close(request, *slot->status, [weak = weak_from_this(), slot, request, attempt](bool closed) {
        auto self = weak.lock();
        if (!self || !slot->closing || slot->close_attempt != attempt) return;
        const auto& id = request.robot_id();
        const bool posted = self->owner.post([weak, slot, request, closed, attempt](MapPlanningContext& map) {
            auto channel = weak.lock();
            if (!channel || slot->close_attempt != attempt || !map.recovered(slot->ticket)) return;
            const auto& robot = request.robot_id();
            const auto it = channel->slots.find(robot);
            if (it == channel->slots.end() || it->second != slot || !slot->closing) return;
            slot->closing = false;
            const auto* binding = map.binding(robot);
            if (!closed || !binding || !channel->commands.closed(map, request)) {
                channel->owner.report(robot, RecoveryFault::CloseFailed);
                return;
            }
            const auto source = binding->source;
            if (!map.release_assignment(robot, source)) {
                channel->commands.suspend(robot);
                channel->owner.report(robot, RecoveryFault::CloseFailed);
                return;
            }
            channel->slots.erase(it);
        });
        if (!posted) {
            slot->closing = false;
            self->owner.report(id, RecoveryFault::OwnerUnavailable);
        }
    });
}

} // namespace fleet_control::planning::dispatch
