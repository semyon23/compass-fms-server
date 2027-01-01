#include "fleet/CommandChannel.hpp"

#include "fleet/ExecutionRecovery.hpp"

#include <boost/uuid/random_generator.hpp>
#include <boost/uuid/uuid_io.hpp>

#include <algorithm>
#include <map>
#include <set>
#include <type_traits>
#include <utility>

namespace fleet_control::planning::dispatch {
namespace {

namespace wire = fms::dispatch::v1;
namespace db = fms::database::v1;

enum class Phase {
    Preparing, Saving, SaveUncertain, Discarding, DiscardUncertain,
    Sending, Reading, ReadUnavailable, Monitoring, AwaitingState, Held, Settled
};

struct Operation {
    Destination target;
    Admission admission;
    Ticket ticket; // Только для движения.
    Transport::Record record;
    std::optional<PreparedRequest> prepared;
    std::optional<Offers> deferred_update;
    Phase phase{Phase::Preparing};
    std::uint64_t sequence{};
    bool withdraw{};
    bool transmitted{};

    [[nodiscard]] bool cancellation() const { return !ticket; }
};

using Flight = std::shared_ptr<Operation>;
using Flights = std::map<std::string, Flight>;

Flight find_flight(const Flights& flights, const std::string& robot) {
    auto entry = flights.find(robot);
    return entry == flights.end() ? nullptr : entry->second;
}

std::string new_id() {
    // Даже после перезапуска нельзя принять запись предыдущего владельца за свою.
    return "planning/2/" + boost::uuids::to_string(boost::uuids::random_generator{}());
}

wire::GetMissionRequest observation(const Operation& op) {
    wire::GetMissionRequest request;
    request.set_mission_id(op.target.mission);
    request.set_expected_robot_id(op.target.robot);
    request.set_expected_instance_id(op.admission.instance);
    request.set_expected_add_attempt(op.admission.add_attempt);
    return request;
}

std::optional<wire::MotionScope> scope(const Operation& op) {
    if (!op.admission.recovery) return {};
    wire::MotionScope scope;
    scope.set_robot_id(op.target.robot);
    scope.set_instance_id(op.admission.instance);
    scope.set_add_attempt(op.admission.add_attempt);
    scope.set_revision(op.admission.recovery->revision);
    scope.set_robot_epoch(op.admission.recovery->robot_epoch);
    scope.set_registration_id(op.admission.registration);
    return scope;
}

bool same_session(const Operation& op, const std::optional<Admission>& current) {
    return current && current->instance == op.admission.instance &&
           current->registration == op.admission.registration && current->add_attempt == op.admission.add_attempt;
}

bool valid(const Admission& permit) {
    return !permit.instance.empty() &&
           (!permit.recovery || (permit.recovery->revision && permit.recovery->robot_epoch));
}

// Тот же ограниченный формат, который проверяет FleetRegistry::motion_guard.
bool scoped_extension(const wire::GetMissionResponse& current) {
    if (current.mission().nodes_size() != 1) return false;
    const auto& step = current.mission().nodes(0);
    const auto empty = [](const auto& item) { return item.actions().empty(); };
    return step.has_move() && step.on_failure() != fms::v1::FAILURE_ACTION_RETRY &&
           std::ranges::all_of(step.move().nodes(), empty) && std::ranges::all_of(step.move().edges(), empty);
}

Transport::Record cancellation(const Destination& target, std::uint32_t attempt) {
    wire::CancelMissionRequest request;
    request.set_mission_id(target.mission);
    Transport::Record record;
    record.set_command_id(new_id());
    record.set_mission_id(target.mission);
    record.set_robot_id(target.robot);
    record.set_map_id(target.map);
    record.set_map_version(target.version);
    record.set_attempt(attempt);
    record.set_kind(db::CONTROL_COMMAND_KIND_CANCEL_MISSION);
    record.set_request_proto(request.SerializeAsString());
    record.set_recovery_version(1);
    record.set_recovery_json(R"({"schema":"planning/2"})");
    return record;
}

struct Candidate {
    Destination target;
    Admission admission;
    Offers offer;
};

using Batch = std::map<std::string, Candidate>;

} // namespace

struct CommandChannel::State : std::enable_shared_from_this<State> {
    ChannelOwner owner;
    Transport transport;
    Flights motions;
    Flights stops;
    std::set<std::string> suspended;

    State(ChannelOwner hooks, Transport rpc) : owner(std::move(hooks)), transport(std::move(rpc)) {}

    void notify(const Flight& op, std::variant<Handling, Attention> result) const {
        owner.report({op->target, op->ticket ? op->ticket->command_id : op->record.command_id(), result,
                      op->ticket, op->admission.registration, op->transmitted});
    }

    bool current(const Flight& op) const {
        return find_flight(op->cancellation() ? stops : motions, op->target.robot) == op;
    }

    // Операция владеет данными RPC. Продолжение может изменить карту только в её очереди.
    // Счётчик отбрасывает запоздалый ответ предыдущей операции той же команды.
    template<class T, class Action>
    Reply<T> next(const Flight& op, Action action) {
        return [weak = weak_from_this(), op, serial = ++op->sequence, action](T value) {
            auto self = weak.lock();
            if (!self || !self->current(op) || serial != op->sequence) return;
            const bool posted = self->owner.post(
                [weak, op, serial, action, value = std::move(value)](MapPlanningContext& map) mutable {
                    const auto channel = weak.lock();
                    if (!channel || !channel->current(op) || serial != op->sequence) return;
                    ++op->sequence;
                    std::invoke(action, *channel, map, op, std::move(value));
                });
            if (!posted) self->notify(op, Attention::OwnerUnavailable);
        };
    }

    std::vector<Selection> select(const Offers& offers, Batch& batch) const;
    void install(Batch batch, MapResult<Tickets> result);
    void prepare(const Flight& op, Offers offer);
    void ready(MapPlanningContext& map, const Flight& op, Preparation prepared);
    void save(const Flight& op);
    void saved(MapPlanningContext& map, const Flight& op, Storage result);
    void discard(const Flight& op);
    void withdraw(MapPlanningContext& map, const Flight& op);
    void delivered(MapPlanningContext& map, const Flight& op, const MotionResponse& response);
    void read(const Flight& op);
    void observed(MapPlanningContext& map, const Flight& op, const Observation& value);
    void feedback(const Flight& op, const MapResult<Handling>& result);
    void cancel(Destination target, std::uint32_t attempt);
    void send_cancel(const Flight& op, const wire::GetMissionResponse& current);
};

std::vector<Selection> CommandChannel::State::select(const Offers& offers, Batch& batch) const {
    batch.clear();
    std::vector<Selection> selected;
    if (!offers.environment || !std::in_range<std::uint32_t>(offers.environment->id.map_version)) return selected;
    const auto& id = offers.environment->id;
    for (const auto& [robot, draft] : offers.commands) {
        const auto prior = find_flight(motions, robot);
        if (!draft || suspended.contains(robot) || (prior && prior->phase != Phase::Settled) || stops.contains(robot)) continue;
        Destination target{id.map_id, static_cast<std::uint32_t>(id.map_version), robot,
                           draft->binding.mission.mission_id};
        const auto permit = owner.lookup(target);
        if (!permit || !valid(*permit) || permit->cancelling || permit->instance != draft->dispatch_instance) continue;
        // В особом режиме Dispatch разрешает Add только со стартовым узлом.
        // Первую движущуюся base откладываем до завершения сверки.
        if (permit->recovery && !draft->previous) continue;
        auto key = new_id();
        Offers single{offers.source, offers.checked_on, offers.environment, {{robot, draft}}};
        batch.emplace(key, Candidate{std::move(target), *permit, std::move(single)});
        selected.push_back({robot, std::move(key)});
    }
    return selected;
}

void CommandChannel::State::install(Batch batch, MapResult<Tickets> result) {
    if (!result) {
        for (const auto& [id, item] : batch) owner.report({item.target, id, Attention::InstallationFailed});
        return;
    }
    for (const auto& ticket : *result) {
        auto& item = batch.at(ticket->command_id);
        auto op = std::make_shared<Operation>();
        op->target = std::move(item.target);
        op->ticket = ticket;
        op->admission = std::move(item.admission);
        motions[op->target.robot] = op;
        prepare(op, std::move(item.offer));
    }
}

void CommandChannel::State::prepare(const Flight& op, Offers offer) {
    if (!op->ticket->command->previous) {
        transport.prepare(std::move(offer), op->admission.add_attempt,
            next<Preparation>(op, &State::ready));
        return;
    }
    transport.read(observation(*op), next<Observation>(op,
        [offer = std::move(offer)](State& self, MapPlanningContext& map, const Flight& flight, Observation current) mutable {
            if (!current && !flight->withdraw && self.owner.lookup(flight->target) == flight->admission &&
                map.check_command(flight->ticket, self.owner.now(), flight->admission.add_attempt)) {
                // Немедленный отзыв порождает новый расчёт того же продления в цикле без паузы.
                flight->deferred_update = std::move(offer);
                return;
            }
            if (!current || (flight->admission.recovery && !scoped_extension(*current))) {
                self.ready(map, flight, std::unexpected(Issue::WrongExecution));
                return;
            }
            self.ready(map, flight, PreparedRequest::update(offer, flight->target.robot, *current,
                                                            flight->admission.add_attempt));
        }));
}

void CommandChannel::State::ready(MapPlanningContext& map, const Flight& op, Preparation prepared) {
    if (!prepared) {
        notify(op, Attention::PreparationFailed);
        withdraw(map, op);
        return;
    }
    auto row = prepared->journal(op->ticket);
    if (!row || row->attempt() != op->admission.add_attempt || op->withdraw ||
        owner.lookup(op->target) != op->admission ||
        !map.check_command(op->ticket, owner.now(), op->admission.add_attempt)) {
        withdraw(map, op);
        return;
    }
    op->prepared = std::move(*prepared);
    op->record = std::move(*row);
    save(op);
}

void CommandChannel::State::save(const Flight& op) {
    op->phase = Phase::Saving;
    transport.save(op->record, next<Storage>(op, &State::saved));
}

void CommandChannel::State::saved(MapPlanningContext& map, const Flight& op, Storage result) {
    if (result != Storage::Open) {
        const bool uncertain = result == Storage::Uncertain;
        op->phase = uncertain ? Phase::SaveUncertain : Phase::Held;
        notify(op, uncertain ? Attention::StorageUncertain : Attention::JournalConflict);
        return;
    }
    if (op->cancellation()) {
        if (suspended.contains(op->target.robot)) {
            op->phase = Phase::Held;
            notify(op, Attention::ReconciliationRequired);
            return;
        }
        read(op);
        return;
    }
    if (op->withdraw || owner.lookup(op->target) != op->admission) {
        discard(op);
        return;
    }
    db::StoredControlCommand stored;
    *stored.mutable_command() = op->record;
    auto envelope = scope(*op);
    auto request = op->prepared->take(map, op->ticket, stored, owner.now());
    if (!request) {
        const auto failure = std::get_if<MapFailure>(&request.error().reason);
        if (failure && (*failure == MapFailure::OutdatedResult || *failure == MapFailure::WrongExecution)) {
            discard(op);
        } else {
            op->phase = Phase::Held;
            notify(op, Attention::ReconciliationRequired);
        }
        return;
    }
    op->phase = Phase::Sending;
    op->transmitted = true;
    notify(op, Handling::AwaitingDispatch);
    transport.send(std::move(*request), std::move(envelope), next<MotionResponse>(op, &State::delivered));
}

void CommandChannel::State::discard(const Flight& op) {
    op->phase = Phase::Discarding;
    transport.discard(op->record, next<bool>(op,
        [](State& self, MapPlanningContext& map, const Flight& flight, bool closed) {
            if (closed) self.withdraw(map, flight);
            else {
                flight->phase = Phase::DiscardUncertain;
                self.notify(flight, Attention::DiscardUncertain);
            }
        }));
}

void CommandChannel::State::withdraw(MapPlanningContext& map, const Flight& op) {
    const auto result = map.report_command(op->ticket, Delivery::CancelledBeforeSend, owner.now());
    if (!result || *result != Handling::CancelledBeforeSend) {
        op->phase = Phase::Held;
        notify(op, Attention::ReconciliationRequired);
        return;
    }
    motions.erase(op->target.robot);
    notify(op, *result);
}

void CommandChannel::State::delivered(MapPlanningContext& map, const Flight& op, const MotionResponse& response) {
    auto& request = *op->prepared;
    const auto now = owner.now();
    const auto result = std::visit([&](const auto& reply) -> MapResult<Handling> {
        using T = std::decay_t<decltype(reply)>;
        if constexpr (!std::is_same_v<T, std::monostate>) {
            if (same_session(*op, owner.lookup(op->target))) return request.acknowledge(map, op->ticket, reply, now);
        }
        return map.report_command(op->ticket, Delivery::Unknown, now);
    }, response);
    op->phase = Phase::Monitoring;
    feedback(op, result);
    if (op->phase == Phase::Monitoring && (!result || *result == Handling::Unknown)) read(op);
}

void CommandChannel::State::feedback(const Flight& op, const MapResult<Handling>& result) {
    if (!result) {
        notify(op, Attention::ReconciliationRequired);
        return;
    }
    if (*result == Handling::AwaitingState && op->phase != Phase::Settled) {
        // Dispatch уже подтвердил прогресс. До первого State адресное чтение может быть недоступно.
        op->phase = Phase::AwaitingState;
        ++op->sequence;
    } else if (*result == Handling::Accepted || *result == Handling::Rejected) {
        op->phase = Phase::Settled;
        ++op->sequence;
    }
    notify(op, *result);
}

void CommandChannel::State::read(const Flight& op) {
    if (!same_session(*op, owner.lookup(op->target))) {
        op->phase = Phase::Held;
        notify(op, Attention::ReconciliationRequired);
        return;
    }
    op->phase = Phase::Reading;
    const auto request = op->cancellation() ? observation(*op) : op->prepared->observation_request();
    transport.read(request, next<Observation>(op, &State::observed));
}

void CommandChannel::State::observed(MapPlanningContext& map, const Flight& op, const Observation& value) {
    if (!same_session(*op, owner.lookup(op->target))) {
        op->phase = Phase::Held;
        notify(op, Attention::ReconciliationRequired);
        return;
    }
    if (!value) {
        // Повторяем только чтение. Отмена ещё не передана, а результат потерянного RPC требует сверки.
        op->phase = Phase::ReadUnavailable;
        if (!op->cancellation() && !op->prepared->acknowledged())
            notify(op, Attention::ReconciliationRequired);
        return;
    }
    if (op->cancellation()) {
        const auto& id = map.environment().id;
        if (id.map_id != op->target.map || id.map_version != op->target.version ||
            (!map.dispatch_instance().empty() && map.dispatch_instance() != op->admission.instance)) {
            op->phase = Phase::Held;
            notify(op, Attention::ReconciliationRequired);
            return;
        }
        send_cancel(op, *value);
        return;
    }
    op->phase = Phase::Monitoring;
    feedback(op, op->prepared->reconcile(map, op->ticket, *value, owner.now()));
}

void CommandChannel::State::cancel(Destination target, std::uint32_t attempt) {
    const auto permit = owner.lookup(target);
    if (target.robot.empty() || target.map.empty() || !target.version || target.mission.empty() ||
        !permit || !permit->cancelling || !valid(*permit) || permit->add_attempt != attempt ||
        stops.contains(target.robot) || suspended.contains(target.robot)) return;
    const auto motion = find_flight(motions, target.robot);
    if (motion && motion->target == target && motion->admission.add_attempt == attempt && !motion->transmitted) {
        motion->withdraw = true;
        // До первого AddMission у Dispatch ещё нет этой миссии. Продление относится к уже выданному пути.
        if (!motion->ticket->command->previous) return;
    }
    auto op = std::make_shared<Operation>();
    op->target = std::move(target);
    op->admission = *permit;
    op->record = cancellation(op->target, attempt);
    stops[op->target.robot] = op;
    save(op);
}

void CommandChannel::State::send_cancel(const Flight& op, const wire::GetMissionResponse& current) {
    // CancelMission содержит только mission_id. Сверяем адресную попытку непосредственно перед вызовом.
    const auto& target = op->target;
    wire::CancelMissionRequest request;
    if (owner.lookup(target) != op->admission || !current.has_add_attempt() ||
        current.add_attempt() != op->admission.add_attempt || current.instance_id() != op->admission.instance ||
        current.mission().robot_id() != target.robot || current.mission().mission_id() != target.mission ||
        current.status().robot_id() != target.robot || current.status().mission_id() != target.mission ||
        !request.ParseFromString(op->record.request_proto()) || request.mission_id() != target.mission) {
        op->phase = Phase::Held;
        notify(op, Attention::ReconciliationRequired);
        return;
    }
    op->phase = Phase::Sending;
    op->transmitted = true;
    transport.cancel(std::move(request), next<bool>(op,
        [](State& self, MapPlanningContext&, const Flight& flight, bool ok) {
            flight->phase = Phase::Held;
            const bool acknowledged = ok && same_session(*flight, self.owner.lookup(flight->target));
            self.notify(flight, acknowledged ? Attention::WaitingForStop : Attention::ReconciliationRequired);
        }));
}

CommandChannel::CommandChannel(ChannelOwner owner, Transport transport)
    : state_(std::make_shared<State>(std::move(owner), std::move(transport))) {}

runtime::CommandSelection CommandChannel::commands() const {
    auto batch = std::make_shared<Batch>();
    const auto weak = state_->weak_from_this();
    return {
        [weak, batch](const Offers& offers) {
            if (auto self = weak.lock()) return self->select(offers, *batch);
            return std::vector<Selection>{};
        },
        [weak, batch](MapResult<Tickets> result) {
            if (auto self = weak.lock()) self->install(std::exchange(*batch, {}), std::move(result));
        }
    };
}

void CommandChannel::status(std::string instance, fms::v1::MissionStatus update) {
    const auto op = find_flight(state_->motions, update.robot_id());
    if (!op || state_->suspended.contains(update.robot_id()) || !op->transmitted ||
        op->target.mission != update.mission_id() || op->admission.instance != instance) return;
    const bool posted = state_->owner.post(
        [weak = state_->weak_from_this(), op, instance = std::move(instance),
         update = std::move(update)](MapPlanningContext& map) {
            auto self = weak.lock();
            if (!self || self->suspended.contains(op->target.robot) || !self->current(op) ||
                !same_session(*op, self->owner.lookup(op->target))) return;
            const auto result = op->prepared->observe(map, op->ticket, instance, update, self->owner.now());
            if (result) self->feedback(op, result);
        });
    if (!posted) state_->notify(op, Attention::OwnerUnavailable);
}

void CommandChannel::state_received(MapPlanningContext& map, const std::string& robot) {
    const auto op = find_flight(state_->motions, robot);
    if (!op || state_->suspended.contains(robot) || !op->transmitted || op->phase == Phase::Settled) return;
    if (const auto outcome = map.settled_command(op->ticket)) state_->feedback(op, *outcome);
}

void CommandChannel::cancel(Destination target, std::uint32_t add_attempt) {
    state_->cancel(std::move(target), add_attempt);
}

void CommandChannel::review(const std::string& robot) {
    for (const auto& op : {find_flight(state_->motions, robot), find_flight(state_->stops, robot)}) {
        if (!op) continue;
        if (op->deferred_update) {
            auto offer = std::move(*op->deferred_update);
            op->deferred_update.reset();
            state_->prepare(op, std::move(offer));
        } else if (op->phase == Phase::SaveUncertain) state_->save(op);
        else if (op->phase == Phase::DiscardUncertain) state_->discard(op);
        else if (!state_->suspended.contains(robot) &&
                 (op->phase == Phase::Monitoring || op->phase == Phase::ReadUnavailable)) state_->read(op);
    }
}

void CommandChannel::suspend(const std::string& robot) {
    state_->suspended.insert(robot);
    if (auto op = find_flight(state_->motions, robot)) {
        if (!op->transmitted) op->withdraw = true;
        else {
            const bool unresolved = op->phase != Phase::Settled && op->phase != Phase::Held;
            ++op->sequence;
            op->phase = Phase::Held;
            if (unresolved) state_->notify(op, Handling::Unknown);
        }
    }
    const auto stop = find_flight(state_->stops, robot);
    if (stop && stop->phase != Phase::Saving && stop->phase != Phase::SaveUncertain) {
        ++stop->sequence;
        stop->phase = Phase::Held;
    }
}

bool CommandChannel::journal_ready(const std::string& robot) const {
    const auto motion = find_flight(state_->motions, robot);
    const auto stop = find_flight(state_->stops, robot);
    return (!motion || motion->transmitted) && (!stop || stop->phase == Phase::Held);
}

bool CommandChannel::resume(const MapPlanningContext& map, const recovery::Ticket& ticket) {
    if (!map.can_resume(ticket)) return false;
    const auto& robot = ticket->loss.robot_id;
    if (!state_->suspended.contains(robot) || !journal_ready(robot) || state_->stops.contains(robot)) return false;
    state_->motions.erase(robot);
    state_->suspended.erase(robot);
    return true;
}

bool CommandChannel::closed(const MapPlanningContext& map, const db::CloseMissionCommandsRequest& acknowledged) {
    const auto& robot = acknowledged.robot_id();
    const auto expected = closure_request(map, robot);
    if (!expected || expected->SerializeAsString() != acknowledged.SerializeAsString()) return false;
    const auto* completion = map.recovered_completion(robot);
    for (const auto& op : {find_flight(state_->motions, robot), find_flight(state_->stops, robot)}) {
        if (!op) continue;
        if (op->target.mission != completion->mission_id || op->admission.add_attempt != completion->add_attempt ||
            !completion->command_ids.contains(op->record.command_id())) return false;
    }
    state_->motions.erase(robot);
    state_->stops.erase(robot);
    state_->suspended.erase(robot);
    return true;
}

} // namespace fleet_control::planning::dispatch
