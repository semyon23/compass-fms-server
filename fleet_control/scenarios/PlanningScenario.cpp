#include "PlanningScenario.hpp"

#include "assignment/PlanningAssignments.hpp"
#include "fleet/PlanningObservations.hpp"
#include "missions/DispatchStatus.hpp"
#include "unit_tests/MissionFixture.hpp"

#include <array>
#include <chrono>
#include <exception>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <variant>

namespace fleet_control::planning::scenarios {
namespace {

using namespace std::chrono_literals;
namespace fixture = maps_test::fixture;

// Узловой State в X позволяет проверить продление до того, как робот достигнет B.
traffic_planning_core::NetworkDefinition corridor() {
    return {.nodes = {{"A", {0, 0}}, {"X", {2, 0}}, {"B", {4, 0}}, {"C", {8, 0}}},
            .edges = {{"ax", "A", "X", {}, 1.}, {"xb", "X", "B", {}, 1.}, {"bc", "B", "C", {}, 1.}}};
}

compass_config::Control settings() {
    compass_config::Control control;
    control.monitoring.state_timeout = fixture::context.state_timeout;
    control.missions = {50ms, 2, 60s, 300s};
    auto& result = control.traffic;
    result.pbs_max_branches = 256;
    result.route_switch_margin = 1s;
    result.max_priority_passes = 2;
    result.minimum_robot_gap_m = fixture::context.minimum_robot_gap_m;
    result.base_length_m = 3.;
    result.base_extension_threshold_m = 2.;
    result.planning_threads = 1;
    result.planning_review_interval = 60s;
    return control;
}

runtime::Calculations calculations() {
    runtime::Calculations result;
    // Скорость машины не должна влиять на выбор кандидата в этом сценарии.
    result.assign = [](assignment::Work work) {
        return PlanningCoordinator{}.assign(std::move(work), assignment_test::frozen);
    };
    return result;
}

template<class Message>
Message transmit(const Message& source) {
    Message received;
    if (!received.ParseFromString(source.SerializeAsString())) throw std::runtime_error("Invalid protobuf");
    return received;
}

snapshots::LiveState read(const api::RobotStatus& status) {
    return snapshots::read_live_state(fixture::session.dispatch_instance, fixture::profile(), transmit(status)).value();
}

} // namespace

PlanningScenario::PlanningScenario()
    : peer(maps_test::rt::identity.factsheet_at.time_since_epoch()),
      runtime_(control_.io, settings().traffic, [this] { return control_.time; },
               [this](std::string_view id, std::exception_ptr error) { control_.errors.emplace_back(id, error); },
               calculations()) {
    runtime_.add(maps_test::prepare(maps_test::original, corridor()), automatic()).value();
}

runtime::AutomaticPlanning PlanningScenario::automatic() {
    const auto control = settings();
    auto options = runtime::movement_cycle(control, fixture::session.dispatch_instance, fixture::context.idle_tolerance_m,
        [this](MapResult<> result) {
            if (!result) failure_ = result.error();
            ++completed_;
        });
    options.missions = assignment::selection(control.missions, 60s,
        [this](MapResult<assignment::Applied> result) {
            assignments_ += result.value().bindings.size();
            ++completed_;
        });
    options.commands = runtime::CommandSelection{
        [this](const auto& offers) { return select(offers); },
        [this](MapResult<dispatch::Tickets> result) {
            const auto& tickets = result.value();
            if (tickets.empty()) return;
            if (tickets.size() != 1 || !selected_) throw std::logic_error("Unexpected ticket");
            commands_.push_back({std::move(*selected_), tickets.front()});
            selected_.reset();
        }};
    options.validated = [this](auto result) {
        if (!result) failure_ = result.error();
        ++completed_;
    };
    return options;
}

std::vector<dispatch::Selection> PlanningScenario::select(const dispatch::Offers& offers) {
    if (offers.commands.empty()) return {};
    if (offers.commands.size() != 1 || selected_) throw std::logic_error("Unexpected command batch");
    const auto& draft = offers.commands.at("R6");
    selected_ = draft->previous
        ? dispatch::PreparedRequest::update(offers, "R6", peer.current(), 0).value()
        : dispatch::PreparedRequest::start(offers, "R6").value();
    return {{"R6", "cmd-" + std::to_string(next_id_++)}};
}

void PlanningScenario::wait(const std::function<bool()>& ready) {
    if (!control_.until([&] { return !control_.errors.empty() || ready(); }))
        throw std::runtime_error("No response from the planning loop");
    if (!control_.errors.empty()) std::rethrow_exception(control_.errors.front().second);
}

void PlanningScenario::update(runtime::Update action) {
    bool done = false;
    if (!runtime_.post("floor", runtime::Update{[&](MapPlanningContext& map) {
            action(map);
            done = true;
        }})) throw std::runtime_error("Map did not accept the event");
    wait([&] { return done; });
}

void PlanningScenario::settle() {
    // Читаем и признак занятости, и номер завершения за один проход владельца карты.
    // Между проверками ждём уведомление, без задержек и опроса по таймеру.
    constexpr int max_passes_per_event = 16;
    for (int pass = 0; pass < max_passes_per_event; ++pass) {
        std::optional<std::size_t> waiting;
        update([&](MapPlanningContext& map) {
            if (map.running() || map.needs_review() || map.needs_assignment()) waiting = completed_;
        });
        if (failure_) {
            const auto code = std::visit([](auto reason) { return static_cast<int>(reason); }, failure_->reason);
            throw std::runtime_error("Planning failure " + std::to_string(failure_->reason.index()) + "/" +
                                     std::to_string(code) + " for " + failure_->robot_id);
        }
        if (!waiting) return;
        wait([&] { return completed_ != *waiting; });
    }
    throw std::runtime_error("Repeated planning without a new input");
}

PlanningFailure PlanningScenario::wait_for_failure() {
    wait([this] { return failure_.has_value(); });
    return std::exchange(failure_, {}).value();
}

api::RobotStatus PlanningScenario::sample(snapshots::Milliseconds elapsed) {
    control_.time.elapsed += elapsed;
    control_.time.wall += elapsed;
    return peer.sample(control_.time.wall.time_since_epoch());
}

snapshots::Change PlanningScenario::publish(const api::RobotStatus& status, runtime::Update after) {
    std::optional<snapshots::Change> change;
    if (!runtime_.post_state(read(status), [&](MapPlanningContext& map, const auto& id, const auto& result) {
            if (id != "R6") throw std::logic_error("Wrong robot");
            change = result.value();
            if (after) after(map);
        })) throw std::runtime_error("Map did not accept State");
    wait([&] { return change.has_value(); });
    settle();
    return *change;
}

void PlanningScenario::submit() {
    publish(sample(), [](MapPlanningContext& map) { map.set_access("R6", fixture::available()).value(); });
    update([this](MapPlanningContext& map) {
        auto mission = mission_fixture::request(job_.mission_id, 1, job_.queued_at.time_since_epoch().count());
        mission.steps = {{"C"}};
        mission.step_states.resize(1);
        if (!catalog_.accept(std::move(mission))) throw std::logic_error("Duplicate mission");
        synchronize(map);
    });
    settle();
}

void PlanningScenario::synchronize(MapPlanningContext& map) {
    const auto deferred = assignment::synchronize(map, {}, catalog_,
        [this](const auto& decisions) { return catalog_.bind(decisions); });
    if (!deferred.empty()) throw std::logic_error("Invalid scenario mission");
}

void PlanningScenario::receive_status() {
    // Продление разрешено только для подтверждённых шага и попытки из Dispatch.
    const auto& status = peer.current().status();
    auto* job = catalog_.find(status.mission_id());
    if (!job) throw std::logic_error("Unknown mission in Dispatch status");
    auto next = dispatch_status::project(*job, status);
    if (!next) throw std::logic_error("Invalid Dispatch status");
    if (next->finished()) return; // Финал требует сверки контрольной точки.
    *job = std::move(*next);
    catalog_.publish(*job, control_.time.wall.time_since_epoch().count(), "dispatch status", 0);
}

dispatch::Request PlanningScenario::send() {
    auto& exchange = command(next_to_send_);
    auto& stored = journal.emplace_back();
    *stored.mutable_command() = exchange.request.journal(exchange.ticket).value();
    dispatch::Request outgoing;
    update([&](MapPlanningContext& map) {
        outgoing = exchange.request.take(map, exchange.ticket, stored, now()).value();
    });
    ++next_to_send_;
    return std::visit([](const auto& message) -> dispatch::Request { return transmit(message); }, outgoing);
}

void PlanningScenario::cancel() {
    // Вход от внешнего обработчика отмены. Резерв по факту записи команды не снимаем.
    wire::CancelMissionRequest request;
    request.set_mission_id(job_.mission_id);
    const auto original = journal.at(0).command();
    auto* row = journal.emplace_back().mutable_command();
    row->set_command_id("cancel");
    row->set_kind(db::CONTROL_COMMAND_KIND_CANCEL_MISSION);
    row->set_mission_id(request.mission_id());
    row->set_robot_id(original.robot_id());
    row->set_map_id(original.map_id());
    row->set_map_version(original.map_version());
    row->set_attempt(original.attempt());
    row->set_request_proto(request.SerializeAsString());
    row->set_recovery_version(1);
    row->set_recovery_json("{}");
    peer.accept(transmit(request));
}

recovery::Ticket PlanningScenario::interrupt(recovery::Cause reason) {
    recovery::Ticket ticket;
    update([&](MapPlanningContext& map) {
        ticket = map.interrupt("R6", peer.current().instance_id(), now(), reason).value();
    });
    settle();
    return ticket;
}

recovery::Ticket PlanningScenario::restart_after(PlanningScenario& previous) {
    // В новый Control переносим только внешние источники. Контекст карты и команды остаются в старом.
    previous.runtime_.stop();
    control_.time = previous.control_.time;
    peer = std::move(previous.peer);
    journal = std::move(previous.journal);
    next_id_ = journal.size() + 1;
    recovery::Ticket ticket;
    update([&](MapPlanningContext& map) {
        const std::array roster{std::string{"R6"}};
        ticket = map.restart(peer.current().instance_id(), roster, now()).value().at("R6");
        if (!previous.submitted() || !catalog_.accept(*previous.submitted()))
            throw std::logic_error("Missing mission on restart");
        synchronize(map);
    });
    settle();
    return ticket;
}

MapResult<> PlanningScenario::restore(const recovery::Ticket& ticket, const api::RobotStatus& status) {
    const auto inventory = peer.inventory();
    const auto& saved = peer.checkpoint();
    const auto* live = saved.kind() == DispatchDouble::Checkpoint::ACTIVE ? &peer.current() : nullptr;
    MapResult<> outcome;
    update([&](MapPlanningContext& map) {
        auto proof = dispatch::recover_execution(ticket, {inventory, journal}, read(status), map.environment(),
                                                  job_, saved, live).value();
        outcome = map.stage_recovery(ticket, std::move(proof), control_.time, fixture::context.state_timeout);
        if (outcome && live) receive_status();
    });
    settle();
    return outcome;
}

} // namespace fleet_control::planning::scenarios
