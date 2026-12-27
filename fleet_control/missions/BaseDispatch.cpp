#include "missions/MissionRunner.hpp"
#include "missions/BaseLog.hpp"

#include <boost/asio/as_tuple.hpp>
#include <boost/asio/post.hpp>
#include <boost/asio/use_awaitable.hpp>
#include <format>
#include <spdlog/spdlog.h>

namespace dpv1 = fms::dispatch::v1;
using Dispatch = dpv1::FleetDispatch::Stub;
using traffic::GrantClock;
using traffic::wait_log;

namespace {
constexpr std::size_t kMaxExtensionBatch = 16;
constexpr auto kExtensionRetry = std::chrono::milliseconds(500);
constexpr auto kBlockedExtensionReview = std::chrono::seconds(2);
std::string_view grant_kind(traffic::GrantKind kind) {
    switch (kind) {
        case traffic::GrantKind::Extension: return "extension";
        case traffic::GrantKind::Detour: return "detour";
        case traffic::GrantKind::Deadlock: return "deadlock";
        case traffic::GrantKind::Recovery: return "recovery";
    }
    return "unknown";
}

void log_grant(const traffic::GrantAttempt& attempt, const ControlCommandJournal::Record& record,
               bool scoped, std::string_view phase, int status, traffic::GrantTime finished) {
    const auto times = attempt.durations(finished);
    const auto& d = attempt.command.decision;
    spdlog::info("[grant-timing] mission={} robot={} map={} version={} add_attempt={} step={} "
                 "step_attempt={} revision={} kind={} scoped={} attempt={} tracked_extensions={} phase={} status={} "
                 "ready_unix_us={} boundary_wait_ms={} observed_block_us={} last_denial_to_ready_us={} "
                 "planning_us={} enqueue_us={} command_age_us={} precheck_us={} journal_us={} "
                 "recheck_us={} rpc_us={} ready_to_end_us={} finished_steady_us={}",
                 record.mission_id(), record.robot_id(), record.map_id(), record.map_version(), record.attempt(),
                 record.move_node_id(), d.step_attempt, record.revision(), grant_kind(d.kind), scoped,
                 attempt.command.attempts, attempt.command.tracked_extensions, phase, status,
                 d.ready_unix_us, d.boundary_wait_ms, times.observed_block_us, times.last_denial_to_ready_us,
                 times.planning_us, times.enqueue_us, times.command_age_us, times.precheck_us, times.journal_us,
                 times.recheck_us, times.rpc_us, times.ready_to_end_us, traffic::grant_us({}, finished));
}


} // namespace

std::optional<ExtensionCommand::State> MissionRunner::extension_state(const std::string& id) const {
    const auto it = extensions_.find(id);
    if (it == extensions_.end()) return {};
    return it->second.state();
}

void MissionRunner::observe_extension(const fms::v1::MissionStatus& status) {
    auto* command = base_manager_.pending(status.mission_id());
    const auto* mission = missions_.find(status.mission_id());
    if (!command || !mission || status.robot_id() != mission->robot_id) return;
    for (const auto& step : status.steps()) {
        if (step.node_id() != command->request().move_node_id() || !step.has_move()) continue;
        const auto before = command->state();
        command->observe(step.move());
        if (before != ExtensionCommand::State::Blocked && command->state() == ExtensionCommand::State::Blocked)
            spdlog::warn("[runner] extension {} blocked: {}", status.mission_id(), command->reason());
        break;
    }
}

void MissionRunner::schedule_extension(const std::string& id, ExtensionSchedule::Time due) {
    if (base_manager_.schedule(id, due)) extension_timer_.cancel();
}

asio::awaitable<void> MissionRunner::extension_loop() {
    std::size_t batch = 0;
    while (!stopped_) {
        auto id = base_manager_.take_ready(ExtensionSchedule::Clock::now());
        if (!id) {
            batch = 0;
            // Ждём ближайшего повтора или новой готовой команды.
            extension_timer_.expires_at(base_manager_.next_due());
            co_await extension_timer_.async_wait(asio::as_tuple(asio::use_awaitable));
            continue;
        }

        co_await send_extension(*id);
        if (stopped_) co_return;
        const auto entry = extensions_.find(*id);
        if (entry != extensions_.end()) {
            if (entry->second.state() == ExtensionCommand::State::Blocked) {
                auto p = plans_.find(*id);
                const auto* mission = missions_.find(*id);
                if (p != plans_.end() && mission)
                    p->second.base_wait.finish("rejected", traffic::GrantClock::now(), wait_log(*id, mission->robot_id));
            }
            // Blocked проверяем редко и только для очистки завершившихся миссий.
            const auto retry = entry->second.state() == ExtensionCommand::State::Blocked
                ? kBlockedExtensionReview : kExtensionRetry;
            schedule_extension(*id, ExtensionSchedule::Clock::now() + retry);
        }

        if (++batch == kMaxExtensionBatch) {
            batch = 0;
            co_await asio::post(io_context_, asio::use_awaitable);
        }
    }
}

// Одна попытка отправки. Через co_await переносим копию запроса и запись
// журнала. После каждой паузы заново находим миссию и её команду.
struct MissionRunner::BaseDispatch {
    MissionRunner& runner;
    const std::string& id;
    std::uint64_t epoch;
    std::uint32_t attempt;
    dpv1::ExtendMissionRequest request;
    std::optional<traffic::GrantAttempt> timing;
    ControlCommandJournal::Handle saved;

    using State = ExtensionCommand::State;
    ExtensionCommand* current() const;
    bool defer(std::string_view stage, const traffic::DispatchCheck& issue) const noexcept;
    bool check_status(const fms::v1::MissionStatus& status) const;
    bool stage();
    bool recheck(ExtensionCommand& command, const Mission& job) const;
    traffic::DispatchCheck check_extension(const Mission& job) const;
    void finish(const grpc::Status& sent, const dpv1::ExtendMissionResponse& response) const;
    asio::awaitable<void> send();
};

ExtensionCommand* MissionRunner::BaseDispatch::current() const {
    const auto* job = runner.missions_.find(id);
    if (!job || job->state != "RUNNING" || runner.journal_attempt(id) != attempt) return nullptr;
    return runner.base_manager_.matching(request);
}

// Попытка подготовки не означает отправку роботу. Не меняем ни резерв, ни срок повтора.
bool MissionRunner::BaseDispatch::defer(std::string_view stage, const traffic::DispatchCheck& issue) const noexcept {
    try {
        auto* command = current();
        if (command && !command->dispatch_trace.observe(stage, issue)) return false;
        const auto* job = runner.missions_.find(id);
        spdlog::info("[grant-check] mission={} robot={} add_attempt={} step={} revision={} attempt={} "
                     "stage={} reason={} resource={} owner={} detail={}",
                     id, command && job ? job->robot_id : "-", attempt, request.move_node_id(), request.revision(),
                     timing ? std::to_string(timing->command.attempts) : "-", stage, issue.reason,
                     issue.resource, issue.owner, issue.detail);
    } catch (...) {} // Сбой диагностики не должен блокировать команду.
    return false;
}

bool MissionRunner::BaseDispatch::check_status(const fms::v1::MissionStatus& status) const {
    auto* command = current();
    if (!command) return defer("status", {"command_changed"});
    if (!runner.traffic_ready()) return defer("status", {"traffic_unavailable"});
    if (command->state() == State::Blocked || command->state() == State::Confirmed) return false;
    if (status.mission_id() != id || status.robot_id() != runner.missions_.find(id)->robot_id ||
        status.state() != fms::v1::MISSION_STATE_RUNNING || status.current_node_id() != request.move_node_id()) {
        command->block("mission or current step changed; reconcile before extending");
        return defer("status", {"step_changed"});
    }
    runner.observe_extension(status);
    return true;
}

bool MissionRunner::BaseDispatch::stage() {
    auto* command = current();
    if (!command) return defer("before_journal", {"command_changed"});
    if (command->state() != State::DispatchPending) return false;
    const auto& job = *runner.missions_.find(id);
    try {
        if (request.has_replace_tail()) {
            auto& plan = runner.plans_.at(id);
            const auto check = epoch != runner.mission_stream_epoch_
                ? traffic::DispatchCheck{"stream_changed"} : runner.check_detour(job, plan, request);
            if (!check.ready()) {
                defer("before_journal", check);
                runner.base_manager_.discard_detour(job.robot_id, request, attempt, bool(plan.tail_write));
                return false;
            }
        }
        // При потере ответа БД разрешаем повторную запись той же команды.
        // Перед передачей роботу проверка выездов обязательна и для этого случая.
        const bool retry = command->requires_scope() && !runner.command_journal_.all_stored(id);
        if (!retry) {
            const auto check = runner.check_joint_grant(job, *command);
            if (!check.ready()) return defer("before_journal", check);
        }
        saved = runner.stage_command(id, fms::database::v1::CONTROL_COMMAND_KIND_EXTEND_MISSION,
                                      request.SerializeAsString(), request.move_node_id(), request.revision());
        if (request.has_replace_tail()) runner.plans_.at(id).tail_write = saved;
    } catch (const std::exception& error) {
        command->block(error.what());
        spdlog::error("[journal] cannot stage extension {}: {}", id, error.what());
        return false;
    }
    return true;
}

traffic::DispatchCheck MissionRunner::BaseDispatch::check_extension(const Mission& job) const {
    if (!job.current_step || *job.current_step < 0 ||
        request.move_node_id() != std::format("s{}", *job.current_step)) return {"step_changed"};
    const auto step = static_cast<std::size_t>(*job.current_step);
    const auto plan = runner.plans_.find(id);
    const auto* graph = runner.maps_.find(job.map_id);
    const auto held = runner.traffic_routes_.find(job.robot_id);
    if (plan == runner.plans_.end() || step >= plan->second.progress.size() || !graph ||
        graph->version != plan->second.traffic_version || held == runner.traffic_routes_.end() ||
        held->second.key != id + "/" + std::to_string(attempt) + "/" + request.move_node_id() ||
        held->second.nodes.size() != request.released_nodes()) return {"extension_context"};
    return runner.check_reserved_route(*graph, held->second);
}

bool MissionRunner::BaseDispatch::recheck(ExtensionCommand& command, const Mission& job) const {
    if (command.state() != State::DispatchPending) return false;
    if (!runner.traffic_ready() || epoch != runner.mission_stream_epoch_) {
        if (request.has_replace_tail() || !recovery_move(job)) return defer("after_journal", {"traffic_or_stream"});
        command.require_scope();
    }
    if (request.has_replace_tail()) {
        const auto plan = runner.plans_.find(id);
        if (plan == runner.plans_.end() || plan->second.tail_write != saved)
            return defer("after_journal", {"tail_write_changed"});
        const auto check = runner.check_detour(job, plan->second, request);
        if (!check.ready()) return defer("after_journal", check);
    }
    // После записи можно только повторить прежнюю команду или ждать.
    const auto joint = runner.check_joint_grant(job, command);
    if (!joint.ready()) return defer("after_journal", joint);
    if (command.requires_scope()) return true;
    if (!runner.traffic_ready()) return defer("after_journal", {"traffic_unavailable"});
    if (request.has_replace_tail()) return true;
    const auto check = check_extension(job);
    return check.ready() || defer("after_journal", check);
}

asio::awaitable<void> MissionRunner::BaseDispatch::send() {
    auto* command = current();
    if (!command) {
        defer("after_journal", {"command_changed"});
        co_return;
    }
    const auto& job = *runner.missions_.find(id);
    if (!recheck(*command, job)) co_return;

    const bool scoped = command->requires_scope();
    dpv1::ExtendMissionResponse response;
    grpc::Status sent;
    if (scoped) {
        const auto permit = runner.assess_motion(id, job.robot_id, false, &request);
        if (!permit.route.granted || !runner.traffic_availability_->robot_epoch()) {
            defer("recovery", {permit.route.granted ? "robot_epoch" : "motion_denied",
                               {}, permit.route.blocking_robot, permit.route.reason});
            co_return;
        }
        dpv1::RecoveryExtendRequest envelope;
        fill_scope(*envelope.mutable_scope(), permit, job.robot_id, attempt,
                   runner.traffic_availability_->robot_epoch());
        *envelope.mutable_command() = request;
        command->dispatch_trace.rpc_started();
        if (timing) timing->rpc_started = GrantClock::now();
        sent = co_await runner.services_.call<&Dispatch::PrepareAsyncExtendMissionDuringRecovery>(
            *runner.services_.dispatch, envelope, response);
    } else {
        command->dispatch_trace.rpc_started();
        if (timing) timing->rpc_started = GrantClock::now();
        sent = co_await runner.services_.call<&Dispatch::PrepareAsyncExtendMission>(
            *runner.services_.dispatch, request, response);
    }
    if (runner.stopped_) co_return;
    if (timing) log_grant(*timing, saved->record, scoped, "dispatch",
                          static_cast<int>(sent.error_code()), GrantClock::now());
    finish(sent, response);
}

void MissionRunner::BaseDispatch::finish(const grpc::Status& sent,
                                         const dpv1::ExtendMissionResponse& response) const {
    auto* command = current();
    if (!command) return;
    if (sent.ok()) {
        command->observe(response.progress());
        if (command->state() == State::Confirmed)
            runner.schedule_extension(id, ExtensionSchedule::Clock::now());
    } else {
        switch (sent.error_code()) {
            case grpc::StatusCode::ABORTED:
                if (!request.has_replace_tail() && sent.error_message() == "scoped extension retry required")
                    command->require_scope();
                break;
            case grpc::StatusCode::FAILED_PRECONDITION:
                if (request.has_replace_tail() && sent.error_message() ==
                    "robot must confirm the current order and stop at the end of base") break;
                command->block(sent.error_message());
                break;
            case grpc::StatusCode::UNAVAILABLE:
            case grpc::StatusCode::DEADLINE_EXCEEDED:
            case grpc::StatusCode::CANCELLED:
            case grpc::StatusCode::UNKNOWN:
            case grpc::StatusCode::INTERNAL:
                // Неизвестный результат. Оставляем команду и весь резерв для сверки.
                break;
            default:
                command->block(sent.error_message());
                break;
        }
    }
    if (command->state() == State::Blocked)
        spdlog::warn("[runner] extension {} blocked: {}", id, command->reason());
}

asio::awaitable<void> MissionRunner::send_extension(const std::string& id) {
    auto* command = base_manager_.pending(id);
    if (!command) co_return;
    const auto* job = missions_.find(id);
    const bool replacing = command->request().has_replace_tail();
    if (!job || job->finished() || command->state() == ExtensionCommand::State::Confirmed) {
        const auto plan = plans_.find(id);
        if (replacing && job && !job->finished() && plan != plans_.end() && plan->second.tail_write)
            co_return; // Стрим ещё не установил подтверждённую геометрию.
        base_manager_.finish_command(id);
        // Для replace_tail сюда попадаем только после установки геометрии.
        // Снятие команды само по себе не освобождает проезд.
        if (!job || job->finished() || paired_move(*job)) wake_traffic(Wake::Cause::Command);
        co_return;
    }
    if (job->state != "RUNNING" || command->state() == ExtensionCommand::State::Blocked) co_return;
    if (!traffic_ready()) {
        if (replacing || !recovery_move(*job)) co_return;
        command->require_scope();
    }

    BaseDispatch delivery{*this, id, mission_stream_epoch_, journal_attempt(id),
                          command->request(), command->begin_timing(GrantClock::now()), {}};
    if (!command->requires_scope()) {
        dpv1::GetMissionRequest get;
        get.set_mission_id(id);
        dpv1::GetMissionResponse got;
        const auto checked = co_await services_.call<&Dispatch::PrepareAsyncGetMission>(
            *services_.dispatch, get, got);
        if (stopped_) co_return;
        if (!checked.ok()) {
            delivery.defer("status", {"get_mission", {}, {}, std::to_string(static_cast<int>(checked.error_code()))});
            co_return;
        }
        if (!delivery.check_status(got.status())) co_return;
    }
    if (!delivery.stage()) co_return;
    const bool scoped = base_manager_.pending(id)->requires_scope();
    auto& timing = delivery.timing;
    if (timing) timing->journal_started = GrantClock::now();
    const auto saved = co_await command_journal_.persist(delivery.saved);
    if (stopped_) co_return;
    if (timing) timing->journal_finished = GrantClock::now();
    if (!saved.ok()) {
        if (timing) log_grant(*timing, delivery.saved->record, scoped, "journal",
                              static_cast<int>(saved.error_code()), timing->journal_finished);
        co_return;
    }
    co_await delivery.send();
}
