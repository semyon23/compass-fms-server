#include "MissionRunner.hpp"
#include "missions/FinishingMove.hpp"
#include "missions/BaseLog.hpp"
#include "fleet/Availability.hpp"
#include "missions/WorkPoint.hpp"
#include "move_tail.hpp"
#include "missions/TrafficRound.hpp"
#include "missions/TrafficChanges.hpp"
#include "traffic/RoundSequence.hpp"
#include "missions/DecisionCapture.hpp"
#include "missions/PassHistory.hpp"

#include <cmath>
#include <limits>
#include <ranges>

#include <boost/asio/as_tuple.hpp>
#include <boost/asio/co_spawn.hpp>
#include <boost/asio/post.hpp>
#include <boost/asio/use_awaitable.hpp>
#include <format>
#include <google/protobuf/util/json_util.h>
#include <google/protobuf/util/time_util.h>
#include <algorithm>
#include <string_view>
#include <type_traits>
#include <spdlog/spdlog.h>

namespace dpv1 = fms::dispatch::v1;
namespace fms1 = fms::v1;
using Dispatch = dpv1::FleetDispatch::Stub;
using google::protobuf::util::TimeUtil;
using nlohmann::json;

using traffic::wait_log;

void MissionRunner::fill_scope(dpv1::MotionScope& scope, const Assessment& permit,
                               const std::string& robot, std::uint32_t attempt, std::uint64_t robot_epoch) {
    scope.set_robot_epoch(robot_epoch);
    scope.set_instance_id(permit.instance);
    scope.set_revision(permit.revision);
    scope.set_robot_id(robot);
    scope.set_add_attempt(attempt);
}

namespace {
    constexpr auto kReconnectDelay = std::chrono::seconds(2);
    constexpr auto kOverduePeriod = std::chrono::seconds(5);
    constexpr auto kLoadPoll = std::chrono::milliseconds(100);
    constexpr auto kRestorePeriod = std::chrono::seconds(2);

void log_failure(std::exception_ptr error) {
    if (!error) return;
    try {
        std::rethrow_exception(error);
    } catch (const std::exception& e) {
        spdlog::error("[runner] coroutine failed: {}", e.what());
    }
}

// "MISSION_STATE_RUNNING" → "RUNNING": имена proto-enum'ов совпадают с контрактом, без префикса
std::string without_prefix(const std::string& name, std::string_view prefix) {
    return name.starts_with(prefix) ? name.substr(prefix.size()) : name;
}

std::optional<int64_t> millis(const google::protobuf::Timestamp& time) {
    if (time.seconds() == 0 && time.nanos() == 0) {
        return std::nullopt;   // не задано
    }
    return TimeUtil::TimestampToMilliseconds(time);
}

// Действие шага из документа миссии (проверено MissionApi) → fms.v1.Action для dispatch
fms1::Action to_action(const json& item) {
    fms1::Action action;
    action.set_action_type(item.at("actionType").get<std::string>());

    std::string blocking = "HARD";   // по умолчанию; значение из factsheet робота — позже
    if (auto it = item.find("blockingType"); it != item.end() && it->is_string()) {
        blocking = it->get<std::string>();
    }
    fms1::BlockingType type = fms1::BLOCKING_TYPE_HARD;
    fms1::BlockingType_Parse("BLOCKING_TYPE_" + blocking, &type);
    action.set_blocking_type(type);

    if (auto it = item.find("descriptor"); it != item.end() && it->is_string()) {
        action.set_descriptor_(it->get<std::string>());
    }
    if (auto params = item.find("actionParameters"); params != item.end() && params->is_array()) {
        for (const auto& param : *params) {
            auto* parameter = action.add_parameters();
            parameter->set_key(param.at("key").get<std::string>());
            // Значение любого типа JSON → google.protobuf.Value
            (void)google::protobuf::util::JsonStringToMessage(param.at("value").dump(), parameter->mutable_value());
        }
    }
    return action;
}

}

bool MissionRunner::can_replan_actions(const json& actions) {
    // Control кладёт действия только на конечный узел. Dispatch сверяет
    // это с фактическим заказом перед изменением его horizon.
    return std::ranges::all_of(actions, [](const json& action) {
        const auto type = action.find("actionType");
        return type != action.end() && type->is_string() &&
               fms::move_tail::is_load_action(type->get_ref<const std::string&>());
    });
}

MissionRunner::MissionRunner(asio::io_context& io_context, Services& services, MissionStore& missions, MapStore& maps)
    : io_context_(io_context),
      services_(services),
      missions_(missions),
      maps_(maps),
      reconnect_timer_(io_context),
      overdue_timer_(io_context),
      restore_timer_(io_context),
      uncertain_timer_(io_context),
      extension_timer_(io_context),
      traffic_timer_(io_context),
      checkpoint_timer_(io_context),
      command_journal_(services),
      journal_timer_(io_context) {}

void MissionRunner::start() {
    asio::co_spawn(io_context_, watch_dispatch(), log_failure);
    asio::co_spawn(io_context_, overdue_loop(), log_failure);
    asio::co_spawn(io_context_, restore_loop(), log_failure);
    asio::co_spawn(io_context_, uncertain_loop(), log_failure);
    asio::co_spawn(io_context_, extension_loop(), log_failure);
    asio::co_spawn(io_context_, traffic_loop(), log_failure);
    asio::co_spawn(io_context_, journal_startup(), log_failure);
    asio::co_spawn(io_context_, checkpoint_loop(), log_failure);
    asio::co_spawn(io_context_, inventory_loop(), log_failure);
}

void MissionRunner::stop() {
    stopped_ = true;
    if (stream_) {
        stream_->context().TryCancel();   // read() вернёт false, корутина выйдет
    }
    reconnect_timer_.cancel();
    overdue_timer_.cancel();
    restore_timer_.cancel();
    uncertain_timer_.cancel();
    extension_timer_.cancel();
    traffic_timer_.cancel();
    journal_timer_.cancel();
    checkpoint_timer_.cancel();
    inventory_timer_.cancel();
}

// ==================================================================== отправка в dispatch

void MissionRunner::start_mission(Mission& mission, const std::string& start_node, bool scoped,
                                  std::optional<InitialRoute> initial) {
    if (!sending_.insert(mission.id).second) return;
    local_adds_.insert(mission.id);
    asio::co_spawn(io_context_, send(mission.id, start_node, scoped, std::move(initial)), log_failure);
}

asio::awaitable<void> MissionRunner::send(std::string mission_id, std::string start_node, bool scoped,
                                          std::optional<InitialRoute> initial) {
    Mission* mission = missions_.find(mission_id);
    if (!mission || mission->state != "ASSIGNED") {
        sending_.erase(mission_id);
        co_return;
    }
    if (initial) {
        const auto* graph = maps_.find(mission->map_id);
        if (!graph || graph->version != initial->map_version || initial->path.nodes.empty() ||
            graph->find_node(start_node) != initial->path.nodes.front()) {
            sending_.erase(mission_id);
            local_adds_.erase(mission_id);
            back_to_queue(*mission, "initial route is stale");
            co_return;
            }
    }
    const auto* graph = maps_.find(mission->map_id);
    const auto from = graph ? graph->find_node(start_node) : std::nullopt;
    std::optional<routing::Route> follow_up;
    if (from && !work_point_assignment(*mission, *graph, mission->robot_id, *from, &follow_up,
                                       initial && initial->require_exit)) {
        sending_.erase(mission_id);
        local_adds_.erase(mission_id);
        back_to_queue(*mission, "work point or robot state changed before AddMission");
        co_return;
    }
    std::string why;
    std::optional<fms1::Mission> built = build(*mission, start_node, why,
        initial ? &*initial : nullptr, follow_up ? &*follow_up : nullptr);
    if (!built) {
        sending_.erase(mission_id);
        finish(*mission, "FAILED", MissionError{"NO_ROUTE", why});
        co_return;
    }

    dpv1::AddMissionRequest request;
    *request.mutable_mission() = std::move(*built);
    request.set_attempt(journal_attempt(mission_id));
    const auto staged_epoch = mission_stream_epoch_;
    ControlCommandJournal::Handle saved_command;
    try {
        saved_command = stage_command(mission_id,
            fms::database::v1::CONTROL_COMMAND_KIND_ADD_MISSION, request.SerializeAsString());
    } catch (const std::exception& error) {
        sending_.erase(mission_id);
        traffic_fault_ = true;
        spdlog::error("[journal] cannot stage AddMission {}: {}", mission_id, error.what());
        co_return;
    }
    asio::steady_timer retry(io_context_);
    for (;;) {
        if (stopped_) { sending_.erase(mission_id); co_return; }
        mission = missions_.find(mission_id);
        if (!mission || mission->state != "ASSIGNED") {
            sending_.erase(mission_id);
            co_return;
        }
        const auto saved = co_await command_journal_.persist(saved_command);
        if (saved.ok()) break;
        retry.expires_after(std::chrono::seconds(1));
        co_await retry.async_wait(asio::as_tuple(asio::use_awaitable));
    }
    mission = missions_.find(mission_id);
    if (stopped_ || !mission || mission->state != "ASSIGNED") {
        sending_.erase(mission_id);
        co_return;
    }
    if (checkpoint_jobs_.contains(mission_id)) {
        sending_.erase(mission_id);
        co_return;
    }
    dpv1::AddMissionResponse response;
    std::string addressed_instance;
    grpc::Status status;
    // Once a recovery check is needed, this Add must keep the addressed RPC
    // even if the global stream reopens while the journal write is pending.
    scoped = scoped || staged_epoch != mission_stream_epoch_ || !traffic_snapshot_ || !checkpoint_jobs_.empty();
    for (;;) {
        mission = missions_.find(mission_id);
        if (stopped_ || !mission || mission->state != "ASSIGNED" || checkpoint_jobs_.contains(mission_id)) {
            sending_.erase(mission_id);
            co_return;
        }
        if (mission->transit_yield && traffic_ready() && !transit_yield_current(*mission)) {
            sending_.erase(mission_id);
            co_await journaled_cancel(mission_id, "transit yield expired or parking requested");
            co_return;
        }
        const auto& plan = plans_.at(mission_id);
        const auto* live = traffic_availability_->live_status(mission->robot_id);
        // В заказе из одного узла действие доступно уже в начальной base.
        // После ACK повторно проверяем зависимость на этой же остановке.
        if (!live || !work_point::load_fits(*mission, *live) ||
            (plan.routes.front().size() == 1 && !point_entry(*mission, plan, 0, true))) {
            retry.expires_after(std::chrono::milliseconds(500));
            co_await retry.async_wait(asio::as_tuple(asio::use_awaitable));
            continue;
        }
        if (scoped) {
            if (recovery_move(*mission)) {
                const auto permit = assess_motion(mission_id, mission->robot_id, true, nullptr);
                if (permit.route.granted && traffic_availability_->robot_epoch()) {
                    dpv1::RecoveryAddRequest envelope;
                    fill_scope(*envelope.mutable_scope(), permit, mission->robot_id,
                               request.attempt(), traffic_availability_->robot_epoch());
                    *envelope.mutable_command() = request;
                    addressed_instance = permit.instance;
                    add_rpc_started_.insert(mission_id);
                    status = co_await services_.call<&Dispatch::PrepareAsyncAddMissionDuringRecovery>(
                        *services_.dispatch, envelope, response);
                    if (status.error_code() != grpc::StatusCode::ABORTED ||
                        status.error_message() != "recovery admission changed before claim") break;
                    add_rpc_started_.erase(mission_id);
                }
            } else if (traffic_ready()) {
                // A previously assigned ordinary mission can resume when the fleet recovers.
                scoped = false;
                continue;
            }
        } else if (traffic_ready()) {
            add_rpc_started_.insert(mission_id);
            status = co_await services_.call<&Dispatch::PrepareAsyncAddMission>(*services_.dispatch, request, response);
            break;
        } else if (!traffic_snapshot_ || !checkpoint_jobs_.empty()) {
            scoped = true;
        }
        retry.expires_after(std::chrono::milliseconds(500));
        co_await retry.async_wait(asio::as_tuple(asio::use_awaitable));
    }
    sending_.erase(mission_id);

    mission = missions_.find(mission_id);   // пока ждали — могли отменить: ссылки больше нет
    if (status.ok() && (response.status().mission_id() != mission_id ||
                        response.status().robot_id() != request.mission().robot_id())) {
        status = grpc::Status{grpc::StatusCode::UNKNOWN, "Add reply identity mismatch"};
    }
    if (status.ok()) {
        // Из памяти исчезают только завершённые миссии. Не шлём новую
        // отмену по позднему успешному ответу уже завершённой миссии.
        if (!mission) co_return;
        spdlog::info("[runner] mission {} sent to robot {}", mission_id, mission->robot_id);
        // Стрим статусов мог обогнать ответ на AddMission: тогда в миссии уже статус свежее этого
        if (mission->state == "ASSIGNED") {
            apply(*mission, response.status());
        }
        if (scoped && (!traffic_snapshot_ || mission_stream_instance_ != addressed_instance) &&
            missions_.find(mission_id)) queue_checkpoint(mission_id);
        co_return;
    }
    if (!mission || mission->finished()) co_return;
    // Статус из стрима либо намерение отмены новее ответа отправки.
    if (mission->state != "ASSIGNED") co_return;
    switch (status.error_code()) {
        case grpc::StatusCode::NOT_FOUND:
        case grpc::StatusCode::FAILED_PRECONDITION: {
            auto& attempt = journal_attempts_[mission_id];
            if (attempt == std::numeric_limits<std::uint32_t>::max()) {
                traffic_fault_ = true;
                spdlog::error("[journal] assignment attempt overflow: {}", mission_id);
                break;
            }
            // Доказанный отказ Add снимает только стартовый узел этой попытки.
            base_manager_.reject_start(mission->robot_id, mission_id + "/" + std::to_string(attempt) + "/s0");
            add_rpc_started_.erase(mission_id);
            local_adds_.erase(mission_id);
            ++attempt; // Только доказанный отказ, НЕ тайм-аут.
            back_to_queue(*mission, status.error_message());
            break;
        }
        case grpc::StatusCode::INVALID_ARGUMENT:
        case grpc::StatusCode::UNIMPLEMENTED:
            finish(*mission, "FAILED", MissionError{
                "INTERNAL", "dispatch rejected the mission: " + status.error_message()});
            break;
        default:
            // Не повторять AddMission: dispatch мог уже принять и закончить её.
            uncertain_.insert(mission_id);
            queue_checkpoint(mission_id);
            spdlog::warn("[runner] mission {}: send outcome unknown: {}",
                         mission_id, status.error_message());
    }
}

std::optional<fms1::Mission> MissionRunner::build(const Mission& mission, const std::string& start_node,
                                                 std::string& why, const InitialRoute* initial,
                                                 const routing::Route* follow_up) {
    const Graph* graph = maps_.find(mission.map_id);
    routing::Router* router = maps_.router(mission.map_id);
    if (!graph) {
        why = "map " + mission.map_id + " no longer exists";
        return std::nullopt;
    }
    auto from = graph->find_node(start_node);
    if (!from) {
        why = "robot node " + start_node + " is not on map " + mission.map_id;
        return std::nullopt;
    }

    fms1::Mission result;
    result.set_mission_id(mission.id);
    result.set_robot_id(mission.robot_id);
    Plan plan;
    plan.traffic_version = graph->version;

    for (size_t i = 0; i < mission.steps.size(); ++i) {
        const MissionStep& step = mission.steps[i];
        auto node = graph->find_node(step.node_id);

        if (!node) {
            why = std::format("step {}: node {} is no longer on map {}", i, step.node_id, mission.map_id);
            return std::nullopt;
        }

        std::optional<routing::Route> calculated;
        // Первый шаг находится под роботом. Сохранённый выезд — маршрут
        // второго шага; разрешение на движение выдаст обычный трафик.
        const auto* assigned = i == 0 && !follow_up ? initial : nullptr;
        const auto* departure = i == 1 ? follow_up : nullptr;
        const auto* route = assigned ? &assigned->path : departure;
        if (!route) {
            calculated = router->route(*from, graph->arrival_nodes(*node));
            if (calculated) route = &*calculated;
        }

        if (!route) {
            why = std::format("no route to step {} ({})", i, step.node_id);
            return std::nullopt;
        }

        auto* item = result.add_nodes();
        item->set_id(std::format("s{}", i));
        item->set_name(step.node_id);
        auto* move = item->mutable_move();
        std::vector<std::string> ids;
        for (size_t k = 0; k < route->nodes.size(); ++k) {
            const bool last = k + 1 == route->nodes.size();
            auto* point = move->add_nodes();
            *point = traffic::route_node(*graph, route->nodes[k], last);
            if (last) {
                for (const auto& action : step.actions) {
                    *point->add_actions() = to_action(action);
                }
            }
            ids.push_back(point->node_id());
        }
        std::vector<std::string> edge_ids;
        for (uint32_t edge_index : route->edges) {
            const GraphEdge& edge = graph->edges[edge_index];
            *move->add_edges() = traffic::route_edge(edge);
            edge_ids.push_back(edge.id);
        }

        move->set_released_nodes(1);

        plan.routes.push_back(std::move(ids));
        plan.edges.push_back(std::move(edge_ids));
        plan.traffic_detours.push_back(departure || (assigned && assigned->traffic_detour));
        plan.seconds.push_back(route->seconds);

        // Пока трафик не подключён, control разрешает весь шаг.
        // Начальный прогресс нужен и до первого сообщения dispatch.
        fms1::MoveProgress progress;
        progress.set_last_node_id(move->nodes(0).node_id());
        progress.set_last_node_index(0);
        progress.set_released_nodes(1);
        progress.set_total_nodes(static_cast<std::uint32_t>(move->nodes_size()));

        plan.progress.push_back(std::move(progress));

        from = route->nodes.back();   // следующий шаг — оттуда, где закончился этот
    }
    plan.last_node = start_node;
    plans_[mission.id] = std::move(plan);
    return result;
}

bool MissionRunner::update_plan(Plan& plan, const fms1::MissionStatus& status,
                                const ExtensionCommand* extension) {

    bool changed = plan.status_instance != mission_stream_instance_;
    plan.status_instance = mission_stream_instance_;
    plan.step_attempts.resize(plan.progress.size());
    for (size_t i = 0; i < plan.progress.size(); ++i) {
        const std::string step_id = std::format("s{}", i);
        const auto attempt = std::exchange(plan.step_attempts[i], 0U);

        for (const auto& step : status.steps()) {
            if (step.node_id() != step_id || !step.has_move()) {
                continue;
            }

            const auto& progress = step.move();
            plan.step_attempts[i] = step.attempts();
            if (progress.revision() < plan.progress[i].revision()) break;
            const bool command = extension && extension->request().move_node_id() == step_id;
            const auto observe_wait = [&] {
                if (status.current_node_id() != step_id || status.state() != fms1::MISSION_STATE_RUNNING) return;
                const auto now = traffic::GrantClock::now();
                const auto write = wait_log(status.mission_id(), status.robot_id());
                if (command && extension->state() == ExtensionCommand::State::Blocked)
                    return plan.base_wait.finish("rejected", now, write);
                plan.base_wait.observe({i, step.attempts(), progress.last_node_index()}, progress, now, write);
                if (command && extension->request().revision() > progress.revision()) {
                    plan.base_wait.note("queued");
                    plan.base_wait.publish(now, write);
                }
            };
            if (command && extension->request().has_replace_tail() &&
                plan.progress[i].revision() < extension->request().revision() &&
                progress.revision() >= extension->request().revision()) {
                // До подтверждения Live Map показывает предыдущий путь.
                if (!extension->install_tail(progress, plan.routes[i], plan.edges[i])) {
                    // До установки нового пути учитываем ожидание и отказ, но не успех.
                    if (extension->state() != ExtensionCommand::State::Confirmed) observe_wait();
                    else plan.base_wait.finish("interrupted", traffic::GrantClock::now(),
                                               wait_log(status.mission_id(), status.robot_id()));
                    break;
                }
                plan.traffic_detours[i] = true;
                plan.tail_write.reset();
            }

            // Копируем весь прогресс, включая сброс ожидания,
            // новую revision и текст отказа обновления.
            // Сравниваем только принятый прогресс после установки нового хвоста.
            if (status.current_node_id() == step_id)
                changed |= attempt != step.attempts() || traffic::TrafficChanges::progress(plan.progress[i], progress);
            plan.progress[i] = progress;
            observe_wait();

            if (status.current_node_id() == step_id) {
                const size_t at = step.move().last_node_index();

                if (i < plan.routes.size() &&
                    at < plan.routes[i].size()) {
                    plan.last_node = plan.routes[i][at];
                    }
            }

            break;
        }
    }
    return changed;
}

// ==================================================================== статусы

void MissionRunner::copy_status(Mission& mission, const fms1::MissionStatus& status) {
    const auto old_state = mission.state;
    mission.state = without_prefix(fms1::MissionState_Name(status.state()), "MISSION_STATE_");
    // Старый RUNNING не отменяет намерение оператора.
    // Терминальный COMPLETED/FAILED/CANCELED сохраняем как фактический итог.
    if (old_state == "CANCELING" && !mission.finished()) {
        mission.state = "CANCELING";
    }

    if (!mission.started_at_ms) {
        mission.started_at_ms = millis(status.started_at());
    }
    if (auto finished = millis(status.finished_at())) {
        mission.finished_at_ms = finished;
    }
    // current_node_id — "sN": номер шага
    mission.current_step.reset();
    if (status.current_node_id().starts_with('s')) {
        mission.current_step = std::stoi(status.current_node_id().substr(1));
    }

    for (const auto& step : status.steps()) {
        if (!step.node_id().starts_with('s')) {
            continue;
        }
        const auto index = static_cast<size_t>(std::stoi(step.node_id().substr(1)));
        if (index >= mission.step_states.size()) {
            continue;
        }
        StepState& state = mission.step_states[index];
        state.state = without_prefix(fms1::StepState_Name(step.state()), "STEP_STATE_");
        state.started_at_ms = millis(step.started_at());
        state.finished_at_ms = millis(step.finished_at());
        state.waiting_for_traffic = step.has_move() && step.move().waiting_for_release();
        state.actions = json::array();
        for (const auto& action : step.actions()) {
            state.actions.push_back({{"actionId", action.action_id()},
                                     {"actionType", action.action_type()},
                                     {"status", without_prefix(fms1::ActionStatus_Name(action.status()), "ACTION_STATUS_")}});
        }

    }
    if (status.has_error()) {
        mission.error = MissionError{without_prefix(fms1::MissionErrorCode_Name(status.error().code()), "MISSION_ERROR_CODE_"),
                                     status.error().message()};
    }
}

void MissionRunner::apply(Mission& mission, const fms1::MissionStatus& status, std::uint64_t final_version) {

    if (mission.finished() || status.robot_id() != mission.robot_id) {
        return;
    }

    if (status.mission_id() != mission.id) return;
    const bool final = status.state() == fms1::MISSION_STATE_COMPLETED ||
                       status.state() == fms1::MISSION_STATE_FAILED ||
                       status.state() == fms1::MISSION_STATE_CANCELED;
    if (!final_version && (final || checkpoint_jobs_.contains(mission.id))) {
        auto last = waiting_plans_.find(mission.id);
        if (last == waiting_plans_.end() ||
            TimeUtil::TimestampToNanoseconds(status.updated_at()) >=
                TimeUtil::TimestampToNanoseconds(last->second.updated_at()))
            waiting_plans_[mission.id] = status;
        queue_checkpoint(mission.id);
        return;
    }
    bool progress_changed = false;
    if (!final_version) observe_extension(status);

    uncertain_.erase(mission.id);
    auto plan = plans_.find(mission.id);
    if (plan != plans_.end() && status.state() != fms1::MISSION_STATE_RUNNING)
        plan->second.base_wait.finish("interrupted", traffic::GrantClock::now(), wait_log(mission.id, mission.robot_id));

    if (!final_version && plan != plans_.end()) {
        auto& current = plan->second;
        const auto extension = extensions_.find(mission.id);
        const auto* departure = mission.transit_yield && status.current_node_id() == "s0" && !current.progress.empty()
            ? &current.progress.front() : nullptr;
        const auto before = departure ? departure->confirmed_revision() : 0U;
        progress_changed = update_plan(current, status,
            extension == extensions_.end() ? nullptr : &extension->second);
        // Первая подтверждённая выдача с движением. Повторы State сохраняют этот срок.
        if (departure && status.state() == fms1::MISSION_STATE_RUNNING &&
            departure->confirmed_revision() > before && departure->confirmed_revision() == departure->revision() &&
            departure->released_nodes() > 1 && departure->last_node_index() == 0 && departure->update_rejected().empty()) {
            current.transit_start.confirm(departure->confirmed_revision(), traffic::TransitStart::Clock::now());
        }
        if (extension != extensions_.end() &&
            extension->second.state() == ExtensionCommand::State::Confirmed && !current.tail_write) {
            schedule_extension(mission.id, ExtensionSchedule::Clock::now());
        }
    } else if (!final_version) {
        waiting_plans_[mission.id] = status;
    }

    if (!final_version && plan != plans_.end()) {
        try {
            for (std::size_t i = 0;
                 i < plan->second.progress.size(); ++i) {
                const auto step_id = "s" + std::to_string(i);

                for (const auto& step : status.steps()) {
                    const auto held =
                        traffic_routes_.find(mission.robot_id);

                    const bool finishing_held =
                        step.state() == fms1::STEP_STATE_COMPLETED &&
                        held != traffic_routes_.end() &&
                        held->second.key ==
                            mission.id + "/" + std::to_string(journal_attempt(mission.id)) + "/" + step_id;

                    if (step.node_id() == step_id &&
                        step.has_move() &&
                        (finishing_held ||
                         status.current_node_id() == step_id)) {
                        track_traffic(mission, plan->second, i);
                         }
                }
                 }
        } catch (const std::exception& error) {
            traffic_fault_ = true;
            spdlog::error(
                "[traffic] grants blocked: {}", error.what());
        }
    }

    const json before = mission_json(mission);
    const std::string old_state = mission.state;

    const auto old_step = mission.current_step;
    copy_status(mission, status);

    // Изменение MoveProgress может не затронуть документ миссии.
    if (mission.state != "RUNNING") {
        if (mission.state != old_state) wake_traffic(Wake::Cause::Context);
    } else if ((progress_changed || old_step != mission.current_step || mission.state != old_state) &&
               paired_move(mission)) {
        wake_traffic(Wake::Cause::Progress);
    }

    if (mission_json(mission) == before) {
        return;   // dispatch прислал то же самое — писать нечего
    }
    if (mission.state != old_state) {
        spdlog::info("[runner] mission {}: {} → {}", mission.id, old_state, mission.state);
    }
    if (!mission.finished()) {
        // В CANCELING dispatch переводит только по CancelMission, а его шлёт control по команде оператора.
        // Стрим может обогнать ответ на CancelMission — тогда причину для истории ставим здесь (c3)
        const bool canceling = mission.state == "CANCELING" && old_state != "CANCELING";
        missions_.changed(mission, canceling ? "canceled by operator" : "");
        return;
    }
    // The checkpoint job retains ownership until storage acknowledges the final
    // and a current robot observation can take over the corridor.
    if (extensions_.contains(mission.id)) schedule_extension(mission.id, ExtensionSchedule::Clock::now());
    missions_.changed(mission, "", final_version);
}

void MissionRunner::back_to_queue(Mission& mission, const std::string& why) {
    spdlog::warn("[runner] mission {} back to the queue ({}): {}", mission.id, mission.robot_id, why);
    checkpoint_jobs_.erase(mission.id);
    wake_traffic(Wake::Cause::Context);
    uncertain_.erase(mission.id);
    mission.state = "QUEUED";
    mission.robot_id.clear();
    mission.assigned_at_ms.reset();

    plans_.erase(mission.id);
    waiting_plans_.erase(mission.id);
    // Не будим назначение сразу: робот, которого dispatch счёл занятым, тут же получил бы её снова.
    // Следующая попытка — по страховочному таймеру назначения (5 с) или по любому событию
    missions_.changed(mission, why);
}

void MissionRunner::finish(Mission& mission, const std::string& state, std::optional<MissionError> error, const std::string& why) {
    mission.state = state;
    mission.finished_at_ms = now_ms();
    wake_traffic(Wake::Cause::Context);
    mission.error = std::move(error);
    for (auto& step : mission.step_states) {
        if (step.state == "PENDING" || step.state == "RUNNING") {
            step.state = "CANCELED";
        }
    }
    spdlog::info("[runner] mission {} {}{}", mission.id, state, mission.error ? ": " + mission.error->message : "");
    const std::string robot_id = mission.robot_id;
    plans_.erase(mission.id);
    waiting_plans_.erase(mission.id);
    command_journal_.forget(mission.id);
    if (!checkpoint_jobs_.contains(mission.id)) journal_attempts_.erase(mission.id);
    add_rpc_started_.erase(mission.id);
    local_adds_.erase(mission.id);
    if (extensions_.contains(mission.id)) schedule_extension(mission.id, ExtensionSchedule::Clock::now());
    missions_.changed(mission, why);   // завершённая уходит из памяти: mission дальше не трогаем
    release_next(robot_id, false, "");
}

std::vector<MissionRunner::Finishing> MissionRunner::finishing_moves(
    const Graph& graph, routing::Router& router, ForecastScope scope) const {
    std::vector<Finishing> result;
    if (!traffic_ready()) return result;
    const auto now = now_ms();
    for (const auto& [robot, base] : traffic_routes_) {
        if (!base.terminal_parking || base.map != graph.map_id || next_.contains(robot)) continue;
        const auto* state = traffic_availability_->live_status(robot, mission_stream_instance_);
        if (!state || !traffic_availability_->charge_allows_work(*state)) continue;
        const auto sample = millis(state->last_state_at());
        const auto* m = missions_.find(state->mission_id());
        if (!sample || !m || !m->current_step || *m->current_step < 0 || extensions_.contains(m->id)) continue;
        if (scope == ForecastScope::Missions && !m->yield_from.empty()) continue;
        const auto step = static_cast<std::size_t>(*m->current_step);
        const auto it = plans_.find(m->id);
        if (it == plans_.end() || it->second.status_instance != mission_stream_instance_ ||
            it->second.traffic_version != graph.version || step >= it->second.progress.size() ||
            step >= it->second.step_attempts.size() || it->second.step_attempts[step] != 1 ||
            base.key != std::format("{}/{}/s{}", m->id, journal_attempt(m->id), step) ||
            !assignment::finishing_move(*m, graph, base, it->second.progress[step], *state, now - *sample))
            continue;

        const auto seconds = assignment::remaining_seconds(base, router);
        if (std::isfinite(seconds)) result.push_back({robot, base.nodes.back(), seconds});
    }
    return result;
}

void MissionRunner::release_next(const std::string& robot_id, bool completed, const std::string& end_node) {
    auto it = next_.find(robot_id);
    if (it == next_.end()) {
        return;
    }
    const std::string next_id = it->second.mission_id;
    next_.erase(it);
    Mission* next = missions_.find(next_id);
    if (!next || next->state != "ASSIGNED") {
        return;   // её уже отменили
    }
    if (completed && !end_node.empty()) {
        start_mission(*next, end_node);   // маршрут — от того места, где робот закончил
    } else {
        back_to_queue(*next, "the current mission of the robot did not complete");
    }
}

bool MissionRunner::is_next(const std::string& mission_id) const {
    return std::ranges::any_of(next_, [&](const auto& item) { return item.second.mission_id == mission_id; });
}

// Раз в 5 с: текущая миссия затянулась (робот застрял) — следующую отдать в очередь, пусть едет другой
asio::awaitable<void> MissionRunner::overdue_loop() {
    while (!stopped_) {
        overdue_timer_.expires_after(kOverduePeriod);
        co_await overdue_timer_.async_wait(asio::as_tuple(asio::use_awaitable));
        const int64_t now = now_ms();
        for (auto it = next_.begin(); it != next_.end();) {
            if (it->second.deadline_ms > now) {
                ++it;
                continue;
            }
            const std::string next_id = it->second.mission_id;
            it = next_.erase(it);
            if (Mission* next = missions_.find(next_id); next && next->state == "ASSIGNED") {
                back_to_queue(*next, "the current mission of the robot takes too long");
            }
        }
    }
}

// ==================================================================== стрим и сверка

void MissionRunner::interrupt_base_waits() {
    // Без непрерывного потока нельзя приписывать паузу прежней причине.
    const auto now = traffic::GrantClock::now();
    for (auto& [id, plan] : plans_) {
        const auto* mission = missions_.find(id);
        plan.base_wait.finish("interrupted", now, wait_log(id, mission ? mission->robot_id : std::string_view{}));
    }
}

asio::awaitable<void> MissionRunner::watch_dispatch() {
    // Сверка со снимком dispatch — только по миссиям и картам из базы: раньше времени она не найдёт своих
    // миссий — не заметит потерянных и не восстановит маршруты (T1.0b)
    while (!stopped_ &&
       !(missions_.loaded() && maps_.loaded() && journal_loaded_)) {
        reconnect_timer_.expires_after(kLoadPoll);
        co_await reconnect_timer_.async_wait(asio::as_tuple(asio::use_awaitable));
       }

    while (!stopped_) {
        StreamRPC rpc{services_.grpc_context};
        stream_ = &rpc;
        dpv1::StreamMissionStatusRequest request;   // все роботы
        dpv1::MissionStatusUpdate update;
        if (co_await rpc.start(*services_.dispatch, request, asio::use_awaitable)) {
            while (co_await rpc.read(update, asio::use_awaitable)) {
                on_update(update);
            }
        }
        if (traffic_snapshot_) {
            traffic_snapshot_ = false;
            wake_traffic(Wake::Cause::Context);
            ++mission_stream_epoch_;
            interrupt_base_waits();
            mission_stream_instance_.clear();
            invalidate_inventory();
            for (const auto* m : missions_.active()) {
                if (m->state == "QUEUED" || is_next(m->id)) continue;
                if (sending_.contains(m->id) && !add_rpc_started_.contains(m->id)) continue;
                queue_checkpoint(m->id);
            }
            for (auto& [id, job] : checkpoint_jobs_) {
                ++job->epoch;
                waiting_plans_.erase(id);
            }
        }
        grpc::Status status = co_await rpc.finish(asio::use_awaitable);
        stream_ = nullptr;
        if (stopped_) {
            break;
        }
        spdlog::warn("[runner] dispatch mission stream closed: {}", status.error_message());
        reconnect_timer_.expires_after(kReconnectDelay);
        co_await reconnect_timer_.async_wait(asio::as_tuple(asio::use_awaitable));
    }
}

void MissionRunner::on_update(const dpv1::MissionStatusUpdate& update) {
    pass_trace_.update(update, mission_stream_instance_);
    if (update.has_snapshot()) {
        reconcile(update.snapshot());
        wake_traffic(Wake::Cause::Context);
    } else if (update.has_status()) {
        // Миссии не из control (тесты шлют AddMission в dispatch напрямую) — не наши, пропускаем
        if (Mission* mission = missions_.find(update.status().mission_id())) {
            apply(*mission, update.status());
        }
    }
}

void MissionRunner::reconcile(
    const dpv1::MissionSnapshot& snapshot) {

    if (!traffic_snapshot_ || mission_stream_instance_ != snapshot.instance_id()) {
        ++mission_stream_epoch_;
        interrupt_base_waits();
        invalidate_inventory();
    }
    mission_stream_instance_ = snapshot.instance_id();
    traffic_snapshot_ = true;

    std::set<std::string> in_dispatch;

    for (const auto& status : snapshot.missions()) {
        in_dispatch.insert(status.mission_id());

        Mission* mission = missions_.find(status.mission_id());
        if (!mission) {
            continue;
        }

        apply(*mission, status);
        request_restore(status.mission_id());
    }

    int uncertain = 0;

    for (Mission* mission : missions_.active()) {
        if (mission->state == "QUEUED" ||
            in_dispatch.contains(mission->id) ||
            sending_.contains(mission->id) ||
            is_next(mission->id)) {
            continue;
            }

        // Отсутствие в снимке не запрещает позднюю доставку AddMission.
        uncertain_.insert(mission->id);
        waiting_plans_.erase(mission->id);
        queue_checkpoint(mission->id);
        ++uncertain;
    }

    spdlog::info(
        "[runner] connected to dispatch: {} missions there, {} unresolved",
        snapshot.missions_size(), uncertain);
}
// Маршруты — ровно те, что ушли роботу: из миссии в dispatch, а не построенные заново (карта могла измениться).
// Время шагов — по графу от начала до конца маршрута: нужно только для оценки «скоро свободен» (c1b)
asio::awaitable<void> MissionRunner::restore(std::string mission_id, Job job, std::uint64_t epoch,
                                           RecoveryCommands commands,
                                           std::optional<execution_recovery::Authority> authority) {
    if (stopped_) {
        co_return;
    }

    dpv1::GetMissionRequest request;
    request.set_mission_id(mission_id);

    dpv1::GetMissionResponse response;
    grpc::Status status =
        co_await services_.call<&Dispatch::PrepareAsyncGetMission>(
            *services_.dispatch, request, response);

    if (stopped_) {
        co_return;
    }

    // За время RPC миссия могла завершиться, вернуться в очередь
    // или уже получить маршрут другим путём.
    Mission* mission = missions_.find(mission_id);
    if (!mission ||
        mission->finished() ||
        mission->state == "QUEUED" ||
        (!job && (plans_.contains(mission_id) || checkpoint_jobs_.contains(mission_id))) ||
        (job && (!authority || !checkpoint_current(mission_id, job, epoch) || !traffic_snapshot_))) {
        co_return;
    }

    auto latest = waiting_plans_.find(mission_id);
    if (latest == waiting_plans_.end()) {
        co_return;
    }

    if (!status.ok()) {
        // NOT_FOUND может означать, что миссия только что закончилась.
        // Её итог обрабатываем через стрим, здесь FAILED не ставим.
        if (status.error_code() != grpc::StatusCode::NOT_FOUND) {
            spdlog::warn(
                "[runner] mission {}: route restore failed, will retry: {}",
                mission_id, status.error_message());
        }
        co_return;
    }

    if (job && (response.status().mission_id() != mission_id ||
                response.status().robot_id() != mission->robot_id ||
                (response.status().state() != fms1::MISSION_STATE_RUNNING &&
                 response.status().state() != fms1::MISSION_STATE_PAUSED))) co_return;
    const auto& source = response.mission();

    if (source.mission_id() != mission_id ||
        source.robot_id() != mission->robot_id ||
        source.nodes_size() != static_cast<int>(mission->steps.size()) ||
        source.nodes_size() == 0) {
        spdlog::warn(
            "[runner] mission {}: unexpected mission from dispatch",
            mission_id);
        co_return;
    }

    const Graph* graph = maps_.find(mission->map_id);
    routing::Router* router = maps_.router(mission->map_id);

    Plan plan;

    if (!graph) {
        co_return;
    }

    plan.traffic_version = graph ? graph->version : 0;

    for (int i = 0; i < source.nodes_size(); ++i) {
        const auto& node = source.nodes(i);

        // Control формирует линейные MoveStep s0, s1, ...
        // Пропускать неизвестный шаг нельзя: собьются индексы.
        if (node.id() != std::format("s{}", i) ||
            !node.has_move()) {
            spdlog::warn(
                "[runner] mission {}: unexpected step {}",
                mission_id, node.id());
            co_return;
        }

        const auto& move = node.move();

        if (move.nodes_size() == 0 ||
            move.edges_size() != move.nodes_size() - 1) {
            spdlog::warn(
                "[runner] mission {}: invalid route of step {}",
                mission_id, node.id());
            co_return;
        }

        const auto total =
            static_cast<std::uint32_t>(move.nodes_size());

        const auto released =
            move.has_released_nodes() ? move.released_nodes() : total;

        if (released == 0 || released > total) {
            spdlog::warn(
                "[runner] mission {}: invalid base of step {}",
                mission_id, node.id());
            co_return;
        }

        std::vector<std::string> ids;

        for (const auto& route_node : move.nodes()) {
            const auto at = graph->find_node(route_node.node_id());

            if (!at ||
                route_node.map_id() != graph->map_id ||
                route_node.x() != graph->nodes[*at].x ||
                route_node.y() != graph->nodes[*at].y) {
                spdlog::error(
                    "[traffic] cannot restore route on changed map: {}",
                    mission_id);
                co_return;
                }

            ids.push_back(route_node.node_id());
        }

        std::vector<std::string> edge_ids;
        for (const auto& edge : move.edges()) {
            edge_ids.push_back(edge.edge_id());
        }

        // Сохраняем существующий способ оценки времени для c1b.
        // Геометрия ниже остаётся именно из dispatch.
        double seconds = 0;
        bool traffic_detour = false;
        if (graph && router) {
            auto from = graph->find_node(ids.front());
            auto to = graph->find_node(ids.back());

            if (from && to) {
                std::vector<uint32_t> targets = {*to};
                if (auto route = router->route(*from, targets)) {
                    seconds = route->seconds;
                    // При восстановлении уже рассчитан маршрут по пустой карте.
                    traffic_detour = !std::ranges::equal(route->edges, edge_ids, std::ranges::equal_to{},
                        [&](std::uint32_t index) -> const std::string& { return graph->edges.at(index).id; });
                }
            }
        }

        fms1::MoveProgress progress;
        progress.set_last_node_id(ids.front());
        progress.set_last_node_index(0);
        progress.set_released_nodes(released);
        progress.set_total_nodes(total);

        plan.routes.push_back(std::move(ids));
        plan.edges.push_back(std::move(edge_ids));
        plan.traffic_detours.push_back(traffic_detour);
        plan.seconds.push_back(seconds);
        plan.progress.push_back(std::move(progress));
    }

    const int current = mission->current_step.value_or(0);
    if (current < 0 ||
        static_cast<size_t>(current) >= plan.routes.size()) {
        co_return;
    }

    plan.last_node = plan.routes[current].front();

    const auto live = latest->second;
    update_plan(plan, live);
    if (job) {
        const auto previous = plans_.find(mission_id);
        if (previous != plans_.end()) {
            const auto& old = previous->second;
            if (plan.progress.size() != old.progress.size()) co_return;
            for (std::size_t i = 0; i < plan.progress.size(); ++i) {
                const auto& p = plan.progress[i];
                const auto& prior = old.progress[i];
                if (p.revision() < prior.revision() || p.confirmed_revision() < prior.confirmed_revision() ||
                    p.last_node_index() < prior.last_node_index() || p.released_nodes() < prior.released_nodes())
                    co_return;
                // Поздний ответ не может заменить геометрию той же ревизии.
                if (p.revision() == prior.revision() &&
                    (plan.routes[i] != old.routes[i] || plan.edges[i] != old.edges[i])) co_return;
            }
        }
        if (!restore_journal_base(*mission, plan, source, live, *authority)) co_return;
        if (job->assessment && job->proof_epoch == epoch &&
            job->proof_source_epoch == assessment_source_epoch_) {
            plan.restored_commands = std::move(commands);
        }
    }

    spdlog::info(
        "[runner] mission {}: route restored from dispatch, {} steps",
        mission_id, plan.routes.size());

    plans_[mission_id] = std::move(plan);
    waiting_plans_.erase(latest);
    wake_traffic(Wake::Cause::Context);

    if (job) {
        checkpoint_jobs_.erase(mission_id);
        apply(*mission, live);
    }
}

// ==================================================================== отмена

asio::awaitable<grpc::Status> MissionRunner::cancel(const std::string& mission_id) {
    // Следующая миссия ещё не отправлялась — её можно отменить сразу.
    for (auto it = next_.begin(); it != next_.end(); ++it) {
        if (it->second.mission_id == mission_id) {
            next_.erase(it);

            if (Mission* mission = missions_.find(mission_id)) {
                finish(
                    *mission, "CANCELED", std::nullopt,
                    "canceled by operator");
            }

            co_return grpc::Status::OK;
        }
    }

    co_return co_await journaled_cancel(mission_id);
}

// ==================================================================== c2: маршруты для UI

std::vector<MissionRunner::RobotRoute>
MissionRunner::routes(const std::string& map_id) {
    std::vector<RobotRoute> result;

    for (Mission* mission : missions_.active()) {
        if (!map_id.empty() && mission->map_id != map_id) {
            continue;
        }

        int current_step = mission->current_step.value_or(0);
        std::optional<RouteParts> parts;
        RobotRoute route;
        const auto* move = traffic_snapshot_ ? nullptr : scoped_progress(*mission);
        if (move) {
            route.progress_source = "scoped_read";
            current_step = move->step;
            parts = move->parts;
        } else {
            const auto plan = plans_.find(mission->id);
            if (plan == plans_.end() || current_step < 0) continue;
            const auto current = static_cast<std::size_t>(current_step);
            const auto& saved = plan->second;
            if (traffic_snapshot_ && !checkpoint_jobs_.contains(mission->id) &&
                !mission_stream_instance_.empty() && saved.status_instance == mission_stream_instance_)
                route.progress_source = "mission_stream";
            if (current >= saved.routes.size() || current >= saved.edges.size() ||
                current >= saved.progress.size()) continue;
            parts = split_route(saved.routes[current], saved.edges[current], saved.progress[current]);
        }
        if (!parts) {
            continue;
        }

        route.robot_id = mission->robot_id;
        route.map_id = mission->map_id;
        route.mission_id = mission->id;
        route.step_index = current_step;

        route.nodes = std::move(parts->released.nodes);
        route.edges = std::move(parts->released.edges);
        route.planned_nodes = std::move(parts->planned.nodes);
        route.planned_edges = std::move(parts->planned.edges);

        for (size_t i = current_step; i < mission->steps.size(); ++i) {
            route.goals.push_back(mission->steps[i].node_id);
        }

        if (auto next = next_.find(mission->robot_id);
            next != next_.end()) {
            route.next_mission_id = next->second.mission_id;
            }

        result.push_back(std::move(route));
    }

    return result;
}

void MissionRunner::request_restore(const std::string& mission_id) {
    if (stopped_ ||
        checkpoint_jobs_.contains(mission_id) ||
        plans_.contains(mission_id) ||
        !waiting_plans_.contains(mission_id) ||
        sending_.contains(mission_id) ||
        is_next(mission_id)) {
        return;
        }

    Mission* mission = missions_.find(mission_id);
    if (!mission || mission->finished() || mission->state == "QUEUED") {
        return;
    }

    if (!restoring_.insert(mission_id).second) {
        return;
    }

    asio::co_spawn(
        io_context_,
        restore(mission_id),
        [this, mission_id](std::exception_ptr error) {
            // Освобождаем отметку и при исключении:
            // следующая попытка не должна заблокироваться навсегда.
            restoring_.erase(mission_id);
            log_failure(error);
        });
}

asio::awaitable<void> MissionRunner::restore_loop() {
    while (!stopped_) {
        restore_timer_.expires_after(kRestorePeriod);
        co_await restore_timer_.async_wait(asio::as_tuple(asio::use_awaitable));

        if (stopped_) {
            co_return;
        }

        if (!(missions_.loaded() && maps_.loaded())) {
            continue;
        }

        // Сначала копируем id: запущенная корутина может убрать
        // восстановленную миссию из waiting_plans_.
        std::vector<std::string> ids;
        ids.reserve(waiting_plans_.size());

        for (const auto& [id, status] : waiting_plans_) {
            ids.push_back(id);
        }

        for (const auto& id : ids) {
            request_restore(id);
        }
    }
}

asio::awaitable<void> MissionRunner::uncertain_loop() {
    std::string cursor;

    while (!stopped_) {
        uncertain_timer_.expires_after(std::chrono::milliseconds(500));
        co_await uncertain_timer_.async_wait(
            asio::as_tuple(asio::use_awaitable));

        if (stopped_) co_return;
        if (!(journal_loaded_ && missions_.loaded() && maps_.loaded())) continue;

        // Одна сверка одновременно, без неограниченного fan-out.
        std::set<std::string> pending = uncertain_;

        for (const Mission* mission : missions_.active()) {
            if (mission->state == "CANCELING") {
                pending.insert(mission->id);
            }
        }

        for (auto it = pending.begin(); it != pending.end();) {
            Mission* mission = missions_.find(*it);

            if (!mission ||
                mission->finished() ||
                mission->state == "QUEUED") {
                uncertain_.erase(*it);
                it = pending.erase(it);
            } else {
                ++it;
            }
        }

        if (pending.empty()) continue;

        auto selected = pending.upper_bound(cursor);
        if (selected == pending.end()) {
            selected = pending.begin();
        }

        const std::string id = *selected;
        cursor = id;

        if (sending_.contains(id) || is_next(id)) continue;
        if (checkpoint_jobs_.contains(id)) {
            // Only the operator's existing cancellation may be retried during recovery.
            if (auto* m = missions_.find(id); m && m->state == "CANCELING" && plans_.contains(id))
                co_await journaled_cancel(id);
            continue;
        }

        dpv1::GetMissionRequest request;
        request.set_mission_id(id);
        dpv1::GetMissionResponse response;

        const auto status =
            co_await services_.call<&Dispatch::PrepareAsyncGetMission>(
                *services_.dispatch, request, response);

        if (stopped_) co_return;

        Mission* mission = missions_.find(id);
        if (!mission || mission->finished()) {
            uncertain_.erase(id);
            continue;
        }

        // Более свежий стрим уже разрешил неопределённость.
        // Ответ RPC не должен откатить полученный за время ожидания прогресс.
        if (status.ok() &&
            uncertain_.contains(id) &&
            response.status().mission_id() == id &&
            response.status().robot_id() == mission->robot_id &&
            !checkpoint_jobs_.contains(id) && !waiting_plans_.contains(id)) {
            apply(*mission, response.status());
            request_restore(id);
        }

        mission = missions_.find(id);
        if (!mission ||
            mission->finished() ||
            mission->state != "CANCELING") {
            continue;
        }

        co_await journaled_cancel(id);

        // OK означает начало отмены, NOT_FOUND — неизвестный результат.
        // Терминальный статус получаем по стриму, включая COMPLETED.
    }
}

const fms1::RobotStatus* MissionRunner::confirmed_boundary(const Mission& mission, const Plan& plan,
                                                          std::size_t step, const Graph& graph) const {
    if (plan.traffic_version != graph.version || plan.status_instance != mission_stream_instance_ ||
        step >= plan.progress.size()) return nullptr;

    const auto& progress = plan.progress[step];
    if (!progress.waiting_for_release() || !progress.released_nodes() ||
        progress.released_nodes() >= progress.total_nodes() ||
        progress.last_node_index() != progress.released_nodes() - 1 ||
        progress.revision() != progress.confirmed_revision() || !progress.update_rejected().empty() ||
        progress.revision() == std::numeric_limits<std::uint32_t>::max()) return nullptr;

    const auto* robot = traffic_availability_->live_status(mission.robot_id, mission_stream_instance_);
    if (!robot || !stopped_on_node(*robot, graph, progress.last_node_id()) ||
        !recovery_assessment::matches_move(*robot, mission.id, step, progress)) return nullptr;
    return robot;
}

bool MissionRunner::at_tail_boundary(const Mission& mission, const Plan& plan, std::size_t step,
                                     const Graph& graph) const {
    return step < mission.steps.size() && can_replan_actions(mission.steps[step].actions) &&
        step < plan.step_attempts.size() && plan.step_attempts[step] == 1 &&
        confirmed_boundary(mission, plan, step, graph);
}

// Проверяем, что у прямого выезда всё ещё стоит тот же робот с действующим заказом.
// Движение, пауза, ошибка или смена задания возвращают решение обычному планировщику.
traffic::ForkReview::Peer MissionRunner::fork_peer(
    const Graph& graph, const traffic::ProtectedRoute& peer, std::int64_t now) const {
    const auto* robot = traffic_availability_->live_status(peer.robot, mission_stream_instance_);
    if (!robot || !stopped_on_node(*robot, graph, graph.nodes[peer.nodes[peer.reached]].id)) return {};
    const auto sample = millis(robot->last_state_at());
    const auto* mission = missions_.find(robot->mission_id());
    const auto plan = plans_.find(robot->mission_id());
    if (!sample || *sample > now || now - *sample > traffic::DetourTiming::state_interval ||
        !mission || mission->state != "RUNNING" || mission->robot_id != peer.robot ||
        !mission->current_step || *mission->current_step < 0 || plan == plans_.end() ||
        plan->second.traffic_version != graph.version || plan->second.status_instance != mission_stream_instance_) return {};
    const auto step = static_cast<std::size_t>(*mission->current_step);
    if (step >= plan->second.progress.size() ||
        peer.key != std::format("{}/{}/s{}", mission->id, journal_attempt(mission->id), step)) return {};
    const auto& progress = plan->second.progress[step];
    if (!progress.update_rejected().empty() || progress.last_node_index() != peer.reached ||
        (peer.reached + 1 == peer.nodes.size() && !progress.waiting_for_release()) ||
        robot->observed_order().node_sequence() != 2 * peer.reached) return {};

    // State с новой ревизией может опередить обновление прогресса в control.
    // Принимаем его только для уже зарезервированной команды этого шага.
    if (!recovery_assessment::matches_move(*robot, mission->id, step, progress)) {
        const auto cmd = extensions_.find(mission->id);
        if (cmd == extensions_.end() || cmd->second.request().move_node_id() != std::format("s{}", step) ||
            cmd->second.request().released_nodes() != peer.nodes.size() ||
            !recovery_assessment::matches_order(*robot, mission->id, step, cmd->second.request().revision()))
            return {};
    }
    const auto wait = detour_waits_.find(mission->id);
    return {true, wait == detour_waits_.end() ? nullptr : &wait->second};
}

std::optional<traffic::MoveObservation> MissionRunner::observe_move(
    const GrantCandidate& c, std::int64_t now) const {
    const auto& m = *c.mission;
    const auto& plan = *c.plan;
    const auto held = traffic_routes_.find(m.robot_id);
    const auto* graph = maps_.find(m.map_id);
    const auto* state = traffic_availability_->live_status(m.robot_id, mission_stream_instance_);
    if (!graph || !state || held == traffic_routes_.end() || m.state != "RUNNING" ||
        m.current_step != static_cast<int>(c.step) || c.step >= plan.progress.size() ||
        plan.status_instance != mission_stream_instance_ || plan.traffic_version != graph->version ||
        plan.boundary_position(c.step).attempt != c.step_attempt) return {};
    const auto& base = held->second;
    const auto& move = plan.progress[c.step];
    const auto stamp = millis(state->last_state_at());
    if (!stamp || base.key != std::format("{}/{}/s{}", m.id, journal_attempt(m.id), c.step))
        return {};
    return traffic::MoveObservation{*graph, base, *state, move, m.id, c.step, *stamp, now - *stamp};
}

traffic::DetourObservation MissionRunner::detour_observation(
    const Graph& graph, const traffic::ProtectedRoute& base,
    const traffic::TrafficForecast& forecast, std::int64_t wall_now,
    traffic::Time max_sample_age, const traffic::DetourReview* review) const {
    if (base.map != graph.map_id || base.version != graph.version ||
        base.reached >= base.nodes.size()) return {};
    const auto* robot = traffic_availability_->live_status(base.robot, mission_stream_instance_);
    if (!robot || !robot->localized() || !robot->has_pose() ||
        robot->pose().map_id() != graph.map_id) return {};
    const auto sample = millis(robot->last_state_at());
    if (!sample || *sample > wall_now) return {};
    const auto age = wall_now - *sample;
    if (age > traffic::DetourTiming::state_interval) return {};

    // У завершённого заказа уже нет активного движения. Узнаём его только
    // по ранее принятому решению, пока последний проезд ещё защищён.
    if (review && age <= traffic::DetourTiming::max_state_review &&
        recovery_assessment::matches_idle_exit(*robot, graph, base, *review))
        return {.confirmed_exit_edges = 1,
                .arrival = traffic::DetourObservation::Arrival{*sample, review->order}};

    const auto* mission = missions_.find(robot->mission_id());
    if (!mission || mission->robot_id != base.robot || mission->state != "RUNNING" ||
        !mission->current_step || *mission->current_step < 0) return {};
    const auto step = static_cast<std::size_t>(*mission->current_step);
    const auto found = plans_.find(mission->id);
    if (found == plans_.end() || found->second.status_instance != mission_stream_instance_ ||
        found->second.traffic_version != graph.version || step >= found->second.progress.size() ||
        base.key != mission->id + "/" + std::to_string(journal_attempt(mission->id)) +
                    "/s" + std::to_string(step)) return {};

    const auto& progress = found->second.progress[step];
    return traffic::MoveObservation{graph, base, *robot, progress, mission->id, step, *sample, age}
        .motion(forecast, max_sample_age);
}

void MissionRunner::configure_traffic(AvailabilityTracker& availability, AlarmEngine& alarms) {

    traffic_availability_ = &availability;
    traffic_alarms_ = &alarms;
    availability.on_traffic_epoch = [this] {
        invalidate_inventory();
        wake_traffic(Wake::Cause::Context);
    };
}

bool MissionRunner::recovery_move(const Mission& mission) {
    return !mission.transit_yield && mission.steps.size() == 1 && mission.steps.front().actions.empty();
}

bool MissionRunner::recovery_assignment_ready() const {
    return !stopped_ && (!traffic_snapshot_ || !checkpoint_jobs_.empty()) && current_inventory() &&
           traffic_availability_ && traffic_availability_->robot_epoch() && traffic_availability_->assessment_fleet_ready();
}

bool MissionRunner::traffic_ready() const {
    return traffic_ready({});
}

bool MissionRunner::traffic_ready(std::string_view planning_mission) const {
    return checkpoint_jobs_.empty() && traffic_inputs_ready(planning_mission);
}

bool MissionRunner::traffic_inputs_ready(std::string_view planning_mission) const {
    if (!journal_loaded_ ||
        traffic_fault_ ||
        !traffic_availability_ ||
        !traffic_snapshot_ ||
        !maps_.loaded() ||
        !missions_.loaded() ||
        !traffic_availability_->traffic_inventory_ready() ||
        !traffic_editing_.empty()) {
        return false;
    }

    for (Mission* mission : missions_.active()) {
        // При подготовке AddMission у самой заявки план появится после этой проверки.
        if (mission->id != planning_mission && mission->state != "QUEUED" &&
            !is_next(mission->id) &&
            !plans_.contains(mission->id)) {
            return false;
        }
    }

    return true;
}

bool MissionRunner::try_map_edit(const std::string& map) {
    if (!traffic_ready()) return false;

    for (Mission* mission : missions_.active()) {
        if (mission->map_id == map &&
            mission->state != "QUEUED") {
            return false;
        }
    }

    for (const auto& [robot, route] : traffic_routes_) {
        if (route.map == map &&
            route.reached + 1 < route.nodes.size()) {
            return false;
        }
    }

    return traffic_editing_.insert(map).second;
}

void MissionRunner::end_map_edit(const std::string& map) {
    if (traffic_editing_.erase(map)) wake_traffic(Wake::Cause::Context);
}

void MissionRunner::arm_traffic_timer() {
    const auto now = std::chrono::steady_clock::now();
    const auto due = traffic_wakeup_.arm(now);
    traffic_timer_.expires_at(due);
    pass_trace_.arm(now, due);
}

void MissionRunner::configure_trace(const std::string& missions) {
    pass_trace_.configure(missions,
        [](const auto& row) { spdlog::info("[traffic-pass] {}", row); },
        [](const auto& row) { spdlog::info("[traffic-cycle] {}", row); });
}

asio::awaitable<void> MissionRunner::traffic_loop() {
    traffic::replay::DecisionCapture capture(pass_trace_);
    traffic::PassHistory history;
    while (!stopped_) {
        arm_traffic_timer();
        // Защита действует только внутри расчёта. После пробуждения заново
        // проверяем State, версию маршрута, резервы и возможность остановки.
        joint_cycle_.clear();
        co_await traffic_timer_.async_wait(asio::as_tuple(asio::use_awaitable));

        if (stopped_) co_return;
        const auto now_steady = std::chrono::steady_clock::now();
        const auto changes = traffic_wakeup_.begin(now_steady);
        pass_trace_.begin(now_steady, changes);
        try {
            const auto active = missions_.active();
            auto previous = begin_traffic_pass(active, history, changes.early);
            const auto now = now_ms();
            if (!traffic_ready()) {
                history.pause();
                recover_traffic_pass(active, now);
                pass_trace_.finish("recovery");
                continue;
            }

            // Снимок и индексы живут до конца прохода. Здесь нет ожидания ввода-вывода.
            auto prepared = prepare_traffic_pass(active, now, history);
            pass_trace_.ready(prepared.ordered.size());
            TrafficRound round{*this, prepared, active, now, history, previous, capture};
            // Внеочередное событие не меняет срок следующей плановой проверки.
            if (changes.early) round.restore_approaches();
            const auto result = traffic::run_round(round, prepared.ordered.size());
            const bool full = round.reservations.full();
            if (result == traffic::RoundResult::Full) publish_waits(prepared.ordered);
            if (full) {
                // Лимит исчерпан реальными резервами. Продолжим с новым снимком.
                wake_traffic(Wake::Cause::Capacity);
            }
            pass_trace_.finish(full ? "full" : "complete", round.reservations.count());
        } catch (const std::exception& error) {
            pass_trace_.finish("fault");
            history.continuity = {};
            traffic_fault_ = true;

            if (traffic_error_ != error.what()) {
                traffic_error_ = error.what();

                spdlog::error("[traffic] movement grants blocked: {}", traffic_error_);
            }
        }
    }
}

void MissionRunner::cancel_transit(const std::string& id) {
    asio::co_spawn(io_context_, cancel_stale_transit_yield(id), log_failure);
}

std::uint32_t MissionRunner::journal_attempt(const std::string& id) const {
    auto found = journal_attempts_.find(id);
    return found == journal_attempts_.end() ? 0 : found->second;
}

ControlCommandJournal::Handle MissionRunner::stage_command(
    const std::string& id, fms::database::v1::ControlCommandKind kind,
    const std::string& payload, const std::string& move_id, std::uint32_t revision) {
    Mission* mission = missions_.find(id);
    auto plan = plans_.find(id);
    if (!mission || plan == plans_.end()) {
        throw std::runtime_error("journal requires mission and restored route");
    }
    const int step = mission->current_step.value_or(0);
    if (step < 0 || static_cast<std::size_t>(step) >= plan->second.progress.size()) {
        throw std::runtime_error("invalid step for journal snapshot");
    }
    const auto* graph = maps_.find(mission->map_id);
    if (!graph || graph->version != plan->second.traffic_version) {
        throw std::runtime_error("journal map version mismatch");
    }
    // Для Add защищаем старт. Для продления сохраняем установленный резерв,
    // включая возможный новый участок, пока робот подтверждает прежний путь.
    track_traffic(*mission, plan->second, static_cast<std::size_t>(step));
    const auto& held = traffic_routes_.at(mission->robot_id);
    json progress = json::array();
    for (const auto& item : plan->second.progress) {
        std::string encoded;
        const auto status = google::protobuf::util::MessageToJsonString(item, &encoded);
        if (!status.ok()) throw std::runtime_error("cannot serialize move progress");
        progress.push_back(json::parse(encoded));
    }
    const auto attempt = journal_attempt(id);
    const bool cancelled_before_add = kind == fms::database::v1::CONTROL_COMMAND_KIND_CANCEL_MISSION &&
        local_adds_.contains(id) && !add_rpc_started_.contains(id);
    json snapshot = {
        {"version", 1}, {"attempt", attempt}, {"mission", mission_json(*mission)},
        {"mapVersion", graph->version}, {"routes", plan->second.routes},
        {"edges", plan->second.edges}, {"stepProgress", std::move(progress)},
        {"cancelBeforeAdd", cancelled_before_add},
        {"protectedBase", {
            {"robot", held.robot}, {"key", held.key}, {"map", held.map},
            {"version", held.version}, {"nodes", held.nodes},
            {"edges", held.edges}, {"reached", held.reached}}}
    };
    fms::database::v1::ControlCommandRecord record;
    // JSON tuple исключает неоднозначность разделителей в пользовательских id.
    record.set_command_id(json::array({id, attempt, static_cast<int>(kind), move_id, revision}).dump());
    record.set_robot_id(mission->robot_id);
    record.set_mission_id(id);
    record.set_map_id(mission->map_id);
    record.set_map_version(graph->version);
    record.set_kind(kind);
    record.set_move_node_id(move_id);
    record.set_revision(revision);
    record.set_attempt(attempt);
    record.set_request_proto(payload);
    record.set_recovery_version(1);
    record.set_recovery_json(snapshot.dump());
    plan->second.assessment.reset();
    auto entry = command_journal_.stage(std::move(record));
    if (auto it = checkpoint_jobs_.find(id); it != checkpoint_jobs_.end() &&
        it->second->last_command != entry->record.command_id()) {
        it->second->last_command = entry->record.command_id();
        ++it->second->epoch;
    }
    return entry;
}

asio::awaitable<grpc::Status> MissionRunner::journaled_cancel(std::string id, std::string reason) {
    auto* mission = missions_.find(id);
    if (!mission || mission->finished()) co_return grpc::Status::OK;
    if (mission->state != "CANCELING") {
        mission->state = "CANCELING";
        missions_.changed(*mission, reason);
    }
    if (!journal_loaded_) {
        co_return grpc::Status{grpc::StatusCode::UNAVAILABLE, "command journal is loading"};
    }

    ControlCommandJournal::Handle tail_write;
    if (const auto plan = plans_.find(id); plan != plans_.end()) {
        tail_write = plan->second.tail_write;
        const auto pending = extensions_.find(id);
        if (!tail_write && pending != extensions_.end() && pending->second.request().has_replace_tail() &&
            pending->second.state() != ExtensionCommand::State::Confirmed) {
            // Такой объезд существовал только в памяти. Снимок отмены берёт прежний резерв.
            base_manager_.discard_detour(mission->robot_id, pending->second.request(), journal_attempt(id), false);
        }
    }
    if (tail_write) {
        // Если запись объезда уже началась, сначала получаем её ACK для восстановления.
        const auto saved_tail = co_await command_journal_.persist(tail_write);
        if (!saved_tail.ok()) co_return saved_tail;
        if (stopped_) co_return grpc::Status{grpc::StatusCode::CANCELLED, "control stopping"};
        mission = missions_.find(id);
        if (!mission || mission->finished()) co_return grpc::Status::OK;
    }

    dpv1::CancelMissionRequest request;
    request.set_mission_id(id);
    ControlCommandJournal::Handle entry;
    try {
        entry = stage_command(id, fms::database::v1::CONTROL_COMMAND_KIND_CANCEL_MISSION,
                              request.SerializeAsString());
    } catch (const std::exception& error) {
        co_return grpc::Status{grpc::StatusCode::UNAVAILABLE, error.what()};
    }
    const auto saved = co_await command_journal_.persist(entry);
    if (!saved.ok()) co_return saved;
    if (stopped_) co_return grpc::Status{grpc::StatusCode::CANCELLED, "control stopping"};
    mission = missions_.find(id);
    if (!mission || mission->finished()) co_return grpc::Status::OK;
    const auto snapshot = json::parse(entry->record.recovery_json());
    if (snapshot.value("cancelBeforeAdd", false)) {
        if (add_rpc_started_.contains(id)) {
            traffic_fault_ = true;
            co_return grpc::Status{grpc::StatusCode::FAILED_PRECONDITION,
                                  "AddMission started despite cancellation"};
        }
        // Намерение отмены уже надёжно записано. AddMission не вызывался.
        queue_checkpoint(id);
        finish(*mission, "CANCELED", std::nullopt, "canceled before dispatch send");
        co_return grpc::Status::OK;
    }
    dpv1::CancelMissionResponse response;
    co_await services_.call<&Dispatch::PrepareAsyncCancelMission>(
        *services_.dispatch, request, response);
    // Результат исполнения отмены по-прежнему приходит из dispatch.
    co_return grpc::Status::OK;
}

asio::awaitable<void> MissionRunner::journal_startup() {
    using Storage = fms::database::v1::ControlStorage::Stub;
    std::string after;
    while (!stopped_) {
        if (!(missions_.loaded() && maps_.loaded())) {
            journal_timer_.expires_after(std::chrono::milliseconds(100));
            co_await journal_timer_.async_wait(asio::as_tuple(asio::use_awaitable));
            continue;
        }
        fms::database::v1::ListOpenControlMissionsRequest request;
        request.set_after_mission_id(after);
        fms::database::v1::ListOpenControlMissionsResponse response;
        auto status = co_await services_.call<&Storage::PrepareAsyncListOpenControlMissions>(
            *services_.control, request, response);
        if (stopped_) co_return;
        if (status.ok()) {
            for (const auto& entry : response.missions()) {
                auto& attempt = journal_attempts_[entry.mission_id()];
                attempt = std::max(attempt, entry.last_attempt());
                queue_checkpoint(entry.mission_id());
            }
            if (!response.next_cursor().empty()) {
                after = response.next_cursor();
                continue;
            }
            for (const auto* m : missions_.active()) {
                if (m->state != "QUEUED" && !is_next(m->id)) queue_checkpoint(m->id);
            }
            journal_loaded_ = true;
            co_return;
        }
        journal_timer_.expires_after(std::chrono::seconds(2));
        co_await journal_timer_.async_wait(asio::as_tuple(asio::use_awaitable));
    }
}

bool MissionRunner::restore_journal_base(
    Mission& mission, Plan& plan, const fms1::Mission& effective, const fms1::MissionStatus& status,
    const execution_recovery::Authority& authority) {
    if (mission.state == "CANCELING" || authority.add.attempt() != journal_attempt(mission.id))
        return false;
    const auto step = execution_recovery::resumable_step(authority, effective, status);
    if (!step || plan.traffic_version != authority.steps[*step].base.version) return false;

    // Резерв прежнего шага остаётся на месте до проверки всего нового пути.
    try {
        const auto index = static_cast<std::size_t>(*step);
        track_traffic(mission, plan, index, std::span(authority.steps).first(index));
        return true;
    } catch (const std::exception& error) {
        spdlog::warn("[journal] cannot restore mission {}: {}", mission.id, error.what());
        return false;
    }
}
