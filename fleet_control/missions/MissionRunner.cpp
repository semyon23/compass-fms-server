#include "MissionRunner.hpp"
#include "missions/FinishingMove.hpp"
#include "fleet/Availability.hpp"
#include "alarms/AlarmEngine.hpp"
#include "missions/WorkPoint.hpp"
#include "move_tail.hpp"
#include "traffic/Deadlock.hpp"
#include "traffic/ClearBeforeDetour.hpp"
#include "traffic/MergeOrder.hpp"
#include "traffic/StepIntent.hpp"
#include "traffic/GroupPassage.hpp"
#include "missions/DecisionCapture.hpp"
#include "missions/ExitConfirmation.hpp"
#include "missions/GroupTurnPause.hpp"
#include "missions/BranchGuard.hpp"
#include "env_config.hpp"
#include "traffic/IntersectionRequests.hpp"
#include "traffic/SideExit.hpp"
#include "traffic/JunctionApproach.hpp"
#include "traffic/WaitContinuity.hpp"
#include "traffic/RouteEvaluation.hpp"
#include "traffic/TurnRoutes.hpp"

#include <array>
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

namespace {

    void fill_scope(auto& scope, const MissionRunner::Assessment& permit,
                    const std::string& robot, std::uint32_t attempt, std::uint64_t robot_epoch) {
        scope.set_robot_epoch(robot_epoch);
        scope.set_instance_id(permit.instance);
        scope.set_revision(permit.revision);
        scope.set_robot_id(robot);
        scope.set_add_attempt(attempt);
    }

    constexpr auto kReconnectDelay = std::chrono::seconds(2);
    constexpr auto kOverduePeriod = std::chrono::seconds(5);
    constexpr auto kLoadPoll = std::chrono::milliseconds(100);
    constexpr auto kRestorePeriod = std::chrono::seconds(2);
    constexpr std::size_t kMaxGrantsPerTick = 16;
    constexpr std::size_t kMaxExtensionBatch = 16;
    constexpr auto kExtensionRetry = std::chrono::milliseconds(500);
    constexpr auto kBlockedExtensionReview = std::chrono::seconds(2);

    // Событие закрывает предыдущий интервал и открывает следующий.
    // Ошибка вывода журнала не должна отменить выдачу команды.
    auto wait_log(std::string_view id, std::string_view robot) {
        return [=](const traffic::BaseWait::Stop& s, const traffic::BaseWait::Cause& next,
                   traffic::GrantTime now) noexcept {
            try {
                spdlog::info("[base-wait] mission={} robot={} step=s{} attempt={} revision={} node={} "
                             "requested={} cause={} peer={} resource={} exit={} previous={} previous_us={} total_us={}",
                             id, robot, s.position.step, s.position.attempt, s.revision, s.node, s.requested,
                             next.code, next.peer, next.resource, next.exit, s.cause.code,
                             traffic::grant_us(s.since, now), traffic::grant_us(s.start, now));
            } catch (...) {}
        };
    }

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
                     "recheck_us={} rpc_us={} ready_to_end_us={}",
                     record.mission_id(), record.robot_id(), record.map_id(), record.map_version(), record.attempt(),
                     record.move_node_id(), d.step_attempt, record.revision(), grant_kind(d.kind), scoped,
                     attempt.command.attempts, attempt.command.tracked_extensions, phase, status,
                     d.ready_unix_us, d.boundary_wait_ms, times.observed_block_us, times.last_denial_to_ready_us,
                     times.planning_us, times.enqueue_us, times.command_age_us, times.precheck_us, times.journal_us,
                     times.recheck_us, times.rpc_us, times.ready_to_end_us);
    }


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

// Исходный маршрут и объезд используют одинаковые координаты, скорость и цель.
fms1::RouteNode route_node(const Graph& graph, std::uint32_t index, bool goal) {
    const auto& node = graph.nodes[index];
    fms1::RouteNode result;
    result.set_node_id(node.id);
    result.set_x(node.x);
    result.set_y(node.y);
    result.set_map_id(graph.map_id);
    if (goal && node.theta) result.set_theta(*node.theta);
    return result;
}

fms1::RouteEdge route_edge(const GraphEdge& edge) {
    fms1::RouteEdge result;
    result.set_edge_id(edge.id);
    if (edge.max_speed) result.set_maximum_speed(*edge.max_speed);
    return result;
}

}  // namespace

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

traffic::AssignmentTraffic MissionRunner::assignment_traffic(const Graph& graph) const {
    const auto occupants = traffic_availability_->traffic_occupants();
    std::optional<traffic::DetourTiming> timing;
    if (const auto* planner = maps_.timed_detour(graph.map_id)) {
        timing.emplace(traffic::DetourTiming{
            *planner,
            [this, &graph, planner, now = now_ms()](const traffic::ProtectedRoute& peer) {
                return detour_observation(graph, peer, planner->forecast, now);
            },
            std::chrono::steady_clock::now()});
    }
    traffic::AssignmentTraffic snapshot(graph, occupants, traffic_routes_, timing ? &*timing : nullptr);

    for (const auto* mission : missions_.active()) {
        if (mission->map_id != graph.map_id || mission->state == "QUEUED" ||
            is_next(mission->id)) continue;

        const auto saved = plans_.find(mission->id);
        if (saved == plans_.end() || saved->second.traffic_version != graph.version) continue;

        const auto step = static_cast<std::size_t>(mission->current_step.value_or(0));
        const auto& plan = saved->second;
        if (step >= plan.routes.size() || step >= plan.edges.size() ||
            step >= plan.progress.size()) continue;

        const auto& nodes = plan.routes[step];
        const auto& edges = plan.edges[step];
        std::size_t released = plan.progress[step].released_nodes();
        if (const auto held = traffic_routes_.find(mission->robot_id);
            held != traffic_routes_.end() &&
            held->second.key == mission->id + "/" + std::to_string(journal_attempt(mission->id)) +
                                "/s" + std::to_string(step)) {
            released = std::max(released, held->second.nodes.size());
        }
        if (nodes.empty() || edges.size() != nodes.size() - 1 ||
            !released || released >= nodes.size()) continue;

        // Проверяем только участок от последнего уже выданного узла.
        const auto start = graph.find_node(nodes[released - 1]);
        if (!start) continue;
        routing::Route tail{{*start}, {}, 0};
        for (auto i = released; i < nodes.size(); ++i) {
            const auto node = graph.find_node(nodes[i]);
            const auto edge = graph.edge_index.find(edges[i - 1]);
            if (!node || edge == graph.edge_index.end()) break;
            tail.nodes.push_back(*node);
            tail.edges.push_back(edge->second);
        }
        snapshot.note_intent(mission->robot_id, tail, 1);
    }
    return snapshot;
}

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
            const auto held = traffic_routes_.find(mission->robot_id);
            if (held != traffic_routes_.end() && held->second.nodes.size() == 1 &&
                held->second.key == mission_id + "/" + std::to_string(attempt) + "/s0") {
                // Add не принят. Стоящий робот остаётся занят через inventory,
                // но больше не принадлежит отвергнутой попытке этой миссии.
                traffic_routes_.erase(held);
            }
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
            *point = route_node(*graph, route->nodes[k], last);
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
            *move->add_edges() = route_edge(edge);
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


void MissionRunner::update_plan(Plan& plan, const fms1::MissionStatus& status,
                                const ExtensionCommand* extension) {

    plan.status_instance = mission_stream_instance_;
    plan.step_attempts.assign(plan.progress.size(), 0);
    for (size_t i = 0; i < plan.progress.size(); ++i) {
        const std::string step_id = std::format("s{}", i);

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
        update_plan(current, status, extension == extensions_.end() ? nullptr : &extension->second);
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

    copy_status(mission, status);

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
    const Graph& graph, routing::Router& router) const {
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
    if (update.has_snapshot()) {
        reconcile(update.snapshot());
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

bool MissionRunner::queue_extension(
    dpv1::ExtendMissionRequest request, traffic::ProtectedRoute reserved,
    traffic::GrantDecision decision, const traffic::GrantWindow::PassageEdges& shared,
    std::size_t before_conflict, bool rolling_junction, bool checked_exit_after_lookahead, bool allow_shorter,
    std::optional<std::uint32_t> approach_to) {

    Mission* mission = missions_.find(request.mission_id());

    if (!mission ||
        mission->state != "RUNNING" ||
        sending_.contains(mission->id) ||
        extensions_.contains(mission->id) ||
        !mission->current_step ||
        request.move_node_id() !=
            "s" + std::to_string(*mission->current_step)) {
        return false;
    }

    auto plan = plans_.find(mission->id);
    const auto held = traffic_routes_.find(mission->robot_id);
    if (plan == plans_.end() || held == traffic_routes_.end()) {
        return false;
    }

    const auto step =
        static_cast<std::size_t>(*mission->current_step);

    if (step >= plan->second.progress.size() || reserved.nodes.empty() ||
        reserved.map != mission->map_id || reserved.version != plan->second.traffic_version) {
        return false;
    }
    const auto* graph = maps_.find(mission->map_id);
    if (!graph || graph->version != reserved.version) return false;
    const auto& base = held->second;
    const auto* planner = maps_.timed_detour(mission->map_id);
    if (!planner || base.nodes.empty() || base.reached >= base.nodes.size() ||
        reserved.nodes.size() <= base.nodes.size()) return false;
    const auto scope = decision.kind == traffic::GrantKind::Recovery;
    if (!scope && group_holds_.contains(mission->id)) return false;
    const bool transit_departure = mission->transit_yield && base.edges.empty();
    if (transit_departure) {
        // Служебный выезд резервируем до стоянки. Усечение здесь снова
        // оставило бы робота между ожидающим соседом и перекрёстком.
        if (scope || request.has_replace_tail() || !reaches_step_end(plan->second, step, reserved, &request) ||
            !ready_to_cross(*mission, plan->second, step, *graph, base)) return false;
        const auto route = transit_yield_route(*mission, *graph, mission->robot_id, base.nodes.front());
        if (!route || route->nodes != reserved.nodes || route->edges != reserved.edges) return false;
    }
    std::optional<traffic::TrafficPassages> claims;
    const auto can_hold = [&](auto node, bool final) {
        if (!final && !claims) {
            auto active = missions_.active();
            std::erase_if(active, [&](auto* peer) { return peer->map_id != mission->map_id; });
            for (const auto* peer : active)
                if (peer->state != "QUEUED" && !is_next(peer->id) && !plans_.contains(peer->id)) return false;
            claims.emplace(traffic_passages(active));
        }
        if (approach_to) {
            // Повторная проверка перед резервом. Для подъезда разрешено одно ребро.
            if (final || decision.kind != traffic::GrantKind::Extension || request.has_replace_tail() ||
                before_conflict != 1 || reserved.nodes.size() != base.nodes.size() + 1 ||
                node != reserved.nodes.back() || base.reached + 1 != base.nodes.size()) return false;
            // Смотрим текущие резервы без копирования маршрутов всего парка.
            return traffic::junction_access_clear(*graph, planner->grant_window, *claims,
                traffic_availability_->traffic_occupants(), std::views::values(traffic_routes_), base, node, *approach_to) &&
                stop_admitted(*mission, plan->second, step, node, false, false);
        }
        return (final || claims->can_wait(graph->map_id, graph->nodes[node].id, mission->robot_id)) &&
            stop_admitted(*mission, plan->second, step, node, final, false);
    };
    if (!transit_departure && base.edges.empty() && !before_conflict && !shared[0] && !shared[1]) {
        if (const auto end = planner->grant_window.approach_end(reserved.nodes)) {
            // Если за соседа выбрали проезд через перекрёсток, нельзя засчитать
            // короткий подъезд как освобождение выезда. Его обычный проход выдаст подход.
            if (decision.kind == traffic::GrantKind::Extension) return false;
            // Разъезд и восстановление проходят тот же предел до записи в журнал.
            const auto stop = traffic::GrantWindow::last_usable_stop(*end,
                [&](std::size_t i) {
                    return can_hold(reserved.nodes[i], false);
                });
            if (!stop) return false;
            reserved.nodes.resize(stop + 1);
            reserved.edges.resize(stop);
            request.set_released_nodes(static_cast<std::uint32_t>(stop + 1));
        }
    }
    // Предыдущие решения уже в traffic_routes_. До создания команды можно
    // сократить обычное продление. Согласованный разъезд выдаём только целиком.
    const auto fit_exits = [&](std::vector<std::string>& guards) {
        const auto proposed = reserved.nodes.size();
        const auto stop = [&](std::size_t i) {
            return !scope && allow_shorter && !planner->grant_window.is_junction(reserved.nodes[i]) &&
                can_hold(reserved.nodes[i], false);
        };
        reserved.terminal_parking = reaches_step_end(plan->second, step, reserved, &request) &&
            next_moving_step(plan->second, step) == plan->second.routes.size();
        if (!with_joint_exits(*graph, mission->robot_id, [&](auto& router, auto fleet, auto exits) {
                return traffic::fit_joint_grant(*graph, router, fleet, traffic_routes_, exits,
                                                reserved, stop, guards);
            })) {
            const auto reason = std::format("joint base waits before {} to preserve a departure",
                                            graph->nodes[reserved.nodes.back()].id);
            if (plan->second.stop_wait_reason != reason) {
                spdlog::info("[traffic] mission {}: {}", mission->id, reason);
                plan->second.stop_wait_reason = reason;
            }
            plan->second.base_wait.note("exit", {}, graph->nodes[reserved.nodes.back()].id);
            plan->second.grant_block.denied(traffic::GrantClock::now());
            return false;
        }
        if (reserved.nodes.size() != proposed) {
            request.set_released_nodes(static_cast<std::uint32_t>(reserved.nodes.size()));
            spdlog::info("[traffic] joint base: {} limited to {} to preserve a departure",
                         mission->id, graph->nodes[reserved.nodes.back()].id);
        }
        return true;
    };
    const auto check_window = [&] {
        const auto tail = std::span(reserved.nodes).subspan(base.nodes.size() - 1);
        const bool terminal = reaches_step_end(plan->second, step, reserved, &request);
        const auto issued = std::span(base.nodes).subspan(base.reached);
        // Для уже проверенного предложения считаем границу от конца base.
        // Маршрут в резерве и индекс достигнутого узла остаются прежними.
        if (rolling_junction && (scope || issued.size() < 2)) return false;
        const auto window_start = rolling_junction ? issued.last(1) : issued;
        std::optional<std::size_t> limit;
        if (checked_exit_after_lookahead) {
            // Резервы и выход проверены на том же снимке в opposing_group.
            // Повторная проверка не должна укоротить выдачу до узла в полосе.
            if (scope || rolling_junction || before_conflict || transit_departure || request.has_replace_tail() ||
                !traffic::matches_opposing_exit_after_lookahead(planner->grant_window, issued, tail, shared)) return false;
            limit = tail.size() - 1;
        } else if (rolling_junction && tail.size() == 2) {
            // В команду попал только подъезд P → X. Перед резервом ещё раз
            // проверяем X как место ожидания. Готовность по State проверяется ниже.
            if (terminal || !planner->grant_window.is_junction(tail.back()) ||
                !can_hold(tail.back(), false)) return false;
            limit = 1;
        } else if (!transit_departure) {
            limit = planner->grant_window.junction_end(window_start,
                tail, tail.size() - 1, terminal, [&](auto i) {
                    if (!scope) return i + 1 == tail.size();
                    return can_hold(tail[i], terminal && i + 1 == tail.size());
                }, shared);
        }
        if (rolling_junction && !limit) return false;
        if (before_conflict) {
            // Перепроверяем выбранную остановку перед общим участком.
            const auto stop = tail.size() - 1;
            if (planner->grant_window.stage_before_group(issued, tail, stop, before_conflict,
                    [&](auto i) { return i == stop && can_hold(tail[i], false); }) != stop) return false;
            limit = stop;
        }
        if (limit) {
            if (!*limit || (!scope && *limit + 1 != tail.size())) return false;
            if (!scope && (checked_exit_after_lookahead || planner->grant_window.is_junction(tail[1]) ||
                shared[0] || shared[1])) {
                if (!ready_to_cross(*mission, plan->second, step, *graph, base)) return false;
            }
            if (scope) {
                const auto count = base.nodes.size() + *limit;
                reserved.nodes.resize(count);
                reserved.edges.resize(count - 1);
                request.set_released_nodes(static_cast<std::uint32_t>(count));
            }
        }
        return true;
    };
    auto guards = traffic::admit_joint_grant(decision.kind, fit_exits, check_window);
    if (!guards) return false;
    // Проверяем только добавляемые рёбра после окончательного выбора границы.
    // Ранее выданная base и восстановление остаются без изменений.
    if (!scope && !joint_cycle_.empty()) {
        const auto tail = std::span(reserved.nodes).subspan(base.nodes.size() - 1);
        if (const auto* peer = joint_cycle_.blocker({*graph, traffic_availability_->traffic_occupants()},
                                                    mission->robot_id, tail)) {
            plan->second.base_wait.note("peer_state", *peer);
            return false;
        }
    }
    const bool finishes_step = reaches_step_end(plan->second, step, reserved, &request);
    // Перед записью повторно проверяем очередь и выезд на текущих резервах.
    const auto check = rolling_junction && decision.kind == traffic::GrantKind::Extension &&
        !request.has_replace_tail() ? PointCheck::Rolling : PointCheck::Normal;
    if (!stop_admitted(*mission, plan->second, step, reserved.nodes.back(), finishes_step,
                       true, nullptr, check)) return false;
    reserved.terminal_parking = finishes_step &&
        next_moving_step(plan->second, step) == plan->second.routes.size();

    ExtensionCommand command(std::move(request), plan->second.progress[step],
        traffic::GrantTiming{decision, traffic::GrantClock::now(), extensions_.size() + 1});
    command.protected_arrivals = std::move(*guards);

    extensions_.emplace(mission->id, std::move(command));
    // От постановки команды до установки резерва нет await.
    static_assert(std::is_nothrow_move_assignable_v<traffic::ProtectedRoute>);
    held->second = std::move(reserved);
    plan->second.stop_wait_reason.clear();
    plan->second.grant_block.reset();
    schedule_extension(mission->id, ExtensionSchedule::Clock::now());
    // Резерв установлен. Робот ещё не подтвердил новую base.
    plan->second.base_wait.note("queued");
    plan->second.base_wait.publish(traffic::GrantClock::now(), wait_log(mission->id, mission->robot_id));
    return true;
}

bool MissionRunner::queue_detour(const Mission& mission, const Plan& plan, std::size_t step,
                                 const Graph& graph, traffic::ProtectedRoute base,
                                 const routing::Route& route, std::size_t grant_edges,
                                 traffic::GrantDecision decision, const traffic::GrantWindow::PassageEdges& shared) {
    const auto old_size = base.nodes.size();
    dpv1::ExtendMissionRequest request;
    request.set_mission_id(mission.id);
    request.set_move_node_id("s" + std::to_string(step));
    request.set_revision(plan.progress[step].revision() + 1);
    request.set_released_nodes(static_cast<std::uint32_t>(old_size + grant_edges));

    auto* tail = request.mutable_replace_tail();
    tail->set_from_index(static_cast<std::uint32_t>(old_size - 1));
    for (std::size_t i = 0; i < route.edges.size(); ++i) {
        const auto node = route.nodes[i + 1];
        const auto edge = route.edges[i];
        *tail->add_nodes() = route_node(graph, node, i + 1 == route.edges.size());
        *tail->add_edges() = route_edge(graph.edges[edge]);
        if (i < grant_edges) {
            base.nodes.push_back(node);
            base.edges.push_back(edge);
        }
    }
    return queue_extension(std::move(request), std::move(base), decision, shared);
}

std::optional<ExtensionCommand::State>
MissionRunner::extension_state(
    const std::string& mission_id) const {

    auto found = extensions_.find(mission_id);
    if (found == extensions_.end()) {
        return std::nullopt;
    }

    return found->second.state();
}

void MissionRunner::observe_extension(
    const fms1::MissionStatus& status) {

    auto found = extensions_.find(status.mission_id());
    Mission* mission = missions_.find(status.mission_id());

    if (found == extensions_.end() ||
        !mission ||
        status.robot_id() != mission->robot_id) {
        return;
    }

    auto& command = found->second;

    for (const auto& step : status.steps()) {
        if (step.node_id() ==
                command.request().move_node_id() &&
            step.has_move()) {

            const auto before = command.state();
            command.observe(step.move());

            if (before != ExtensionCommand::State::Blocked &&
                command.state() == ExtensionCommand::State::Blocked) {
                spdlog::warn(
                    "[runner] extension {} blocked: {}",
                    status.mission_id(), command.reason());
            }

            break;
        }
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
    const auto sequence = robot->observed_order().node_sequence();
    const auto reached = sequence / 2;
    const auto revision = progress.confirmed_revision();
    if (!progress.update_rejected().empty() ||
        progress.released_nodes() > base.nodes.size() || progress.released_nodes() <= reached ||
        sequence % 2 != 0 || reached < base.reached ||
        robot->last_node_id() != graph.nodes[base.nodes[reached]].id ||
        !recovery_assessment::matches_order(*robot, mission->id, step, revision)) return {};

    const bool at_reported_node = reached == base.reached && progress.last_node_index() == reached &&
        progress.last_node_id() == robot->last_node_id();
    const auto healthy_standstill = [&] {
        return age <= traffic::DetourTiming::max_state_review && !robot->paused() && !robot->driving() &&
            !robot->safety().field_violation() && robot->safety().emergency_stop() == fms1::EMERGENCY_STOP_NONE &&
            std::ranges::none_of(robot->errors(), [](const auto& error) {
                return error.level() == fms1::ERROR_LEVEL_CRITICAL || error.level() == fms1::ERROR_LEVEL_FATAL;
            });
    };
    const auto healthy_stop = [&] {
        return healthy_standstill() && stopped_on_node(*robot, graph, progress.last_node_id());
    };
    // Ещё один локальный резерв может уже появиться. Для прибытия
    // достаточно State с последней подтверждённой ревизией.
    if (at_reported_node && progress.waiting_for_release() && healthy_stop())
        return {.boundary_state_ms = *sample};
    if (progress.revision() != revision) return {};
    if (progress.released_nodes() == reached + 1) {
        // Робот может сразу прислать конечный узел без отдельного State
        // об остановке на ребре. В control ещё удерживается последний проезд.
        if (reached == base.reached + 1 && reached + 1 == base.nodes.size() &&
            healthy_standstill() && stopped_on_node(*robot, graph, robot->last_node_id())) {
            return {.confirmed_exit_edges = 1,
                    .arrival = traffic::DetourObservation::Arrival{*sample, {graph.version, revision}}};
        }
        return {};
    }

    traffic::DetourObservation observation{};
    if (robot->driving() && !robot->paused()) {
        observation.fresh = age <= max_sample_age;
        observation.moving_order = traffic::DetourOrder{graph.version, revision};
    }
    // Учитываем только подтверждённую часть base. Свежий state может
    // подтвердить выезд ещё до того, как робот начнёт движение.
    if (!at_reported_node || progress.waiting_for_release()) return observation;
    if (robot->driving() || age <= traffic::DetourTiming::limits.max_sample_age)
        observation.confirmed_exit_edges = progress.released_nodes() - reached - 1;
    if (observation.confirmed_exit_edges && healthy_stop()) observation.departure_state_ms = *sample;
    if (observation.confirmed_exit_edges == 1 && reached + 2 == base.nodes.size() && healthy_standstill()) {
        const auto& from = graph.nodes[base.nodes[reached]];
        const auto& end = graph.nodes[base.nodes.back()];
        const auto& pose = robot->pose();
        const auto distance = std::hypot(pose.x() - end.x, pose.y() - end.y);
        // Поза из State уточняет причину остановки. Резерв ребра остаётся
        // до отдельного подтверждения нового lastNodeId.
        if (distance <= kOnNodeTolerance && distance < std::hypot(pose.x() - from.x, pose.y() - from.y))
            observation.arrival = traffic::DetourObservation::Arrival{*sample, {graph.version, revision}};
    }
    if (!observation.fresh) return observation;

    // Новый прогноз требует подтверждённого движения по текущему заказу.
    const auto& pose = robot->pose();
    const auto observed_at = max_sample_age - age;
    observation.progress = forecast.progress_at(
        graph, std::span(base.edges).first(base.reached + 1), base.reached,
        {observed_at, pose.x(), pose.y(), pose.theta()}, kOnNodeTolerance);
    if (observation.progress) {
        // Локально зарезервированный хвост может быть длиннее подтверждённого base.
        observation.progress->confirmed_edges = observation.confirmed_exit_edges;
    }
    return observation;
}

bool MissionRunner::detour_ready(const Mission& mission, const Plan& plan,
                                 const dpv1::ExtendMissionRequest& request) const {
    if (!mission.current_step || *mission.current_step < 0 ||
        request.move_node_id() != "s" + std::to_string(*mission.current_step)) return false;

    const auto step = static_cast<std::size_t>(*mission.current_step);
    const auto* graph = maps_.find(mission.map_id);
    const auto found = traffic_routes_.find(mission.robot_id);
    if (!graph || found == traffic_routes_.end() || !at_tail_boundary(mission, plan, step, *graph))
        return false;

    const auto& progress = plan.progress[step];
    const auto& base = found->second;
    const auto& tail = request.replace_tail();
    const auto anchor = progress.last_node_index();
    if (request.revision() != progress.revision() + 1 || tail.from_index() != anchor ||
        base.key != mission.id + "/" + std::to_string(journal_attempt(mission.id)) + "/" + request.move_node_id() ||
        base.version != graph->version || base.map != graph->map_id || base.reached != anchor ||
        base.nodes.size() != request.released_nodes() || base.edges.size() + 1 != base.nodes.size() ||
        tail.nodes_size() != tail.edges_size() || base.edges.size() <= anchor) return false;

    const auto tail_size = static_cast<std::size_t>(tail.edges_size());
    const auto released = base.edges.size() - anchor;
    if (released > tail_size) return false;

    try {
        // С командой сверяется именно защищённый префикс полной геометрии.
        for (std::size_t i = 0; i < released; ++i) {
            const auto at = anchor + i;
            if (graph->nodes.at(base.nodes[at + 1]).id != tail.nodes(static_cast<int>(i)).node_id() ||
                graph->edges.at(base.edges[at]).id != tail.edges(static_cast<int>(i)).edge_id()) return false;
        }
        if (!reserved_route_clear(*graph, base)) return false;
        if (released == tail_size) return true;

        // За время записи журнала путь соседа мог измениться.
        const auto active = missions_.active();
        const auto claims = traffic_passages(active);
        const auto& stop = graph->nodes.at(base.nodes.back()).id;
        if (claims.can_wait(mission.map_id, stop, mission.robot_id)) return true;
        // До и после записи журнала заново сверяем встречный маршрут.
        const auto& guard = extensions_.at(mission.id).merge_guard;
        if (!guard || extensions_.contains(guard->mission)) return false;
        const auto* other = missions_.find(guard->mission);
        if (!other || other->state != "RUNNING" || !other->current_step || other->robot_id != guard->robot)
            return false;
        const auto& peer = plans_.at(other->id);
        const auto& route = traffic_routes_.at(guard->robot);
        const auto& path = peer.routes.at(*other->current_step);
        const auto& move = peer.progress.at(*other->current_step);
        if (peer.status_instance != mission_stream_instance_ || peer.traffic_version != graph->version ||
            route.nodes.empty() || move.revision() != move.confirmed_revision() || !move.update_rejected().empty() ||
            move.released_nodes() != route.nodes.size() || route.edges.size() >= path.size() ||
            graph->nodes.at(route.nodes.back()).id != path[route.edges.size()])
            return false;
        return guard->permits(claims, base, route, std::span(path).subspan(route.edges.size()), stop);
    } catch (const std::logic_error&) {
        return false;
    }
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

bool MissionRunner::reserved_route_clear(const Graph& graph, const traffic::ProtectedRoute& base) const {
    // Сверяем тот же зарезервированный участок с текущими роботами и проездами.
    try {
        std::vector<traffic::ProtectedRoute> held;
        held.reserve(traffic_routes_.size());
        for (const auto& [robot, route] : traffic_routes_) held.push_back(route);
        return traffic_gate_.check(graph, traffic_availability_->traffic_occupants(), held, base).granted;
    } catch (const std::logic_error&) {
        return false;
    }
}

void MissionRunner::discard_unstaged_detour(const Mission& mission,
                                            const dpv1::ExtendMissionRequest& request) {
    // До первой записи команда не могла уйти. Освобождаем только новый остаток.
    auto& held = traffic_routes_.at(mission.robot_id);
    const auto anchor = request.replace_tail().from_index();
    held.nodes.resize(static_cast<std::size_t>(anchor) + 1);
    held.edges.resize(anchor);
    held.terminal_parking = false;
    extension_schedule_.cancel(mission.id);
    extensions_.erase(mission.id);
}

void MissionRunner::schedule_extension(const std::string& id, ExtensionSchedule::Time due) {
    if (extension_schedule_.schedule(id, due)) extension_timer_.cancel();
}

asio::awaitable<void> MissionRunner::extension_loop() {
    std::size_t batch = 0;
    while (!stopped_) {
        auto id = extension_schedule_.take_ready(ExtensionSchedule::Clock::now());
        if (!id) {
            batch = 0;
            // Ждём ближайшего повтора или новой готовой команды.
            extension_timer_.expires_at(extension_schedule_.next_due());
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

asio::awaitable<void> MissionRunner::send_extension(const std::string& id) {
    auto entry = extensions_.find(id);
    if (entry == extensions_.end()) co_return;

    const auto epoch = mission_stream_epoch_;
    const bool replacing = entry->second.request().has_replace_tail();
    Mission* mission = missions_.find(id);

    if (!mission ||
        mission->finished() ||
        entry->second.state() ==
            ExtensionCommand::State::Confirmed) {
        const auto plan = plans_.find(id);
        if (replacing && mission && !mission->finished() && plan != plans_.end() && plan->second.tail_write)
            co_return; // Стрим ещё не установил подтверждённую геометрию.
        extension_schedule_.cancel(id);
        extensions_.erase(entry);
        co_return;
    }

    if (mission->state != "RUNNING" ||
        entry->second.state() ==
            ExtensionCommand::State::Blocked) {
        co_return;
    }

    if (!traffic_ready()) {
        if (replacing || !recovery_move(*mission)) co_return;
        entry->second.require_scope();
    }
    auto timing = entry->second.begin_timing(traffic::GrantClock::now());
    // During recovery observe_checkpoint() already verifies the robot's
    // exact running step. A staged write must still be retried if its
    // journal acknowledgement was lost, even while observation is stale.
    if (!entry->second.requires_scope()) {
        dpv1::GetMissionRequest get;
        get.set_mission_id(id);
        dpv1::GetMissionResponse got;
        const auto checked = co_await services_.call<&Dispatch::PrepareAsyncGetMission>(
            *services_.dispatch, get, got);
        if (stopped_) co_return;
        entry = extensions_.find(id);
        mission = missions_.find(id);
        if (!checked.ok() || !traffic_ready() || entry == extensions_.end() || !mission ||
            mission->state != "RUNNING" || entry->second.state() == ExtensionCommand::State::Blocked ||
            entry->second.state() == ExtensionCommand::State::Confirmed) co_return;
        if (got.status().mission_id() != id || got.status().robot_id() != mission->robot_id ||
            got.status().state() != fms1::MISSION_STATE_RUNNING ||
            got.status().current_node_id() != entry->second.request().move_node_id()) {
            entry->second.block("mission or current step changed; reconcile before extending");
            co_return;
        }
        observe_extension(got.status());
    }

    if (entry->second.state() !=
        ExtensionCommand::State::DispatchPending) {
        co_return;
    }

    // Копия переживает await; сохранённую команду не изменяем.
    const auto request = entry->second.request();
    ControlCommandJournal::Handle saved_command;
    try {
        if (replacing) {
            const auto& plan = plans_.at(id);
            if (epoch != mission_stream_epoch_ || !detour_ready(*mission, plan, request)) {
                if (!plan.tail_write) discard_unstaged_detour(*mission, request);
                co_return;
            }
        }
        // Проверяем выезды и при адресной выдаче. Если потерян ответ БД,
        // разрешаем повтор записи. Перед отправкой проверка обязательна.
        const bool retry_write = entry->second.requires_scope() && !command_journal_.all_stored(id);
        if (!retry_write && !joint_ready(*mission, entry->second)) co_return;
        saved_command = stage_command(id,
            fms::database::v1::CONTROL_COMMAND_KIND_EXTEND_MISSION,
            request.SerializeAsString(), request.move_node_id(), request.revision());
        if (replacing) plans_.at(id).tail_write = saved_command;
    } catch (const std::exception& error) {
        entry->second.block(error.what());
        spdlog::error("[journal] cannot stage extension {}: {}", id, error.what());
        co_return;
    }
    const bool scoped_before_write = entry->second.requires_scope();
    if (timing) timing->journal_started = traffic::GrantClock::now();
    const auto saved = co_await command_journal_.persist(saved_command);
    if (stopped_) co_return;
    if (timing) timing->journal_finished = traffic::GrantClock::now();
    if (!saved.ok()) {
        if (timing) log_grant(*timing, saved_command->record, scoped_before_write, "journal",
                              static_cast<int>(saved.error_code()), timing->journal_finished);
        co_return;
    }
    entry = extensions_.find(id);
    mission = missions_.find(id);
    if (entry == extensions_.end() || !mission ||
        mission->state != "RUNNING" ||
        entry->second.state() != ExtensionCommand::State::DispatchPending ||
        entry->second.request().move_node_id() != request.move_node_id() ||
        entry->second.request().revision() != request.revision()) co_return;
    dpv1::ExtendMissionResponse response;

    grpc::Status sent;
    if (!traffic_ready() || epoch != mission_stream_epoch_) {
        if (replacing || !recovery_move(*mission)) co_return;
        entry->second.require_scope();
    }
    if (replacing) {
        const auto plan = plans_.find(id);
        if (plan == plans_.end() ||
            plan->second.tail_write != saved_command || !detour_ready(*mission, plan->second, request)) {
            // Журнал уже записан. Оставляем защиту и позже сверяем тот же запрос.
            co_return;
        }
    }
    // ACK мог прийти уже при другой обстановке. Резерв и запись не меняем.
    if (!joint_ready(*mission, entry->second)) co_return;

    const bool scoped = entry->second.requires_scope();
    if (scoped) {
        const auto permit = assess_motion(id, mission->robot_id, false, &request);
        if (!permit.route.granted || !traffic_availability_->robot_epoch()) co_return;
        dpv1::RecoveryExtendRequest envelope;
        fill_scope(*envelope.mutable_scope(), permit, mission->robot_id,
                   journal_attempt(id), traffic_availability_->robot_epoch());
        *envelope.mutable_command() = request;
        if (timing) timing->rpc_started = traffic::GrantClock::now();
        sent = co_await services_.call<&Dispatch::PrepareAsyncExtendMissionDuringRecovery>(
            *services_.dispatch, envelope, response);
    } else {
        if (!traffic_ready()) co_return;
        if (!replacing) {
            if (!mission->current_step || *mission->current_step < 0 ||
                request.move_node_id() != std::format("s{}", *mission->current_step)) co_return;
            const auto step = static_cast<std::size_t>(*mission->current_step);
            const auto& plan = plans_.at(id);
            const auto* graph = maps_.find(mission->map_id);
            const auto held = traffic_routes_.find(mission->robot_id);
            // Пока БД записывала команду, робот мог проехать часть старого base,
            // а другой робот мог занять новый участок. Используем свежий резерв.
            if (step >= plan.progress.size() || !graph || graph->version != plan.traffic_version ||
                held == traffic_routes_.end() ||
                held->second.key != id + "/" + std::to_string(journal_attempt(id)) + "/" +
                                        request.move_node_id() ||
                held->second.nodes.size() != request.released_nodes() ||
                !reserved_route_clear(*graph, held->second)) co_return;
        }
        if (timing) timing->rpc_started = traffic::GrantClock::now();
        sent = co_await services_.call<&Dispatch::PrepareAsyncExtendMission>(*services_.dispatch, request, response);
    }

    if (stopped_) co_return;
    if (timing) log_grant(*timing, saved_command->record, scoped, "dispatch",
                          static_cast<int>(sent.error_code()), traffic::GrantClock::now());

    entry = extensions_.find(id);
    mission = missions_.find(id);

    if (entry == extensions_.end() ||
        !mission ||
        mission->state != "RUNNING") {
        co_return;
    }

    if (sent.ok()) {
        entry->second.observe(response.progress());
        if (entry->second.state() == ExtensionCommand::State::Confirmed)
            schedule_extension(id, ExtensionSchedule::Clock::now());
    } else {
        switch (sent.error_code()) {
            case grpc::StatusCode::ABORTED:
                if (!replacing && sent.error_message() == "scoped extension retry required")
                    entry->second.require_scope();
                break;
            case grpc::StatusCode::FAILED_PRECONDITION:
                if (replacing && sent.error_message() ==
                    "robot must confirm the current order and stop at the end of base") break;
                entry->second.block(sent.error_message());
                break;
            case grpc::StatusCode::UNAVAILABLE:
            case grpc::StatusCode::DEADLINE_EXCEEDED:
            case grpc::StatusCode::CANCELLED:
            case grpc::StatusCode::UNKNOWN:
            case grpc::StatusCode::INTERNAL:
                // Сверка и повтор только сохранённого запроса.
                break;

            default:
                entry->second.block(sent.error_message());
                break;
        }
    }

    if (entry->second.state() ==
        ExtensionCommand::State::Blocked) {
        spdlog::warn(
            "[runner] extension {} blocked: {}",
            id, entry->second.reason());
    }
}

void MissionRunner::configure_traffic(AvailabilityTracker& availability, AlarmEngine& alarms) {

    traffic_availability_ = &availability;
    traffic_alarms_ = &alarms;
    availability.on_traffic_epoch = [this] { invalidate_inventory(); };
}

bool MissionRunner::recovery_move(const Mission& mission) {
    return !mission.transit_yield && mission.steps.size() == 1 && mission.steps.front().actions.empty();
}

bool MissionRunner::recovery_assignment_ready() const {
    return !stopped_ && (!traffic_snapshot_ || !checkpoint_jobs_.empty()) && current_inventory() &&
           traffic_availability_ && traffic_availability_->robot_epoch() && traffic_availability_->assessment_fleet_ready();
}

bool MissionRunner::queue_recovery_extension(const Mission& mission) {
    if (!traffic_availability_ || !traffic_availability_->robot_epoch() ||
        !recovery_move(mission) || mission.state != "RUNNING" || extensions_.contains(mission.id) ||
        !mission.current_step || *mission.current_step != 0) return false;
    const auto started = traffic::GrantClock::now();
    auto permit = assess_route(mission.id, mission.robot_id);
    if (!permit.route.granted) return false;
    auto planned = plans_.find(mission.id);
    if (planned == plans_.end() || planned->second.progress.empty()) return false;
    const auto& previous = planned->second.progress.front();
    if (previous.last_node_index() + 1 < previous.released_nodes()) {
        const auto* timed = maps_.timed_detour(mission.map_id);
        if (!timed) return false;
        const auto end = timed->grant_window.approach_end(permit.proposed.nodes);
        // При адресной сверке не выдаём сразу второй командой весь оставшийся путь.
        if (end && previous.released_nodes() <= *end + 1) return false;
    }
    dpv1::ExtendMissionRequest command;
    command.set_mission_id(mission.id);
    command.set_move_node_id("s0");
    command.set_revision(previous.revision() + 1);
    command.set_released_nodes(previous.total_nodes());
    const auto& attempts = planned->second.step_attempts;
    if (!queue_extension(std::move(command), std::move(permit.proposed),
                         traffic::grant_decision(traffic::GrantKind::Recovery, started, 0,
                                        attempts.empty() ? 0 : attempts.front()))) return false;
    extensions_.at(mission.id).require_scope();
    return true;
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
    traffic_editing_.erase(map);
}

void MissionRunner::track_traffic(
    Mission& mission,
    Plan& plan,
    std::size_t step) {

    if (step >= plan.progress.size() ||
        step >= plan.routes.size() ||
        step >= plan.edges.size()) {
        throw std::runtime_error("traffic step outside plan");
    }

    const auto* graph = maps_.find(mission.map_id);

    if (!graph || graph->version != plan.traffic_version) {
        throw std::runtime_error("traffic map version changed");
    }

    const auto& progress = plan.progress[step];
    const auto& nodes = plan.routes[step];
    const auto& edges = plan.edges[step];

    if (nodes.empty() ||
        edges.size() != nodes.size() - 1 ||
        progress.total_nodes() != nodes.size() ||
        progress.released_nodes() == 0 ||
        progress.released_nodes() > nodes.size() ||
        progress.last_node_index() >= progress.released_nodes() ||
        progress.last_node_id() !=
            nodes[progress.last_node_index()]) {
        throw std::runtime_error(
            "invalid indexed traffic progress");
    }

    traffic::ProtectedRoute next;
    next.robot = mission.robot_id;
    next.key = mission.id + "/" + std::to_string(journal_attempt(mission.id)) + "/s" + std::to_string(step);
    next.map = mission.map_id;
    next.version = graph->version;
    next.reached = progress.last_node_index();
    // Keep the approach to the final node until the robot actually stops on it.
    if (step + 1 == plan.routes.size() && nodes.size() > 1 && next.reached + 1 == nodes.size())
        --next.reached;

    std::size_t released = progress.released_nodes();
    auto old = traffic_routes_.find(mission.robot_id);
    bool pending_detour = false;

    if (old != traffic_routes_.end()) {
        const auto& held = old->second;

        if (held.key == next.key) {
            if (held.map != next.map ||
                held.version != next.version) {
                throw std::runtime_error(
                    "protected traffic map changed");
            }

            if (const auto pending = extensions_.find(mission.id); pending != extensions_.end()) {
                const auto& request = pending->second.request();
                pending_detour = request.has_replace_tail() &&
                    request.move_node_id() == "s" + std::to_string(step) && progress.revision() < request.revision();
            }
            if (!pending_detour) released = std::max(released, held.nodes.size());
            next.reached = std::max(next.reached, held.reached);
        } else {
            const auto start = graph->find_node(nodes.front());

            if (!start ||
                held.map != next.map ||
                held.version != next.version ||
                held.reached + 1 != held.nodes.size() ||
                held.nodes.back() != *start) {
                throw std::runtime_error(
                    "previous base has not been cleared");
            }
        }
    }

    if (released > nodes.size()) {
        throw std::runtime_error(
            "protected base exceeds route");
    }
    next.terminal_parking = released == nodes.size() &&
        next_moving_step(plan, step) == plan.routes.size();

    for (std::size_t i = 0; i < released; ++i) {
        const auto node = graph->find_node(nodes[i]);

        if (!node) {
            throw std::runtime_error(
                "traffic node missing from map");
        }

        next.nodes.push_back(*node);

        if (i != 0) {
            auto edge = std::find_if(
                graph->edges.begin(),
                graph->edges.end(),
                [&](const auto& edge) {
                    return edge.id == edges[i - 1];
                });

            if (edge == graph->edges.end() ||
                edge->from != next.nodes[i - 1] ||
                edge->to != next.nodes[i]) {
                throw std::runtime_error(
                    "traffic edge mismatch");
            }

            next.edges.push_back(
                static_cast<std::uint32_t>(
                    edge - graph->edges.begin()));
        }
    }

    if (pending_detour) {
        const auto& held = old->second;
        if (next.nodes.size() > held.nodes.size() || next.edges.size() > held.edges.size() ||
            !std::equal(next.nodes.begin(), next.nodes.end(), held.nodes.begin()) ||
            !std::equal(next.edges.begin(), next.edges.end(), held.edges.begin()))
            throw std::runtime_error("protected prefix changed while waiting for detour");
        // Старый статус проверяем по старому пути. Возможный новый участок сохраняем целиком.
        return;
    }
    if (old != traffic_routes_.end() &&
        old->second.key == next.key &&
        (!std::equal(
            old->second.nodes.begin(),
            old->second.nodes.end(),
            next.nodes.begin()) ||
         !std::equal(
            old->second.edges.begin(),
            old->second.edges.end(),
            next.edges.begin()))) {
        throw std::runtime_error(
            "protected traffic prefix changed");
    }

    traffic_routes_.insert_or_assign(
        mission.robot_id, std::move(next));
}

void MissionRunner::on_traffic_state(const fms1::RobotStatus* before, const fms1::RobotStatus& after) {
    if (detour_state_deadlines_.contains(after.robot_id()) &&
        (!before || millis(after.last_state_at()) > millis(before->last_state_at())))
        traffic_timer_.cancel();
}

asio::awaitable<void> MissionRunner::traffic_loop() {
    traffic::replay::DecisionCapture capture(env_or("FMS_TRAFFIC_REPLAY_MISSIONS", ""));
    using Exit = traffic::ExitConfirmation;
    std::map<std::string, Exit> confirmations;
    std::map<std::string, traffic::GroupTurn> turns;
    traffic::GroupTurnPause::Orders departure_orders;
    traffic::RouteAlternatives route_search;
    std::map<std::string, traffic::JointBoundary> deferred;
    std::map<std::string, traffic::JointApproach> approaches;
    traffic::WaitContinuity continuity;
    while (!stopped_) {
        auto wake_at = std::chrono::steady_clock::now() + std::chrono::milliseconds(200);
        for (const auto& entry : detour_state_deadlines_) wake_at = std::min(wake_at, entry.second);
        traffic_timer_.expires_at(wake_at);

        // Защита действует только внутри расчёта. После пробуждения заново
        // проверяем State, версию маршрута, резервы и возможность остановки.
        joint_cycle_.clear();
        co_await traffic_timer_.async_wait(
            asio::as_tuple(asio::use_awaitable));

        if (stopped_) co_return;
        detour_state_deadlines_.clear();
        try {
            const auto active = missions_.active();
            refresh_drop_documents(active);
            const auto no_longer_running = [&](const auto& entry) {
                const auto* mission = missions_.find(entry.first);
                return !mission || mission->state != "RUNNING";
            };
            std::erase_if(traffic_wait_reason_, no_longer_running);
            std::erase_if(detour_waits_, no_longer_running);
            std::erase_if(confirmations, no_longer_running);
            std::erase_if(turns, no_longer_running);
            group_holds_.clear();
            std::erase_if(deferred, no_longer_running);
            auto previous = std::exchange(approaches, {});
            std::set<std::string> postponed;
            const auto now = now_ms();
            const auto healthy_state = [&](const std::string& id) -> std::optional<int64_t> {
                const auto* r = traffic_availability_->live_status(id, mission_stream_instance_);
                if (!r || r->paused() || r->safety().field_violation() ||
                    r->safety().emergency_stop() != fms1::EMERGENCY_STOP_NONE) return {};
                const auto at = millis(r->last_state_at());
                if (!at || *at > now || now - *at > traffic::DetourTiming::state_interval) return {};
                if (std::ranges::any_of(r->errors(), [](const auto& error) {
                    return error.level() == fms1::ERROR_LEVEL_CRITICAL || error.level() == fms1::ERROR_LEVEL_FATAL;
                })) return {};
                return at;
            };
            const auto healthy = [&](const std::string& id) { return healthy_state(id).has_value(); };
            if (!traffic_ready()) {
                continuity = {};
                route_search = {};
                confirmations.clear();
                const traffic::GroupTurnPause pause{waiting_plans_, traffic_routes_, mission_stream_epoch_,
                                                    traffic::GrantClock::now()};
                const auto held_keys = pause.hold(turns, departure_orders,
                    (!turns.empty() || !departure_orders.empty()) && !checkpoint_jobs_.empty() &&
                    traffic_inputs_ready({}) && uncertain_.empty(),
                    checkpoint_jobs_, [&](const auto& id) { return journal_attempt(id); }, healthy);
                for (auto& [mission_id, plan] : plans_) plan.grant_block.reset();
                for (const auto* mission : active) {
                    // Адресное восстановление не должно выдать base в обход очереди.
                    const auto base = traffic_routes_.find(mission->robot_id);
                    if (base != traffic_routes_.end() && held_keys.contains(base->second.key)) continue;
                    if (queue_recovery_extension(*mission)) break;
                }
                continue;
            }

            std::set<std::string> active_robots;
            for (auto* mission : active) {
                if (mission->state != "QUEUED") {
                    active_robots.insert(mission->robot_id);
                }
            }

            // Завершённый путь заменяется фактической позицией
            // стоящего робота из полного inventory.
            std::erase_if(
                traffic_routes_,
                [&](const auto& item) {
                    return
                        !active_robots.contains(item.first) &&
                        item.second.reached + 1 ==
                            item.second.nodes.size();
                });

            std::vector<const Mission*> transit_moves;
            // Сначала учитываем ВСЕ активные разрешённые пути.
            for (Mission* mission : active) {
                if (mission->state == "QUEUED" ||
                    is_next(mission->id)) {
                    continue;
                }

                auto plan = plans_.find(mission->id);
                if (plan == plans_.end()) {
                    throw std::runtime_error(
                        "traffic plan missing");
                }

                const int step =
                    mission->current_step.value_or(0);

                if (step < 0) {
                    throw std::runtime_error(
                        "invalid traffic current step");
                }

                track_traffic(
                    *mission,
                    plan->second,
                    static_cast<std::size_t>(step));
                if (mission->transit_yield) transit_moves.push_back(mission);
            }

            std::vector<traffic::ProtectedRoute> held;
            held.reserve(traffic_routes_.size());
            for (const auto& [robot, route] : traffic_routes_) {
                held.push_back(route);
            }

            const auto occupants =
                traffic_availability_->traffic_occupants();
            continuity.begin(mission_stream_epoch_, held, occupants);

            // Строим заявки по карте и узлу по запросу и обновляем их после
            // постановки замены хвоста.
            std::optional<traffic::TrafficPassages> passages;

            std::vector<GrantCandidate> ordered;
            ordered.reserve(active.size());
            const auto tick = traffic::GrantWait::Clock::now();
            const auto watch_state = [&](const std::string& robot, Exit::Clock::time_point until) {
                const auto [it, fresh] = detour_state_deadlines_.try_emplace(robot, until);
                if (!fresh) it->second = std::min(it->second, until);
            };

            for (auto* mission : active) {
                if (mission->state != "RUNNING" || !mission->current_step) continue;
                auto& plan = plans_.at(mission->id);
                const auto step = static_cast<std::size_t>(*mission->current_step);
                const auto& progress = plan.progress.at(step);
                const auto position = plan.boundary_position(step);
                const bool confirmed = progress.revision() == progress.confirmed_revision() &&
                    progress.update_rejected().empty();
                const bool has_tail = progress.released_nodes() < progress.total_nodes();
                const bool waiting = confirmed && has_tail && progress.waiting_for_release() &&
                    progress.last_node_index() + 1 == progress.released_nodes() &&
                    plan.status_instance == mission_stream_instance_;

                // Смена причины блокировки у того же узла сохраняет начало ожидания.
                // Наблюдаем даже в ожидании ACK, пока робот ещё не проехал дальше.
                plan.grant_wait.observe(position, waiting, tick, mission_stream_epoch_);
                // Сначала обновляем историю всех заявок. Порядок обхода в этом
                // такте не должен влиять на выбор первого робота.
                if (waiting) plan.grant_wait.confirm_passage(traffic_routes_);
                plan.grant_block.observe(position, waiting);
                // Сначала собираем подтверждения всех роботов, затем выбираем выдачу.
                observe_point_arrival(*mission, plan, step);
                if (!confirmed || !has_tail ||
                    progress.revision() == std::numeric_limits<std::uint32_t>::max() ||
                    extensions_.contains(mission->id)) continue;
                ordered.push_back({mission, &plan, step, position.attempt, plan.grant_wait.rank(mission->priority, tick),
                                   mission->assigned_at_ms.value_or(mission->created_at_ms)});
            }
            std::ranges::sort(ordered, [](const auto& a, const auto& b) {
                if (a.rank != b.rank) return a.rank > b.rank;
                if (a.assigned_at != b.assigned_at) return a.assigned_at < b.assigned_at;
                return a.mission->id < b.mission->id;
            });

            // Пробный отказ ещё может смениться успешной выдачей в этом же проходе.
            const auto publish_waits = [&] {
                const auto now = traffic::GrantClock::now();
                for (const auto& c : ordered) {
                    if (!c.plan->base_wait.active()) continue;
                    if (extensions_.contains(c.mission->id)) c.plan->base_wait.note("queued");
                    c.plan->base_wait.publish(now, wait_log(c.mission->id, c.mission->robot_id));
                }
            };

            // Индексируем ближайшие невыданные узлы каждого кандидата.
            traffic::IntersectionRequests intersections;
            WaitingGoals waiting_goals;
            for (std::size_t i = 0; i < ordered.size(); ++i) {
                const auto& entry = ordered[i];
                const auto& path = entry.plan->routes[entry.step];
                const auto& progress = entry.plan->progress[entry.step];
                const auto released = progress.released_nodes();
                for (std::size_t index = released;
                     index + 1 < path.size() && index - released < traffic::GrantWindow::intersection_lookahead;
                     ++index) {
                    intersections.add(entry.mission->map_id, path[index], i);
                }
                // Для сравнения важны роботы, которые уже ждут выдачу до
                // близкой цели. Индекс полный до начала выдачи в этом проходе.
                if (released < path.size() && path.size() - released <= traffic::GrantWindow::intersection_lookahead &&
                    progress.waiting_for_release() && progress.last_node_index() + 1 == released &&
                    entry.plan->status_instance == mission_stream_instance_) {
                    waiting_goals.emplace(std::pair{std::string_view(entry.mission->map_id),
                                                   std::string_view(path.back())}, &entry);
                }
            }
            const auto opposing = opposing_requests(active, ordered);
            std::erase_if(departure_orders, [&](const auto& saved) {
                const auto leader = traffic_routes_.find(saved.first);
                return saved.second.epoch != mission_stream_epoch_ || leader == traffic_routes_.end() ||
                    !saved.second.issued(leader->second);
            });
            std::size_t grants = 0;
            using Routes = traffic::TurnRoutes;
            // Снимок для сравнения съездов. Он не добавляет заявок в opposing.
            std::map<std::string_view, std::vector<Routes::Preview>> previews;
            const auto preview = [&](const Graph& graph) -> const auto& {
                auto [it, fresh] = previews.try_emplace(graph.map_id);
                if (!fresh) return it->second;
                for (const auto& c : ordered) {
                    const auto& m = *c.mission;
                    const auto& p = *c.plan;
                    if (m.map_id != graph.map_id || p.traffic_version != graph.version ||
                        p.status_instance != mission_stream_instance_ || extensions_.contains(m.id) ||
                        confirmations.contains(m.id) || m.transit_yield || !m.yield_from.empty() ||
                        !healthy(m.robot_id)) continue;
                    const auto& base = traffic_routes_.at(m.robot_id);
                    const auto& state = p.progress[c.step];
                    if (base.nodes.size() != state.released_nodes() || base.reached != state.last_node_index()) continue;
                    std::span<const std::string> next;
                    if (c.step + 1 < p.routes.size() && m.steps[c.step].actions.empty())
                        next = p.routes[c.step + 1];
                    if (auto peer = Routes::preview(graph, base, p.routes[c.step], next))
                        it->second.push_back(std::move(*peer));
                }
                return it->second;
            };
            std::array<traffic::ForkReview::Growth, kMaxGrantsPerTick> added{};
            const auto update_held = [&](const GrantCandidate& candidate) {
                previews.erase(candidate.mission->map_id);
                const auto& robot = candidate.mission->robot_id;
                const auto route = std::ranges::lower_bound(held, robot, {}, &traffic::ProtectedRoute::robot);
                // Вектор held в этом проходе не меняет размер. Запоминаем границу до продления.
                added[grants++] = {&*route, route->nodes.size(),
                    candidate.plan->progress[candidate.step].confirmed_revision()};
                const auto& next = traffic_routes_.at(robot);
                // До замены снимка видны обе границы base. У одного лидера
                // может быть несколько ожидающих с разными сроками.
                if (!detour_waits_.empty()) {
                    const auto& command = extensions_.at(candidate.mission->id);
                    const auto issued = Exit::Clock::now();
                    for (const auto& [id, wait] : detour_waits_) {
                        if (confirmations.contains(id) || (wait.blocker != robot &&
                            (!wait.queue || !wait.queue->members.contains(robot)))) continue;
                        const auto* other = missions_.find(id);
                        const auto plan = plans_.find(id);
                        if (!other || !other->current_step || plan == plans_.end()) continue;
                        const auto step = static_cast<std::size_t>(*other->current_step);
                        if (step >= plan->second.progress.size()) continue;
                        if (auto tracking = Exit::follow(issued, wait, plan->second.progress[step].revision(),
                                *route, next, command, candidate.step, candidate.step_attempt, mission_stream_epoch_)) {
                            watch_state(robot, tracking->until);
                            confirmations.emplace(id, std::move(*tracking));
                        }
                    }
                }
                *route = next;
            };
            const auto follow_stop = [&](const GrantCandidate& candidate, const Graph& graph,
                                         std::uint32_t from, std::uint32_t at, std::uint32_t to) {
                if (!passages) passages.emplace(traffic_passages(active));
                const auto& mission = *candidate.mission;
                const auto& before = graph.nodes[from].id;
                const auto& node = graph.nodes[at].id;
                const auto& after = graph.nodes[to].id;
                return passages->can_wait_following(graph.map_id, node, mission.robot_id, {before, after}) &&
                    !opposing_lane(opposing, graph.map_id, before, node, mission.robot_id).shared &&
                    !opposing_lane(opposing, graph.map_id, node, after, mission.robot_id).shared &&
                    stop_admitted(mission, *candidate.plan, candidate.step, at, false, false);
            };

            struct FollowingGrant {
                const GrantCandidate* candidate;
                traffic::ProtectedRoute route;
                std::size_t anchor;
                std::uint32_t after_stop;
                traffic::GrantDecision decision;
            };
            std::vector<FollowingGrant> following;
            struct PendingGrant {
                const GrantCandidate* candidate;
                traffic::ProtectedRoute route;
                std::optional<routing::Route> detour;
                traffic::GrantDecision decision;
                bool group_first;
                std::string_view approach_after; // Миссия, которой уже выдан общий участок.
                traffic::GrantWindow::PassageEdges shared;
                std::size_t before_conflict;
                bool rolling_junction;
                std::optional<std::uint32_t> after_stop;
                std::optional<std::uint32_t> following_approach_exit;
                std::size_t grants_when_checked;
                bool checked_exit_after_lookahead = false;
                bool side_exit = false;
                bool common_approach = false;
                std::optional<traffic::ProtectedRoute> direct;
                const GrantCandidate* clears_for = nullptr;
                Exit::Clock::time_point until{};
                std::optional<std::size_t> bypassed_node;
                std::optional<std::size_t> review_after;
                bool reserved = false;
                std::optional<std::uint32_t> approach_to;
                std::optional<traffic::DepartureOrder> departure_order;
                bool branch_change = false;
                bool selected_exit = false;
                bool linked_approach = false;
                bool linked_first = false;
            };
            std::vector<PendingGrant> pending;
            std::vector<traffic::JunctionBid> bids;
            pending.reserve(ordered.size());
            bids.reserve(ordered.size());
            struct BlockedGrant {
                const GrantCandidate& candidate;
                std::uint32_t goal;
                std::string reason;
                bool can_replace_tail;
                bool opposing_stop = false;
            };
            // Истёкший срок помним до смены шага или границы, чтобы не завести новый таймер.
            std::erase_if(turns, [&](const auto& entry) {
                const auto& route = entry.second.route;
                const auto owner = traffic_routes_.find(route.robot);
                return owner == traffic_routes_.end() || owner->second.key != route.key ||
                    owner->second.edges.size() != route.reached;
            });
            // Проверяем выбранный порядок до обхода заявок. Иначе встречный
            // успеет получить участок в том же цикле, в котором лидер вышел.
            using Turn = traffic::GroupTurn;
            // Один бюджет поиска на все карты. Снимки живут до конца прохода.
            std::map<std::string_view, const GrantCandidate*> candidates;
            std::map<std::string, std::pair<Routes, std::size_t>> groups;
            std::vector<traffic::AlternativeRequest> searches;
            const auto index_candidates = [&] {
                if (!candidates.empty()) return;
                for (const auto& c : ordered) candidates.emplace(c.mission->robot_id, &c);
            };
            if (!turns.empty()) index_candidates();
            for (const auto& [id, turn] : turns) {
                if (!turn.active || !turn.order || turn.epoch != mission_stream_epoch_) continue;
                const auto& map = turn.route.map;
                const auto* graph = maps_.find(map);
                const auto* timed = maps_.timed_detour(map);
                auto* router = maps_.router(map);
                if (!graph || !timed || !router || turn.route.version != graph->version) continue;
                auto group = Routes::collect(turn, traffic_routes_, [&](const auto& base)
                    -> std::optional<Routes::Approach> {
                    const auto it = candidates.find(base.robot);
                    if (it == candidates.end() || !healthy(base.robot)) return {};
                    const auto& c = *it->second;
                    const auto& m = *c.mission;
                    if (m.map_id != map || m.transit_yield || c.step_attempt != 1 ||
                        confirmations.contains(m.id) || c.plan->traffic_version != graph->version ||
                        c.plan->progress[c.step].released_nodes() != base.nodes.size()) return {};
                    traffic::Time eta = 0;
                    if (base.reached == base.edges.size()) {
                        if (!confirmed_boundary(m, *c.plan, c.step, *graph)) return {};
                    } else {
                        // Сосед ещё едет. Возраст State влияет только на оценку времени.
                        constexpr auto age = traffic::DetourTiming::state_interval;
                        const auto motion = detour_observation(*graph, base, timed->forecast, now, age).progress;
                        if (!motion) return {};
                        const auto left = std::span(base.edges).subspan(base.reached);
                        const auto arrival = timed->grant_window.confirmed_approach_time(left, *motion, age);
                        if (!arrival) return {};
                        eta = *arrival;
                    }
                    return Routes::Approach{requested_path(*graph, c, base), eta};
                });
                if (!group) continue;
                const auto it = groups.try_emplace(id, std::move(*group), searches.size()).first;
                searches.push_back(it->second.first.request(*graph, *router, traffic_routes_));
            }
            const auto alternatives = route_search.cycle(searches);
            auto exit_budget = traffic::RouteAlternatives::limit - alternatives.expanded;
            Routes::Entries entries;
            if (!groups.empty()) {
                for (const auto& [edge, p] : opposing) {
                    const auto& [map, from, to] = edge;
                    const bool future = p.mission->current_step != static_cast<int>(p.step);
                    entries.emplace(std::pair{map, to}, future ? std::string_view{} : p.mission->robot_id);
                }
            }
            // Сравниваем варианты на одном снимке. Защищаем выезды даже
            // тогда, когда команда соседу ещё ждёт записи в журнал.
            const auto with_scene = [&](const Graph& graph, const traffic::GrantWindow& window,
                                        const std::string& robot, const auto& evaluate) {
                index_candidates();
                if (!passages) passages.emplace(traffic_passages(active));
                const auto can_stop = [&](const auto& plan, auto at, std::string_view replaced) {
                    const auto& p = *candidates.at(plan.robot);
                    const auto node = plan.nodes[at];
                    const bool final = at == plan.edges.size();
                    return (final || passages->can_wait(graph.map_id, graph.nodes[node].id, plan.robot, replaced)) &&
                        stop_admitted(*p.mission, *p.plan, p.step, node, final, false);
                };
                bool visited = false;
                const auto check = [&](auto& router, auto fleet, auto exits) {
                    visited = true;
                    return evaluate(traffic::RouteScene{graph, router, window, fleet, traffic_routes_, exits, can_stop});
                };
                if (!with_joint_exits(graph, robot, check)) return false;
                // Без защищённых выездов with_joint_exits не вызывает check.
                if (visited) return true;
                auto* router = maps_.router(graph.map_id);
                return router && check(*router, std::span(occupants), std::span<const traffic::RequiredDeparture>{});
            };
            const auto follow_turn = [&](const GrantCandidate& c, Turn& turn) {
                const auto& m = *c.mission;
                const auto* graph = maps_.find(m.map_id);
                const auto* planner = maps_.timed_detour(m.map_id);
                const auto lead = traffic_routes_.find(turn.leader);
                if (!graph || !planner || turn.epoch != mission_stream_epoch_ ||
                    postponed.contains(m.id) || extensions_.contains(m.id) || confirmations.contains(m.id) ||
                    !healthy(m.robot_id) || !healthy(turn.leader) ||
                    !at_tail_boundary(m, *c.plan, c.step, *graph)) return false;
                const auto& owner = traffic_routes_.at(m.robot_id);
                if (owner.key != turn.route.key || owner.reached != turn.route.reached) return false;
                const auto observed = lead == traffic_routes_.end() ? traffic::DetourObservation{} :
                    detour_observation(*graph, lead->second, planner->forecast, now);
                if (!passages) passages.emplace(traffic_passages(active));
                const auto valid = [&](const GrantCandidate& entry, const traffic::ProtectedRoute& path) {
                    const auto& job = *entry.mission;
                    const auto& base = traffic_routes_.at(job.robot_id);
                    if (base.key != path.key || base.robot != path.robot || base.reached != path.reached ||
                        base.edges.size() != path.reached || entry.plan->traffic_version != path.version) return false;
                    // Сверяем только выдаваемый отрезок, не копируем весь оставшийся маршрут.
                    const auto& nodes = entry.plan->routes[entry.step];
                    const auto& edges = entry.plan->edges[entry.step];
                    if (nodes.size() < path.nodes.size() || edges.size() < path.edges.size()) return false;
                    for (auto i = path.reached; i < path.edges.size(); ++i)
                        if (graph->edges.at(path.edges[i]).id != edges[i] ||
                            graph->nodes.at(path.nodes[i + 1]).id != nodes[i + 1]) return false;
                    const auto stop = path.nodes.back();
                    return passages->can_wait(job.map_id, graph->nodes[stop].id, job.robot_id) &&
                        stop_admitted(job, *entry.plan, entry.step, stop,
                                      reaches_step_end(*entry.plan, entry.step, path), false);
                };
                if (!valid(c, turn.route)) return false;

                // Не удерживаем сменившуюся миссию или уже выехавшего робота.
                std::vector<const GrantCandidate*> behind;
                const GrantCandidate* first = &c;
                for (const auto& key : turn.yielding) {
                    const auto peer = std::ranges::find_if(ordered, [&](const auto& p) {
                        return traffic_routes_.at(p.mission->robot_id).key == key;
                    });
                    if (peer == ordered.end() || extensions_.contains(peer->mission->id) ||
                        postponed.contains(peer->mission->id) || confirmations.contains(peer->mission->id) ||
                        !healthy(peer->mission->robot_id) ||
                        !confirmed_boundary(*peer->mission, *peer->plan, peer->step, *graph)) return false;
                    if (turn.peer && key == turn.peer->key) first = &*peer;
                    behind.push_back(&*peer);
                }
                if (turn.peer && (first == &c || first->mission->transit_yield || !valid(*first, *turn.peer)))
                    return false;
                // Если у любого въезда появился новый встречный, пересчитываем группу.
                std::vector<traffic::ReadyPassage> ready;
                has_ready_opposing(*graph, m, opposing, std::span(turn.route.nodes).subspan(owner.reached),
                                   now, &ready);
                if (turn.pair) {
                    // Сверяем обе заявки до конца шага. При новом участнике
                    // обычный планировщик заново рассмотрит всю группу.
                    const auto& pair = *turn.pair;
                    if (behind.size() != 1 || !pair.matches(requested_path(*graph, c, owner), ready))
                        return false;
                    has_ready_opposing(*graph, *behind.front()->mission, opposing,
                        std::span(pair.b.nodes).subspan(pair.b.reached), now, &ready);
                } else if (turn.peer)
                    has_ready_opposing(*graph, *first->mission, opposing,
                        std::span(turn.peer->nodes).subspan(turn.peer->reached), now, &ready);
                if (std::ranges::any_of(ready, [&](const auto& p) {
                    return p.path.key != owner.key && !std::ranges::contains(turn.participants, p.path.key);
                })) return false;
                if (turn.order) {
                    const auto stop = owner.nodes.back();
                    if (c.step_attempt != 1 || !passages->can_wait(m.map_id, graph->nodes[stop].id, m.robot_id) ||
                        !stop_admitted(m, *c.plan, c.step, stop, false, false) ||
                        !turn.order->precedes(requested_path(*graph, c, owner), ready) ||
                        ready.size() != turn.participants.size() ||
                        std::ranges::any_of(behind, [](const auto* p) { return p->step_attempt != 1; }) ||
                        std::ranges::any_of(ready, [&](const auto& p) { return p.rank.score > c.rank.score; }))
                        return false;
                }
                // Заявка, ревизия, маршрут и запись резерва относятся к одному победителю.
                const auto submit = [&](const auto& route, const auto& shared) {
                    const auto& winner = *first->mission;
                    const auto decision = traffic::grant_decision(traffic::GrantKind::Extension,
                        traffic::GrantClock::now(), first->rank.wait_ms, first->step_attempt, first->plan->grant_block.sample());
                    dpv1::ExtendMissionRequest request;
                    request.set_mission_id(winner.id);
                    request.set_move_node_id(std::format("s{}", first->step));
                    request.set_revision(first->plan->progress[first->step].revision() + 1);
                    request.set_released_nodes(static_cast<std::uint32_t>(route.nodes.size()));
                    if (!queue_extension(std::move(request), route, decision, shared)) return false;
                    update_held(*first);
                    detour_waits_.erase(winner.id);
                    // Только фактическая выдача встречному требует ожидания его State.
                    // После подтверждения шлюз заново сравнит прямой путь и объезд.
                    if (auto ack = Exit::opposing(turn, Exit::Clock::now(), c.plan->progress[c.step].revision(),
                            traffic_routes_.at(winner.robot_id), extensions_.at(winner.id),
                            first->step, first->step_attempt)) {
                        watch_state(winner.robot_id, ack->until);
                        confirmations.insert_or_assign(m.id, std::move(*ack));
                    }
                    spdlog::info("[traffic] group direct: {} to {} after {}", winner.id,
                                 graph->nodes[route.nodes.back()].id, turn.key);
                    return true;
                };
                const auto try_branch = [&] {
                    const auto group = groups.find(m.id);
                    if (group == groups.end()) return false;
                    const auto& [routes, index] = group->second;
                    const auto& paths = alternatives.results[index];
                    if (paths.pending || paths.paths.empty()) return false;
                    const auto started = traffic::GrantClock::now();
                    std::optional<Routes::Grant> grant;
                    if (!with_scene(*graph, planner->grant_window, m.robot_id, [&](const auto& scene) {
                        grant = routes.select(scene, paths, entries);
                        return grant.has_value();
                    })) return false;
                    const auto& path = paths.paths[grant->path];
                    const auto decision = traffic::grant_decision(traffic::GrantKind::Detour, started,
                        c.rank.wait_ms, c.step_attempt, c.plan->grant_block.sample());
                    // Только штатная постановка в журнал создаёт резерв для одного робота.
                    if (!queue_detour(m, *c.plan, c.step, *graph, owner, path, grant->count,
                                      decision, grant->shared)) return false;
                    update_held(c);
                    passages.reset();
                    detour_waits_.erase(m.id);
                    spdlog::info("[traffic] group route: {} option {} to {} after {}", m.id,
                        grant->path + 1, graph->nodes[path.nodes[grant->count]].id, turn.key);
                    return true;
                };
                if (turn.advance(*graph, occupants, held, observed, traffic::GrantClock::now(), submit, try_branch)
                    != Turn::Next::Hold) return false;
                watch_state(turn.leader, turn.until);
                behind.push_back(&c);
                for (const auto* p : behind) {
                    group_holds_.insert(p->mission->id);
                    postponed.insert(p->mission->id);
                    p->plan->base_wait.note("queue", turn.leader);
                    p->plan->grant_block.denied(traffic::GrantClock::now());
                }
                return true;
            };
            for (auto& [id, turn] : turns) {
                if (!turn.active) continue;
                const auto owner = std::ranges::find_if(ordered, [&](const auto& c) { return c.mission->id == id; });
                turn.active = owner != ordered.end() && follow_turn(*owner, turn);
                if (grants == kMaxGrantsPerTick) break;
            }
            if (grants == kMaxGrantsPerTick) {
                publish_waits();
                continue;
            }

            std::vector<BlockedGrant> blocked;
            std::vector<traffic::TrafficDependency> dependencies;
            // Ссылки на идентификаторы сохраняются только до конца этого прохода.
            std::map<std::string_view, const traffic::TrafficOccupant*> inventory;
            for (const auto& occupant : occupants) inventory.emplace(occupant.robot, &occupant);
            bool searched_transit_yield = false;
            const traffic::BranchGuard branches{turns, departure_orders, mission_stream_epoch_};
            // Сравниваем только обычные остановки. Порядок в ready уже учитывает
            // приоритет, время ожидания и момент назначения.
            traffic::LinkedTurns linked;
            const auto linked_at = grants;
            std::map<std::string, std::vector<traffic::LinkedReady>> ready_by_map;
            for (const auto& c : ordered) {
                const auto& m = *c.mission;
                const auto* graph = maps_.find(m.map_id);
                if (!graph || c.step_attempt != 1 || extensions_.contains(m.id) ||
                    confirmations.contains(m.id) || postponed.contains(m.id) ||
                    group_holds_.contains(m.id) || !healthy(m.robot_id) ||
                    !branches.allows(m, c.step, traffic_routes_.at(m.robot_id), c.plan->service_turn) ||
                    !confirmed_boundary(m, *c.plan, c.step, *graph)) continue;
                ready_by_map[m.map_id].push_back({m.robot_id, m.priority, c.rank.score});
            }
            for (const auto& [map, ready] : ready_by_map) {
                if (ready.size() < 2) continue;
                const auto& graph = *maps_.find(map);
                const auto* planner = maps_.timed_detour(map);
                if (!planner) continue;
                // Пустой идентификатор сохраняет защиту выездов обоих участников.
                with_scene(graph, planner->grant_window, {}, [&](const auto& scene) {
                    std::map<std::string, std::vector<std::uint32_t>> future;
                    for (const auto& [lane, c] : opposing) {
                        const auto& m = *c.mission;
                        if (m.map_id != map || !m.current_step || c.step != static_cast<std::size_t>(*m.current_step) + 1 ||
                            extensions_.contains(m.id) || future.contains(m.robot_id)) continue;
                        // Только подтверждённая заявка следующего шага. Это не резерв.
                        if (c.plan->traffic_version != graph.version || c.step >= c.plan->edges.size()) return false;
                        const auto& edges = c.plan->edges[c.step];
                        const auto n = std::min(edges.size(), traffic::GrantWindow::intersection_lookahead);
                        auto& next = future[m.robot_id];
                        for (std::size_t k = 0; k < n; ++k) {
                            const auto edge = graph.edge_index.find(edges[k]);
                            if (edge == graph.edge_index.end()) return false;
                            next.push_back(edge->second);
                        }
                    }
                    std::map<std::string, traffic::ProtectedRoute> plans;
                    std::vector<traffic::PassageRoute> routes;
                    for (const auto& [id, base] : traffic_routes_) {
                        if (base.map != map) continue;
                        const auto it = candidates.find(id);
                        if (it == candidates.end() || extensions_.contains(it->second->mission->id)) {
                            routes.push_back({base, base, future[id]});
                            continue;
                        }
                        const auto& c = *it->second;
                        const auto& state = c.plan->progress[c.step];
                        if (c.plan->traffic_version != graph.version || c.plan->status_instance != mission_stream_instance_ ||
                            base.nodes.size() != state.released_nodes() || base.reached != state.last_node_index())
                            return false;
                        auto& path = plans.emplace(id, requested_path(graph, c, base)).first->second;
                        path.terminal_parking = next_moving_step(*c.plan, c.step) == c.plan->routes.size();
                        routes.push_back({base, path});
                    }
                    linked.merge(traffic::linked_turns(scene, routes, ready));
                    return true;
                });
            }
            const auto select_pair = [&](const GrantCandidate& c, const Graph& graph,
                                         const traffic::ProtectedRoute& path, const traffic::GateResult& gate,
                                         const traffic::DetourTiming& timing) -> std::optional<Turn> {
                // Смена резерва разрешает новый расчёт только до прежнего срока.
                auto limit = Turn::Clock::time_point::max();
                const auto available = [&](const GrantCandidate& p, const auto& route) {
                    const auto& job = *p.mission;
                    if (job.transit_yield || !job.yield_from.empty() || p.step_attempt != 1 ||
                        postponed.contains(job.id) || confirmations.contains(job.id) ||
                        branches.in_group(route)) return false;
                    if (const auto it = turns.find(job.id); it != turns.end()) {
                        if (!it->second.pair || it->second.active) return false;
                        limit = std::min(limit, it->second.until);
                    }
                    if (const auto& prior = p.plan->detour_review;
                        prior && prior->route == route.key && prior->reached == route.reached)
                        limit = std::min(limit, prior->until);
                    return timing.tick < limit;
                };
                if (!available(c, path)) return {};
                std::vector<traffic::ReadyPassage> peers;
                has_ready_opposing(graph, *c.mission, opposing,
                    std::span(path.nodes).subspan(path.reached), now, &peers);
                if (peers.size() != 1) return {}; // Группу из трёх оставляем общему планировщику.
                const auto& peer = peers.front();
                index_candidates();
                const auto it = candidates.find(peer.path.robot);
                if (it == candidates.end() || !available(*it->second, peer.path)) return {};
                const auto wait = detour_waits_.find(it->second->mission->id);
                std::optional<Turn> turn;
                if (!with_scene(graph, timing.planner.grant_window, path.robot, [&](const auto& scene) {
                    turn = traffic::opposing_turn(scene, {path, c.rank,
                        c.plan->grant_wait.credit(c.mission->priority)}, peer, gate, timing,
                        wait == detour_waits_.end() ? nullptr : &wait->second);
                    return turn.has_value();
                })) return {};
                turn->epoch = mission_stream_epoch_;
                turn->until = std::min(turn->until, limit);
                return turn;
            };
            for (std::size_t candidate_index = 0; candidate_index < ordered.size(); ++candidate_index) {
                const auto& candidate = ordered[candidate_index];
                auto* mission = candidate.mission;
                if (postponed.contains(mission->id)) continue;
                auto& plan = *candidate.plan;
                const auto step = candidate.step;
                if (extensions_.contains(mission->id)) continue;
                const auto& progress = plan.progress[step];

                plan.base_wait.note("unresolved");
                const auto planning_started = traffic::GrantClock::now();
                const auto* graph = maps_.find(mission->map_id);
                const auto* timed = maps_.timed_detour(mission->map_id);
                if (!graph || !timed) continue;

                const auto& current = traffic_routes_.at(mission->robot_id);
                traffic::Time remaining = 0;
                bool needs_uncontested_path = false;
                if (current.reached < current.edges.size()) {
                    const auto remaining_edges = std::span(current.edges).subspan(current.reached);
                    const bool requested = progress.base_requested();
                    remaining = traffic::kForever;
                    if (!requested) {
                        // Сохраняем обычную проверку продления в конце разрешённого участка.
                        const auto motion = detour_observation(*graph, current, timed->forecast, now).progress;
                        if (motion) remaining = timed->grant_window.remaining_time(remaining_edges, *motion);
                    }
                    if (remaining > traffic::GrantWindow::renew_before) {
                        const auto state_remaining = timed->grant_window.state_renewal_time(remaining_edges, requested);
                        if (!state_remaining) continue;

                        const auto* robot = traffic_availability_->live_status(mission->robot_id, mission_stream_instance_);
                        if (!robot || !robot->driving() || progress.waiting_for_release() ||
                            plan.status_instance != mission_stream_instance_ ||
                            progress.last_node_index() != current.reached ||
                            progress.released_nodes() != current.nodes.size() ||
                            !recovery_assessment::matches_move(*robot, mission->id, step, progress)) continue;

                        remaining = *state_remaining;
                        needs_uncontested_path = !requested;
                    }
                }

                const auto old_size = current.nodes.size();
                auto wanted = requested_path(*graph, candidate, current);
                const auto advice = linked.find(mission->robot_id);
                const auto* turn = grants == linked_at && advice != linked.end() &&
                    advice->second.fits(wanted) ? &advice->second : nullptr;

                const bool at_boundary = at_tail_boundary(*mission, plan, step, *graph);
                const auto& actions = mission->steps.at(step).actions;
                const bool stage_first_base = current.edges.empty(); // Add защитил старт.
                if (mission->transit_yield && stage_first_base) {
                    if (!transit_yield_current(*mission)) {
                        asio::co_spawn(io_context_, cancel_stale_transit_yield(mission->id), log_failure);
                        continue;
                    }
                    if (!at_boundary || !ready_to_cross(*mission, plan, step, *graph, current)) continue;
                    const auto grant = traffic::transit_departure_grant(*graph, timed->grant_window,
                        occupants, held, wanted);
                    if (!grant.granted || !stop_admitted(*mission, plan, step, wanted.nodes.back(), true)) continue;

                    // Ставим проезд до стоянки в обычную очередь перекрёстков.
                    // Ожидающий робот получит продолжение по принятому State.
                    bids.push_back(traffic::junction_bid(timed->grant_window, mission->map_id,
                        {wanted.nodes, wanted.edges, remaining}, candidate.rank, true));
                    const auto decision = traffic::grant_decision(traffic::GrantKind::Extension,
                        planning_started, candidate.rank.wait_ms, candidate.step_attempt, plan.grant_block.sample());
                    pending.push_back({&candidate, std::move(wanted), {}, decision,
                        false, {}, {}, 0, false, {}, {}, grants});
                    continue;
                }
                // Для обычной выдачи достаточно принятого State на старте шага.
                const bool allow_following_approach = stage_first_base &&
                    (at_boundary || confirmed_boundary(*mission, plan, step, *graph));
                const bool recheck_departure = step == 0 && stage_first_base && candidate.step_attempt == 1 &&
                    !actions.empty() && can_replan_actions(actions);
                // Сначала обычный state с подтверждением order в стартовой точке.
                if (recheck_departure && !at_boundary) continue;
                // На старте тоже может остаться объезд, выбранный при назначении.
                // Меняем только horizon после подтверждения остановки и освобождения.
                bool recheck_clear_tail = recheck_departure ||
                    (at_boundary && (!stage_first_base || step == 0) && plan.traffic_detours[step]);
                // Только у выезда после первого шага на месте есть временная точка.
                const bool local_departure = step == 1 && plan.routes.front().size() == 1 &&
                    work_point::move_only(*mission);
                bool recheck_cyclic_approach = recheck_clear_tail && local_departure;

                capture.begin(mission->id, *graph, maps_.default_speed(), [&](json& f) {
                    f = {{"mission", mission->id}, {"step", step}, {"attempt", candidate.step_attempt},
                         {"revision", progress.revision()}, {"at_ms", now}, {"remaining", remaining},
                         {"rank", candidate.rank.score}, {"wait_ms", candidate.rank.wait_ms},
                         {"passed_robots", plan.grant_wait.credit(mission->priority).passed},
                         {"base_request", progress.base_requested()},
                         {"allow_following_approach", allow_following_approach}, {"wanted", wanted}, {"held", held},
                         {"occupants", occupants}, {"can_wait", json::object()}, {"observations", json::object()}};
                    // Отмечаем возврат только в кадре диагностики. Выданная base не меняется.
                    if (const auto via = traffic::replay::confirmed_return_via(current))
                        f["confirmed_return_via"] = graph->nodes.at(*via).id;
                    if (turn)
                        f["linked_turn"] = {{"peer", turn->peer}, {"entry", graph->nodes[turn->entry].id},
                            {"choice", turn->approach ? "approach" : turn->moves() ? "first" : "yield"},
                            {"limit", graph->nodes[turn->limit.nodes.back()].id}};
                });
                const auto can_wait = [&](std::uint32_t node) {
                    if (!passages) passages.emplace(traffic_passages(active));
                    const bool ok = passages->can_wait(mission->map_id, graph->nodes[node].id, mission->robot_id);
                    capture.observe([&](json& f) { f["can_wait"][std::to_string(node)] = ok; });
                    return ok;
                };
                // Пока подтверждается новый заказ, частичный подъезд может увести за развилку.
                // Ждём только там, где после подтверждения сможем проверить замену хвоста.
                const bool wait_for_step_confirmation =
                    step > 0 && progress.released_nodes() == 1 && !at_boundary &&
                    can_replan_actions(actions) &&
                    step < plan.step_attempts.size() && plan.step_attempts[step] == 1;
                auto* detour_router = at_boundary ? maps_.router(mission->map_id) : nullptr;
                const auto decision_tick = std::chrono::steady_clock::now();
                if (auto it = confirmations.find(mission->id); it != confirmations.end()) {
                    const auto& saved = it->second;
                    const auto peer = traffic_routes_.find(saved.robot);
                    const auto check = [&] {
                        const auto* other = missions_.find(saved.mission);
                        const auto found = plans_.find(saved.mission);
                        const auto* state = traffic_availability_->live_status(saved.robot, mission_stream_instance_);
                        if (!at_boundary || !other || other->state != "RUNNING" || other->robot_id != saved.robot ||
                            other->current_step != static_cast<int>(saved.step) || peer == traffic_routes_.end() ||
                            found == plans_.end() || found->second.status_instance != mission_stream_instance_ ||
                            saved.step >= found->second.progress.size() || !state || !state->localized() ||
                            !state->has_pose() || state->pose().map_id() != graph->map_id ||
                            (!saved.extended_from && !can_wait(current.nodes.back()))) return Exit::Result::Replan;
                        const auto sample = millis(state->last_state_at());
                        if (!sample || *sample > now || now - *sample > traffic::DetourTiming::state_interval)
                            return Exit::Result::Replan;
                        const auto command = extensions_.find(saved.mission);
                        return saved.check(decision_tick, current, progress.revision(), mission_stream_epoch_,
                            peer->second, found->second.boundary_position(saved.step).attempt,
                            found->second.progress[saved.step],
                            command == extensions_.end() ? nullptr : &command->second, *state);
                    };
                    auto result = check();
                    if (result == Exit::Result::Pending &&
                        !traffic::clear_after_exit(*graph, occupants, held, wanted, peer->second))
                        result = Exit::Result::Replan;
                    if (saved.extended_from) {
                        // Сосед уже стоит в очереди. Не создаём ему новую остановку
                        // и не продлеваем срок, даже если изменился вариант объезда.
                        const auto prior = detour_waits_.find(mission->id);
                        result = prior == detour_waits_.end() ? Exit::Result::Replan
                            : saved.continue_wait(prior->second, result);
                    }
                    if (result == Exit::Result::Pending) {
                        // Сосед получил резерв. Не запускаем замену хвоста до State.
                        plan.base_wait.note("peer_state", saved.robot);
                        watch_state(saved.robot, saved.until);
                        plan.grant_block.denied(traffic::GrantClock::now());
                        continue;
                    }
                    // При выдаче встречному оставляем всю очередь и исходный срок.
                    // Саму смену владельца проверит шлюз по его State и реальной base.
                    if (!saved.queued_exit && !saved.extended_from &&
                        (result == Exit::Result::Confirmed || result == Exit::Result::Expired))
                        detour_waits_.insert_or_assign(mission->id, saved.handoff(peer->second, result));
                    spdlog::info("[traffic] exit before detour: {} for {} revision {} {}",
                        saved.mission, mission->id, saved.exit_revision,
                        result == Exit::Result::Confirmed ? "confirmed" :
                        result == Exit::Result::Expired ? "expired" : "replan");
                    confirmations.erase(it);
                }
                const auto waiting = detour_waits_.find(mission->id);
                // Для продления на ходу также можем подтвердить выезд соседа по его base.
                traffic::DetourTiming timing{
                    *timed,
                    [&, timed](const traffic::ProtectedRoute& peer) {
                        const auto& review = plan.detour_review;
                        const auto o = detour_observation(*graph, peer, timed->forecast, now,
                            traffic::DetourTiming::limits.max_sample_age,
                            review && decision_tick < review->until ? &*review : nullptr);
                        capture.observe([&](json& f) { f["observations"][peer.robot] = traffic::replay::observation(o); });
                        return o;
                    },
                    decision_tick,
                    waiting == detour_waits_.end() ? nullptr : &waiting->second,
                    [&](std::span<const std::uint32_t> path) {
                        const bool queued = has_ready_opposing(*graph, *mission, opposing, path, now);
                        capture.observe([&](json& f) {
                            f["ready_opposing"].push_back({{"path", std::vector(path.begin(), path.end())},
                                                           {"queued", queued}});
                        });
                        return queued;
                    },
                    at_boundary && !transit_moves.empty()
                        ? transit_clearance(candidate, *graph, current, transit_moves, now_ms(), decision_tick)
                        : std::nullopt,
                    [&]() -> std::optional<traffic::OpposingQueue> {
                        // Сверяем встречные заявки в том числе между сообщениями State.
                        const auto stop = current.nodes.back();
                        if (!can_wait(stop) || !stop_admitted(*mission, plan, step, stop, false, false)) return {};
                        std::vector<traffic::ReadyPassage> peers;
                        has_ready_opposing(*graph, *mission, opposing,
                            std::span(wanted.nodes).subspan(current.reached), now, &peers);
                        capture.observe([&](json& f) {
                            // [] — проверили остановку, все встречные уже получили base.
                            f["queue_paths"] = json::array();
                            for (const auto& peer : peers) f["queue_paths"].push_back(peer.path);
                        });
                        return traffic::opposing_clearance(timed->grant_window, wanted, peers);
                    }};
                // На ходу роутер нужен только для сравнения ветвей. Саму замену
                // разрешает прежний detour_router после проверки State на границе.
                if (!stage_first_base && plan.traffic_detours[step] && !mission->transit_yield &&
                    candidate.step_attempt == 1 && can_replan_actions(actions)) {
                    if (auto* router = maps_.router(mission->map_id)) {
                        timing.fork.emplace(*router, [&](std::uint32_t node, bool final) {
                            const bool ok = stop_admitted(*mission, plan, step, node, final, false);
                            capture.observe([&](json& f) { f["fork_stops"][std::to_string(node)] = ok; });
                            return ok;
                        }, [&](auto from, auto p, auto x) {
                            // can_wait уже построил снимок заявок этого цикла.
                            const bool ok = passages && passages->followers_to_fork(mission->map_id,
                                mission->robot_id, graph->nodes[from].id, graph->nodes[p].id, graph->nodes[x].id);
                            capture.observe([&](json& f) { f["fork_followers"] = ok; });
                            return ok;
                        });
                    }
                }
                // Сравниваем ветки только перед ближайшей развилкой.
                if (at_boundary && !plan.detour_review && old_size < wanted.nodes.size() &&
                    timed->grant_window.is_junction(wanted.nodes[old_size]) &&
                    branches.allows(*mission, step, wanted, plan.service_turn)) {
                    timing.branch.emplace(candidate.rank.wait_ms, [&](std::uint32_t node) {
                        const bool ok = stop_admitted(*mission, plan, step, node, false, false);
                        capture.observe([&](json& f) { f["branch_stops"][std::to_string(node)] = ok; });
                        return ok;
                    });
                    capture.observe([](json& f) { f["compare_branches"] = true; });
                }
                const auto same_direction = [&](std::span<const std::uint32_t> path, std::size_t i) {
                    if (!i || i + 1 >= path.size()) return false;
                    const bool ok = follow_stop(candidate, *graph, path[i - 1], path[i], path[i + 1]);
                    capture.observe([&](json& f) {
                        f["following_stops"][std::format("{}/{}/{}", path[i - 1], path[i], path[i + 1])] = ok;
                    });
                    return ok;
                };
                auto grants_when_checked = grants;
                const auto check_route = [&] {
                    return traffic_gate_.plan_extension(
                        *graph, occupants, held, wanted, can_wait, detour_router,
                        &timing, wait_for_step_confirmation, &timed->grant_window, stage_first_base,
                        [&](auto i) { return same_direction(wanted.nodes, i); },
                        recheck_clear_tail, allow_following_approach, recheck_cyclic_approach);
                };
                const auto choose_group = [&](const routing::Route* detour = nullptr, std::size_t clear = 0) {
                    if (!passages) passages.emplace(traffic_passages(active));
                    return opposing_group(*graph, *timed, candidate, opposing, *passages, occupants, held, now,
                                          {departure_orders, traffic_routes_, mission_stream_epoch_}, detour, clear);
                };
                const auto choose_detour_group = [&](const traffic::GateResult& choice) -> std::optional<GroupPassage> {
                    if (!choice.detour || !choice.granted || choice.released_nodes <= old_size) return std::nullopt;
                    const auto& path = *choice.detour;
                    const auto clear = choice.released_nodes - old_size;
                    // Смотрим и ребро за пределом свободного префикса. Конец
                    // выдачи не должен стать упором для встречного робота.
                    const auto count = std::min({path.edges.size(), clear + 1,
                                                 traffic::GrantWindow::intersection_lookahead});
                    for (std::size_t i = 0; i < count; ++i) {
                        const auto lane = opposing_lane(opposing, graph->map_id, graph->nodes[path.nodes[i]].id,
                                                       graph->nodes[path.nodes[i + 1]].id, mission->robot_id);
                        if (!lane.shared) continue;
                        if (auto group = choose_group(&path, clear)) return group;
                        // Пока нет первого с проверенным выходом, можно двигаться
                        // лишь до точки перед встречным участком.
                        GroupPassage approach{false, i == 0 ? 0 : i - 1, {}};
                        // На том же ребре может быть несколько заявок. Будущий
                        // шаг сам по себе не повод откладывать разворот.
                        const auto [begin, end] = opposing.equal_range({graph->map_id,
                            graph->nodes[path.nodes[i + 1]].id, graph->nodes[path.nodes[i]].id});
                        if (std::any_of(begin, end, [&](const auto& pair) {
                            const auto& c = pair.second;
                            return c.mission->robot_id != mission->robot_id &&
                                c.mission->current_step == static_cast<int>(c.step);
                        })) approach.contested_edge = i;
                        return approach;
                    }
                    return std::nullopt;
                };
                // После новой выдачи в этом проходе исходный снимок уже устарел.
                const bool stable_boundary = !grants && at_boundary && progress.waiting_for_release() &&
                    !stage_first_base && !timing.transit_clearance && !mission->transit_yield &&
                    mission->yield_from.empty() && !plan.detour_review;
                const auto evidence = [&](const traffic::ProtectedRoute& lead)
                        -> std::optional<traffic::WaitContinuity::Evidence> {
                    const auto self = healthy_state(mission->robot_id);
                    const auto peer = healthy_state(lead.robot);
                    if (!self || !peer) return {};
                    const auto motion = timing.observe(lead);
                    if (!motion.moving_order || !motion.confirmed_exit_edges) return {};
                    const traffic::WaitContinuity::Evidence sample{
                        *self, *peer, progress.revision(), candidate.step_attempt, *motion.moving_order,
                        motion.confirmed_exit_edges, progress.base_requested(), candidate.rank.score};
                    capture.observe([&](json& f) {
                        f["wait_states"] = {sample.self_state_ms, sample.leader_state_ms};
                    });
                    return sample;
                };
                const auto kept = stable_boundary ? continuity.repeat(wanted, timing, evidence) : std::nullopt;
                // Не используем value_or(check_route()) — он выполнит поиск даже при совпадении.
                auto allowed = kept ? *kept : check_route();
                // Отказ из-за дальнего резерва не даёт места в очереди.
                if (at_boundary && progress.waiting_for_release() && !allowed.granted &&
                    !allowed.blocking_robot.empty()) {
                    const auto it = traffic_routes_.find(allowed.blocking_robot);
                    if (it != traffic_routes_.end() && healthy(it->first))
                        plan.grant_wait.observe_blocker(wanted, it->second);
                }
                if (kept) capture.observe([](json& f) { f["wait_reused"] = true; });
                else if (stable_boundary && allowed.wait)
                    continuity.remember(wanted, allowed, held, occupants, evidence);
                auto detour_group = choose_detour_group(allowed);
                if (allowed.shorter_tail && !stage_first_base &&
                    (!detour_group || (!detour_group->first && !detour_group->peer))) {
                    // Свободный короткий путь должен дать допустимый участок
                    // движения. Иначе на этом же снимке проверяем прежний хвост.
                    const auto& route = *allowed.detour;
                    const auto& window = timed->grant_window;
                    const auto clear = allowed.released_nodes - old_size;
                    const auto opposing_edge = [&](std::size_t i) {
                        return opposing_lane(opposing, graph->map_id, graph->nodes[route.nodes[i]].id,
                                             graph->nodes[route.nodes[i + 1]].id, mission->robot_id).shared;
                    };
                    const auto can_stop = [&](std::size_t i) {
                        return (!detour_group || i <= detour_group->edge_limit) &&
                               traffic::GrantWindow::opposing_stop_allowed(i, route.edges.size(), false, opposing_edge) &&
                               stop_admitted(*mission, plan, step, route.nodes[i], i + 1 == route.nodes.size(), false);
                    };
                    const auto safe_stop = [&](std::size_t i) {
                        return (i + 1 == route.nodes.size() || can_wait(route.nodes[i])) && can_stop(i);
                    };
                    const auto end = window.junction_end(std::span(current.nodes).subspan(current.reached),
                                                        route.nodes, clear, true, safe_stop);
                    const auto grant = end ? *end : window.limit(std::span(route.nodes).first(clear + 1),
                        std::span(route.edges).first(clear), remaining, can_wait, can_stop);
                    if (!grant) {
                        // Если выход с новой ветки закрыт очередью или стоянкой,
                        // перепроверяем исходный подъезд без повторного выбора той же ветки.
                        if (allowed.free_nodes) detour_router = nullptr;
                        recheck_clear_tail = false;
                        recheck_cyclic_approach = false;
                        timing.fork.reset();
                        timing.branch.reset();
                        capture.observe([](json& f) { f.erase("compare_branches"); });
                        allowed = check_route();
                        detour_group = choose_detour_group(allowed);
                    }
                }

                const auto unreleased = std::span(plan.routes[step]).subspan(old_size - 1);
                std::optional<GroupPassage> entry_group;
                if (!allowed.granted && !allowed.detour && !allowed.wait &&
                    !wait_for_step_confirmation && progress.waiting_for_release() &&
                    at_opposing_entry(opposing, *mission, unreleased) &&
                    ready_to_cross(*mission, plan, step, *graph, current)) {
                    // Дальний блокер может скрыть доступный выезд за общей полосой.
                    // При ближайшем выходе проверяем только выбранный префикс.
                    const auto group = choose_group();
                    if (group && group->first && (group->shared.any() || allowed.first_approach)) {
                        auto route = wanted;
                        if (group->shared.any()) {
                            route.nodes.resize(old_size + group->edge_limit);
                            route.edges.resize(route.nodes.size() - 1);
                        }
                        const auto physical = traffic_gate_.check(*graph, occupants, held, route);
                        if (physical.granted) {
                            entry_group = group;
                            allowed = physical;
                        }
                    }
                }
                capture.observe([&](json& f) {
                    f["stage_first_base"] = stage_first_base;
                    f["recheck_departure"] = recheck_departure;
                    f["recheck_clear_tail"] = recheck_clear_tail;
                    if (timing.fork) f["check_fork"] = true;
                    if (recheck_cyclic_approach) f["recheck_cyclic_approach"] = true;
                    f["stage_junction"] = true;
                    if (entry_group) {
                        if (entry_group->shared.any()) f["group_checked_prefix"] = entry_group->edge_limit;
                        else f["opposing_entry"] = true;
                    }
                    f["router"] = detour_router != nullptr;
                    f["confirm"] = wait_for_step_confirmation;
                    // Снять прежний дедлайн до замены записи в detour_waits_.
                    f["prior_wait"] = traffic::replay::wait_record(timing.waiting, timing.tick);
                    if (const auto& clearance = timing.transit_clearance) {
                        const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(clearance->until - timing.tick);
                        f["transit_clearance"] = {{"base", clearance->base}, {"left_ms", left.count()}};
                        if (clearance->awaiting_arrival) f["transit_clearance"]["awaiting_arrival"] = true;
                        if (clearance->start_until) {
                            const auto start_left = std::chrono::ceil<std::chrono::milliseconds>(*clearance->start_until - timing.tick);
                            f["transit_clearance"]["start_left_ms"] = start_left.count();
                        }
                    }
                    f["gate"] = traffic::replay::gate_record(allowed, timing.tick);
                });
                if (allowed.wait) {
                    if (const auto& review = allowed.wait->review; review && review->until > decision_tick) {
                        watch_state(allowed.wait->blocker, review->until);
                    } else if (allowed.wait->confirmed_exit && allowed.wait->blocker_order &&
                               allowed.wait->until > decision_tick) {
                        // На последнем ребре остановка и итоговый State
                        // могут прийти между двумя проходами планировщика.
                        const auto peer = traffic_routes_.find(allowed.wait->blocker);
                        if (peer != traffic_routes_.end() && peer->second.key == allowed.wait->blocker_key &&
                            peer->second.reached + 2 == peer->second.nodes.size())
                            watch_state(allowed.wait->blocker, allowed.wait->until);
                    }
                    if (timing.transit_clearance && allowed.wait->blocker_key == timing.transit_clearance->base)
                        detour_waits_.erase(mission->id);
                    else
                        detour_waits_.insert_or_assign(mission->id, *allowed.wait);
                }

                const traffic::JointBoundary here{current.key, current.version, progress.revision()};
                // После подтверждения бокового выезда повторно проверяем подъезд.
                // Если прямой путь уже свободен, оставляем обычную выдачу.
                if (auto it = previous.find(mission->id); it != previous.end() && at_boundary &&
                    !allowed.wait && (!allowed.granted || allowed.detour)) {
                    auto& hint = it->second;
                    auto& [path, count] = hint.approach;
                    const auto* other = missions_.find(hint.peer);
                    if (other && other->state == "RUNNING" && other->current_step &&
                        !extensions_.contains(hint.peer) && plans_.contains(hint.peer) &&
                        traffic_routes_.contains(other->robot_id) && *other->current_step >= 0 &&
                        static_cast<std::size_t>(*other->current_step) < plans_.at(hint.peer).progress.size() &&
                        hint.matches(here, mission_stream_epoch_, traffic_routes_.at(other->robot_id),
                            plans_.at(hint.peer).progress.at(*other->current_step).confirmed_revision()) &&
                        path.nodes.back() == wanted.nodes.back() &&
                        (!allowed.detour || path.seconds <= allowed.detour->seconds) &&
                        traffic_gate_.detour_approach_clear(*graph, occupants, held, current, path, count, can_wait)) {
                        allowed = {.granted = true, .released_nodes = old_size + count, .detour = std::move(path)};
                        detour_group = choose_detour_group(allowed);
                        capture.observe([&](json& f) {
                            f["joint_approach"] = {{"nodes", allowed.detour->nodes}, {"edges", allowed.detour->edges},
                                                   {"released", count}};
                        });
                    }
                }
                // После State нового шага проверяем выезд ещё раз. Обычная выдача
                // и согласованное ожидание сохраняют приоритет.
                if (stage_first_base && detour_router && !allowed.granted && !allowed.wait &&
                    !allowed.detour && plan.service_turn && plan.service_turn->key == wanted.key) {
                    const auto protection = departure_protection(*graph, active, mission->robot_id);
                    const auto parked = terminal_stops(*graph, occupants);
                    const traffic::ServiceDepartureLimits limits{timed->grant_window, parked, protection.exits,
                        [&](auto node) { return !std::ranges::contains(protection.goals, node) && can_wait(node); }};
                    if (auto turn = traffic::service_turn(*graph, *detour_router, wanted, occupants,
                                                         held, limits, &*plan.service_turn)) {
                        const auto count = turn->released_edges;
                        allowed = {.granted = true, .reason = "checked departure from shared point",
                                   .released_nodes = old_size + count, .detour = std::move(turn->route)};
                        // Встречная очередь и проверка перед записью команды остаются общими.
                        detour_group = choose_detour_group(allowed);
                        capture.observe([&](json& f) {
                            f["service_turn"] = {{"edges", allowed.detour->edges}, {"released", count}};
                        });
                    }
                }
                const auto wait_for_yield = [&](std::optional<std::size_t> edges = {}) {
                    if (!at_boundary || !traffic::TransitYield::should_check(allowed, old_size, edges)) return false;
                    // При нулевой выдаче проверяем владельца до обхода всего парка.
                    if (edges && traffic_routes_.contains(allowed.blocking_robot)) return false;
                    if (!try_transit_yield(candidate, *graph, active, occupants, held, wanted, allowed,
                                           now, searched_transit_yield)) return false;
                    plan.base_wait.note("peer_state", allowed.blocking_robot);
                    traffic_wait_reason_[mission->id] = "waiting for confirmed transit clearance";
                    capture.observe([](json& f) { f["wait_for_transit_yield"] = true; });
                    return true;
                };
                if (wait_for_yield()) {
                    capture.finish(*graph, wanted.nodes, opposing, mission->robot_id);
                    continue;
                }

                if (!allowed.granted && detour_router && !stage_first_base && !plan.traffic_detours[step] &&
                    !mission->transit_yield && ready_to_cross(*mission, plan, step, *graph, current)) {
                    // При занятой цели проверяем боковой выход с ближайшего
                    // перекрёстка. Дальнейший путь передаётся как horizon.
                    const auto& window = timed->grant_window;
                    auto approach = traffic::side_exit_approach(*graph, *detour_router, window, occupants, held,
                        wanted, allowed, [&](auto node) {
                            return can_wait(node) && stop_admitted(*mission, plan, step, node, false, false);
                        });
                    if (approach) {
                        auto& path = approach->route;
                        const auto edges = approach->released_edges;
                        auto route = current;
                        route.nodes.insert(route.nodes.end(), path.nodes.begin() + 1, path.nodes.begin() + edges + 1);
                        route.edges.insert(route.edges.end(), path.edges.begin(), path.edges.begin() + edges);
                        bids.push_back(traffic::junction_bid(window, mission->map_id,
                            {std::span(path.nodes).first(edges + 1), std::span(path.edges).first(edges), 0},
                            candidate.rank, true));
                        capture.observe([&](json& f) {
                            f["side_exit"] = {{"nodes", path.nodes}, {"released_edges", edges}};
                        });
                        capture.finish(*graph, std::span(wanted.nodes).subspan(old_size - 1),
                                       opposing, mission->robot_id);
                        const auto decision = traffic::grant_decision(traffic::GrantKind::Detour, planning_started,
                            candidate.rank.wait_ms, candidate.step_attempt, plan.grant_block.sample());
                        pending.push_back({.candidate = &candidate, .route = std::move(route),
                            .detour = std::move(path), .decision = decision,
                            .grants_when_checked = grants, .side_exit = true});
                        continue;
                    }
                }

                // Сосед подтвердил путь через Y. До X свободно ровно одно ребро.
                // Участок X → Y остаётся в horizon до следующей проверки.
                if (at_boundary && progress.waiting_for_release() && !entry_group &&
                    !wait_for_step_confirmation && !mission->transit_yield && mission->yield_from.empty() &&
                    allowed.free_nodes == old_size + 1 && !allowed.detour && !allowed.wait &&
                    // При выезде со старта сохраняем порядок встречного проезда.
                    (!stage_first_base || !at_opposing_entry(opposing, *mission, unreleased)) &&
                    ready_to_cross(*mission, plan, step, *graph, current)) {
                    if (!passages) passages.emplace(traffic_passages(active));
                    const auto& window = timed->grant_window;
                    auto next = traffic::junction_approach(*graph, window, *passages, occupants, held,
                        wanted, allowed, timing, [&](auto node) {
                            return stop_admitted(*mission, plan, step, node, false, false);
                        });
                    if (next) {
                        bids.push_back(traffic::junction_bid(window, mission->map_id,
                            {std::span(next->nodes).last(2), std::span(next->edges).last(1), 0},
                            candidate.rank, true));
                        capture.observe([&](json& f) { f["junction_approach"] = next->nodes.back(); });
                        capture.finish(*graph, std::span(wanted.nodes).subspan(old_size - 1),
                                       opposing, mission->robot_id);
                        const auto decision = traffic::grant_decision(traffic::GrantKind::Extension,
                            planning_started, candidate.rank.wait_ms, candidate.step_attempt, plan.grant_block.sample());
                        pending.push_back({.candidate = &candidate, .route = std::move(*next), .decision = decision,
                            .before_conflict = 1, .grants_when_checked = grants, .approach_to = wanted.nodes[old_size + 1]});
                        continue;
                    }
                }

                if (allowed.reason.empty()) {
                    traffic_wait_reason_.erase(mission->id);
                } else {
                    auto& last = traffic_wait_reason_[mission->id];
                    if (last != allowed.reason) {
                        spdlog::info("[traffic] mission {}: {}", mission->id, allowed.reason);
                        last = allowed.reason;
                    }
                }

                if (!allowed.granted || allowed.released_nodes <= old_size) {
                    if (allowed.free_nodes > old_size && progress.released_nodes() == old_size &&
                        progress.last_node_index() + 1 == old_size &&
                        progress.waiting_for_release() && plan.status_instance == mission_stream_instance_ &&
                        following.size() < kMaxGrantsPerTick) {
                        const auto* robot = traffic_availability_->live_status(mission->robot_id, mission_stream_instance_);
                        if (robot && stopped_on_node(*robot, *graph, progress.last_node_id()) &&
                            recovery_assessment::matches_move(*robot, mission->id, step, progress)) {
                            const auto edges = traffic_gate_.following_approach(
                                allowed, wanted, current, held, timed->grant_window, [&](std::size_t i) {
                                    return follow_stop(candidate, *graph, wanted.nodes[i - 1],
                                                       wanted.nodes[i], wanted.nodes[i + 1]);
                                });
                            if (edges) {
                                const auto released = old_size + edges;
                                auto approach = wanted;
                                approach.nodes.resize(released);
                                approach.edges.resize(released - 1);
                                const auto decision = traffic::grant_decision(traffic::GrantKind::Extension,
                                    planning_started, candidate.rank.wait_ms, candidate.step_attempt,
                                    plan.grant_block.sample());
                                following.push_back({&candidate, std::move(approach), old_size - 1,
                                                     wanted.nodes[released], decision});
                                capture.observe([&](json& f) {
                                    f["following"] = {{"stop", graph->nodes[wanted.nodes[released - 1]].id},
                                                      {"leader", allowed.blocking_robot}};
                                });
                            }
                        }
                    }
                    capture.finish(*graph, std::span(wanted.nodes).subspan(old_size - 1), opposing, mission->robot_id);
                    if (progress.waiting_for_release() && current.reached + 1 == old_size &&
                        plan.status_instance == mission_stream_instance_) {
                        const auto owner = inventory.find(allowed.blocking_robot);
                        plan.base_wait.denied(allowed, *graph, wanted, owner == inventory.end() ? nullptr : owner->second);
                        if (owner != inventory.end()) {
                            plan.grant_block.denied(traffic::GrantClock::now());
                            blocked.push_back({candidate, wanted.nodes.back(), allowed.reason, at_boundary});
                            dependencies.push_back({mission->robot_id, owner->first});
                        }
                    }
                    continue;
                }

                // Сохраняем результат выбора пути из 3б и 3в, но оформляем
                // разрешение только на ближайшую часть найденного свободного пути.
                const auto& detour = allowed.detour;
                const auto direct_nodes = std::span<const std::uint32_t>(wanted.nodes).subspan(old_size - 1);
                const auto direct_edges = std::span<const std::uint32_t>(wanted.edges).subspan(old_size - 1);
                auto next_nodes = detour ? std::span<const std::uint32_t>(detour->nodes) : direct_nodes;
                auto next_edges = detour ? std::span<const std::uint32_t>(detour->edges) : direct_edges;
                const auto& window = timed->grant_window;
                // Сравниваем очередность до замены horizon. follow_turn
                // сохраняет ожидание обоих роботов до подтверждённого выезда.
                if (detour && allowed.bypassed_node && at_boundary && !detour_group) {
                    auto turn = select_pair(candidate, *graph, wanted, allowed, timing);
                    if (turn && follow_turn(candidate, *turn)) {
                        const auto& pair = *turn->pair;
                        const auto first = pair.review_only() ? std::string{} : turn->first().key;
                        capture.observe([&](json& f) {
                            f["opposing_turn"] = {{"owner", turn->key}, {"leave", turn->leave},
                                {"peer", pair.b.key}, {"first", first},
                                {"left_ms", std::chrono::ceil<std::chrono::milliseconds>(turn->until - decision_tick).count()}};
                        });
                        spdlog::info("[traffic] opposing wait: {} and {} after {} at {}, first {}",
                            wanted.key, pair.b.key, turn->key, graph->nodes[turn->exit_node].id,
                            first.empty() ? "recheck" : first);
                        turns.insert_or_assign(mission->id, std::move(*turn));
                        capture.finish(*graph, next_nodes, opposing, mission->robot_id);
                        continue;
                    }
                }
                const bool ordinary_entry = entry_group.has_value() || window.is_junction(next_nodes[1]);
                auto group = detour ? std::move(detour_group) : entry_group;
                if (!group && !allowed.first_approach && !detour && (!needs_uncontested_path || ordinary_entry))
                    group = choose_group();
                bool group_exit = group && group->first && group->shared.any();
                bool at_entry = ordinary_entry || group_exit;
                // За X может быть несколько точек до следующего перекрёстка.
                // Проверяем их до первого физически занятого ресурса.
                const auto free_nodes = at_entry && !detour ? allowed.free_nodes : 0;
                auto clear = std::max(allowed.released_nodes, free_nodes) - old_size;
                const auto opposite = [&](std::size_t edge) {
                    return opposing_lane(opposing, graph->map_id, graph->nodes[next_nodes[edge]].id,
                                         graph->nodes[next_nodes[edge + 1]].id, mission->robot_id);
                };
                const auto distant_opponent = [&]() -> const GrantCandidate* {
                    // Сравниваем только полный проезд до цели от подтверждённой остановки.
                    if (allowed.first_approach || group || !at_boundary || detour || clear != next_edges.size() ||
                        clear > traffic::GrantWindow::intersection_lookahead) return nullptr;
                    const auto* peer = opposite(clear - 1).peer;
                    if (!peer || !clears_before_next_step(*graph, *timed, *peer, next_edges, now)) return nullptr;
                    for (std::size_t i = 0; i + 1 < clear; ++i) {
                        const auto lane = opposite(i);
                        if (lane.shared && (!lane.peer || lane.peer->mission != peer->mission ||
                            lane.peer->step != peer->step)) return nullptr;
                    }
                    return peer;
                }();
                std::optional<std::size_t> first_denied_stop;
                const auto can_stop = [&](std::size_t index) {
                    // Берём соседей из полного маршрута, даже когда свободный
                    // резерв заканчивается прямо перед занятым ребром.
                    if (group && (index > group->edge_limit ||
                        (group->first && (!at_entry || group_exit) && index != group->edge_limit))) return false;
                    const bool clears_first = distant_opponent && index == clear;
                    // Победитель получает весь проверенный проезд до выхода. Проигравшим
                    // оставляем только подход вне общего участка.
                    if ((!group || !group->first) &&
                        !traffic::GrantWindow::opposing_stop_allowed(index, next_edges.size(), clears_first,
                            [&](std::size_t i) { return opposite(i).shared; })) return false;
                    const bool admitted = stop_admitted(*mission, plan, step, next_nodes[index],
                                                        index + 1 == next_nodes.size(), false);
                    capture.observe([&](json& f) { f["parking"][std::to_string(index)] = admitted; });
                    if (!admitted && !first_denied_stop) first_denied_stop = index;
                    return admitted;
                };
                // Ищем границу только внутри участка, уже проверенного по жёстким резервам.
                // Если остановка перед X закрывает чужой выезд, пробуем точку раньше.
                // Здесь доступны и встречные заявки, и защищённые выезды других роботов.
                const bool following_allowed = !detour && (!allowed.first_approach || allow_following_approach);
                const auto safe_stop = [&](std::size_t i) {
                    return (i + 1 == next_nodes.size() || can_wait(next_nodes[i]) ||
                            (following_allowed && same_direction(next_nodes, i))) && can_stop(i);
                };
                const auto issued = std::span(current.nodes).subspan(current.reached);
                std::optional<std::size_t> boundary;
                traffic::GrantWindow::PassageEdges shared;
                std::size_t before_conflict = 0;
                bool rolling_junction = false;
                if (group_exit) {
                    // Решение группы относится к одной точке и к одному снимку резервов.
                    const auto exit = group->edge_limit;
                    boundary = exit <= clear && safe_stop(exit) ? exit : 0;
                    if (*boundary) shared = group->shared;
                } else {
                    boundary = window.junction_end(issued, next_nodes, clear, true, safe_stop);
                }
                const bool rolling_candidate = boundary == 0 && at_entry && issued.size() > 1 && !group &&
                    !detour && !allowed.first_approach && ready_to_cross(*mission, plan, step, *graph, current);
                if (rolling_candidate) {
                    // State подтверждает движение к концу base. Сверяем въезд
                    // попутных роботов на подходе и на каждом общем узле.
                    const auto followers = [&](std::size_t i) {
                        const auto from = i ? next_nodes[i - 1] : issued[issued.size() - 2];
                        const auto holder = i ? std::string_view{} : std::string_view{mission->robot_id};
                        const bool ok = passages && passages->only_followers(mission->map_id,
                            graph->nodes[next_nodes[i]].id, graph->nodes[from].id, holder);
                        capture.observe([&](json& f) { f["rolling_followers"][std::to_string(i)] = ok; });
                        return ok;
                    };
                    const auto end = window.rolling_junction_end(issued, next_nodes, clear, safe_stop,
                        [&](auto i) { return can_wait(next_nodes[i]); },
                        [&](auto i) { return opposite(i).shared; }, followers);
                    if (end) {
                        boundary = end;
                        rolling_junction = true;
                    } else if (issued.size() == 2 && clear == next_edges.size() &&
                               first_denied_stop == clear && work_point::move_only(*mission) &&
                               std::ranges::none_of(std::views::iota(std::size_t{0}, clear),
                                   [&](auto i) { return opposite(i).shared; }) &&
                               stop_admitted(*mission, plan, step, next_nodes.back(), true,
                                             false, nullptr, PointCheck::Rolling)) {
                        // Разрешаем только весь въезд. Частичная выдача оставит
                        // лидера внутри перекрёстка перед общей целью.
                        boundary = clear;
                        rolling_junction = true;
                        capture.observe([](json& f) { f["rolling_point"] = true; });
                    }
                }
                if (!group_exit && boundary == 0 && (at_entry || (group && !group->first)) &&
                    issued.size() == 1 && !detour && !allowed.first_approach &&
                    progress.waiting_for_release() && ready_to_cross(*mission, plan, step, *graph, current)) {
                    if (group && group->first) {
                        for (std::size_t i = 0; i < std::min(shared.size(), next_edges.size()); ++i)
                            shared.set(i, opposite(i).shared);
                        if (shared.any()) boundary = window.junction_end(issued, next_nodes, clear, true, safe_stop, shared);
                    } else if (group) {
                        auto cap = std::min(clear, group->edge_limit);
                        // Подъезд уступающего не захватывает ни одно встречное ребро.
                        for (std::size_t i = 0; i < cap; ++i) {
                            if (!opposite(i).shared) continue;
                            cap = i;
                            break;
                        }
                        if (const auto stop = window.stage_before_group(issued, next_nodes, clear, cap,
                                [&](auto i) { return can_wait(next_nodes[i]) && can_stop(i); })) {
                            boundary = stop;
                            before_conflict = cap;
                        }
                    } else {
                        // Проверяем общий попутный проезд, когда остановка внутри
                        // перекрыла бы выезд. Выбор из допустимых заявок — в junction_order.
                        const auto shared_node = [&](std::size_t i) {
                            if (can_wait(next_nodes[i])) return false; // Чужой заявки нет.
                            return passages->can_wait_following(graph->map_id, graph->nodes[next_nodes[i]].id,
                                mission->robot_id, {graph->nodes[next_nodes[i - 1]].id, graph->nodes[next_nodes[i + 1]].id});
                        };
                        const auto pass = window.following_passage(next_nodes, clear, shared_node,
                            [&](auto i) { return opposite(i).shared; },
                            [&](auto i) { return can_wait(next_nodes[i]) && can_stop(i); });
                        if (pass) {
                            boundary = pass->end;
                            shared = pass->edges;
                        }
                    }
                }
                auto grant_edges = boundary ? *boundary :
                    window.limit(next_nodes.first(clear + 1), next_edges.first(clear), remaining, can_wait, can_stop);
                if (!grant_edges && at_boundary && !group && !detour && !allowed.first_approach &&
                    progress.waiting_for_release() && ready_to_cross(*mission, plan, step, *graph, current)) {
                    // Сравниваем проезд до открытого выхода с самым ранним
                    // подходом соседей, включая заявки за пределом встречного индекса.
                    if (!passages) passages.emplace(traffic_passages(active));
                    group = early_passage(*graph, *timed, candidate, {next_nodes, next_edges, 0},
                                          clear, *passages, occupants, held, opposing, safe_stop, now);
                    if (group) {
                        grant_edges = group->edge_limit;
                        shared = group->shared;
                        group_exit = at_entry = true;
                        capture.observe([&](json& f) {
                            f["early_clearance"] = true;
                            if (group->peer_stop) f["peer_stop"] = graph->nodes[*group->peer_stop].id;
                        });
                    } else if (at_entry && issued.size() == 1 && !mission->transit_yield && mission->yield_from.empty()) {
                        // Резервы уже ограничили clear. Запрет остановки внутри
                        // участка не отменяет проверку проезда и стоянки на выходе.
                        if (auto pass = window.through_passage(next_nodes, clear,
                                [&](auto i) { return opposite(i).shared; },
                                [&](auto i) { return can_wait(next_nodes[i]) && can_stop(i); })) {
                            grant_edges = pass->end;
                            shared = pass->edges;
                            capture.observe([](json& f) { f["through_passage"] = true; });
                        }
                    }
                }
                bool common_approach = false;
                if (!grant_edges && detour && !group && at_boundary && !mission->transit_yield) {
                    // Сначала обычная очередь. Только при нулевой выдаче проверяем,
                    // можно ли проехать общую часть без замены horizon.
                    capture.observe([](json& f) { f["check_common_approach"] = true; });
                    if (auto approach = traffic::FixedRouteGate::common_approach(
                            window, current, wanted, allowed, [&](auto i) { return opposite(i).shared; },
                            [&](auto i) { return same_direction(next_nodes, i) && can_stop(i); })) {
                        // Переключаем обе ссылки до уничтожения маршрута объезда.
                        next_nodes = direct_nodes;
                        next_edges = direct_edges;
                        allowed = std::move(*approach);
                        clear = grant_edges = allowed.released_nodes - old_size;
                        common_approach = true;
                    }
                }
                // На ходу не меняем заказ. Оставляем уже выданный подход до P.
                // После подтверждения остановки обычный recheck_clear_tail заново
                // проверит путь, очередь и выход, даже если ситуация изменилась.
                const bool check_loop = local_departure && plan.traffic_detours[step] &&
                    candidate.step_attempt == 1 && !at_boundary && !stage_first_base &&
                    !mission->transit_yield && !group && !detour && grant_edges >= 2;
                const bool hold_branch = allowed.hold_before_fork(grant_edges, group.has_value());
                const bool hold_for_review = hold_branch || (check_loop && traffic::FixedRouteGate::review_departure_loop(
                    window, current, wanted, allowed, grant_edges, [&](auto i) {
                        return (i + 1 == next_nodes.size() || can_wait(next_nodes[i])) && can_stop(i);
                    }));
                capture.observe([&](json& f) {
                    f["clears_future"] = distant_opponent != nullptr;
                    if (check_loop && !hold_branch) f["check_departure_loop"] = true;
                    if (hold_branch) f["hold_before_fork"] = true;
                    f["window_edges"] = hold_for_review ? 0 : grant_edges;
                    if (shared.any()) f["shared_edges"] = shared.to_ullong();
                    if (before_conflict) {
                        f["staged_before_group"] = true;
                        f["staging_limit"] = before_conflict;
                    }
                    if (rolling_candidate) f["rolling_candidate"] = true;
                    if (group) f["group_stop"] = {{"first", group->first}, {"edge_limit", group->edge_limit},
                                                   {"lead_robot", group->lead_robot}, {"clearance", group_exit}};
                    if (group && group->contested_edge) f["group_stop"]["contested_edge"] = *group->contested_edge;
                    if (group && group->retained_order) f["group_stop"]["retained_order"] = true;
                    // В кадре различаем рассчитанную очередь и запись после фактической выдачи.
                    if (group && group->order)
                        for (const auto& e : group->order->sequence) f["planned_order"].push_back(e.key);
                    if (detour && timing.waiting) {
                        auto& saved = f["issued_order"] = json::array();
                        const auto it = departure_orders.find(timing.waiting->blocker);
                        if (it != departure_orders.end())
                            for (const auto& e : it->second.sequence) saved.push_back(e.key);
                    }
                });
                // Свободное ребро может вести на перекрёсток без выезда.
                // Сохраняем очередь группы и запланированную проверку у развилки.
                if (!group && !hold_for_review && wait_for_yield(grant_edges)) {
                    capture.finish(*graph, next_nodes, opposing, mission->robot_id);
                    continue;
                }
                // Встречная заявка появилась на прямом пути. Проверяем также
                // свободный объезд, если ранее уже выбрали порядок выезда.
                const bool check_order = detour && !allowed.wait && !timing.transit_clearance && !group &&
                    timing.waiting && candidate.step_attempt == 1 && mission->yield_from.empty() &&
                    departure_orders.contains(timing.waiting->blocker);
                if (detour && grant_edges && (check_order ||
                    (group_exit && !group->peer && !group->joint && !group->merge)) &&
                    at_boundary && !mission->transit_yield && allowed.bypassed_node &&
                    *allowed.bypassed_node < wanted.nodes.size() && !turns.contains(mission->id)) {
                    const auto blocked = wanted.nodes[*allowed.bypassed_node];
                    const auto leader = std::ranges::find_if(held, [&](const auto& base) {
                        return base.map == current.map && base.robot != current.robot &&
                            std::ranges::contains(std::span(base.nodes).subspan(base.reached), blocked);
                    });
                    if (leader != held.end()) {
                        std::vector<traffic::ReadyPassage> peers;
                        has_ready_opposing(*graph, *mission, opposing, direct_nodes, now, &peers);
                        has_ready_opposing(*graph, *mission, opposing, next_nodes.first(grant_edges + 1), now, &peers);
                        const auto* order = check_order ? &departure_orders.at(timing.waiting->blocker) : nullptr;
                        auto turn = traffic::group_detour(window, {wanted, candidate.rank}, *detour, grant_edges,
                            *leader, timing.observe(*leader), peers, decision_tick, can_wait, order, timing.waiting);
                        if (turn) {
                            turn->epoch = mission_stream_epoch_;
                            if (follow_turn(candidate, *turn)) {
                                capture.observe([&](json& f) {
                                    f["group_wait"] = {{"leader", turn->key}, {"leave", turn->leave},
                                        {"peers_first", turn->peer.has_value()}, {"yielding", turn->yielding},
                                        {"first", turn->first().key}, {"exit", turn->first().nodes.back()},
                                        {"finish_ms", {turn->detour.finish, turn->direct.finish, turn->peers_first.finish}}};
                                    if (turn->order) f["group_wait"]["departure_order"] = true;
                                });
                                spdlog::info("[traffic] group wait: {} for {} to {} (detour/direct/others {} / {} / {} ms)",
                                    mission->id, turn->key, graph->nodes[turn->exit_node].id,
                                    turn->detour.finish, turn->direct.finish, turn->peers_first.finish);
                                turns.emplace(mission->id, std::move(*turn));
                                capture.finish(*graph, next_nodes, opposing, mission->robot_id);
                                continue;
                            }
                        }
                    }
                }
                // Условный подъезд не резервируем до подтверждения замены у соседа.
                if (detour && group_exit && grant_edges && group->joint) {
                    const auto& [c, paths, ready] = *group->joint;
                    const auto& m = *c.mission;
                    const auto& base = traffic_routes_.at(m.robot_id);
                    const auto approach = std::span(detour->nodes).first(paths.approach + 1);
                    const bool eligible = !extensions_.contains(m.id) && !confirmations.contains(m.id) &&
                        !postponed.contains(m.id) &&
                        !joint_cycle_.blocker({*graph, occupants}, mission->robot_id, approach);
                    if (eligible && !ready && deferred[mission->id].defer_once(here)) {
                        joint_cycle_.hold(current, approach);
                        postponed.insert(m.id);
                        postponed.insert(mission->id);
                        plan.base_wait.note("peer_state", m.robot_id);
                        capture.observe([&](json& f) { f["await_step"] = m.id; });
                        capture.finish(*graph, next_nodes, opposing, mission->robot_id);
                        continue;
                    }
                    const auto decision = traffic::grant_decision(traffic::GrantKind::Detour, planning_started,
                        c.rank.wait_ms, c.step_attempt, c.plan->grant_block.sample());
                    if (eligible && ready && queue_detour(m, *c.plan, c.step, *graph, base,
                                                          paths.side, paths.exit_edges, decision)) {
                        // При отказе бокового выезда подъезд остаётся свободным.
                        joint_cycle_.hold(current, approach);
                        postponed.insert(mission->id);
                        update_held(c);
                        passages.reset();
                        detour_waits_.erase(m.id);
                        approaches.emplace(mission->id, traffic::JointApproach{here, mission_stream_epoch_,
                            m.id, base.key, c.plan->progress[c.step].revision() + 1, {*detour, paths.approach}});
                        spdlog::info("[traffic] joint passage: {} to {} before {} approaches {}",
                            m.id, graph->nodes[base.nodes.back()].id, mission->id,
                            graph->nodes[next_nodes[paths.approach]].id);
                        plan.base_wait.note("peer_state", m.robot_id);
                        capture.observe([&](json& f) { f["joint_exit"] = m.id; });
                        capture.finish(*graph, next_nodes, opposing, mission->robot_id);
                        if (grants == kMaxGrantsPerTick) break;
                        continue;
                    }
                }
                // Сохраняем выбранный порядок. Перед выдачей проверяем более ранний
                // съезд лидера. Вся ранее выданная base остаётся в current.
                std::optional<Routes::Exit> early;
                if (!hold_for_review && group_exit && !detour && detour_router &&
                    grant_edges == group->edge_limit && grants == grants_when_checked &&
                    candidate.step_attempt == 1 && can_replan_actions(actions) &&
                    !mission->transit_yield && mission->yield_from.empty()) {
                    const auto admitted = [&](const routing::Route& path, std::size_t end) {
                        const auto stop = path.nodes[end];
                        if (!can_wait(stop) || !stop_admitted(*mission, plan, step, stop, false, false) ||
                            !traffic::GrantWindow::opposing_stop_allowed(end, path.edges.size(), false,
                                [&](auto i) { return opposing_lane(opposing, graph->map_id,
                                    graph->nodes[path.nodes[i]].id, graph->nodes[path.nodes[i + 1]].id,
                                    mission->robot_id).shared; })) return false;
                        // Проверяем и продолжение, но резервируем только до съезда.
                        auto trial = current;
                        trial.nodes.insert(trial.nodes.end(), path.nodes.begin() + 1, path.nodes.end());
                        trial.edges.insert(trial.edges.end(), path.edges.begin(), path.edges.end());
                        if (!traffic_gate_.check(*graph, occupants, held, trial).granted) return false;
                        trial.nodes.resize(old_size + end);
                        trial.edges.resize(trial.nodes.size() - 1);
                        return with_joint_exits(*graph, mission->robot_id, [&](auto& router, auto fleet, auto exits) {
                            return !traffic::joint_base_issue(*graph, router, fleet, traffic_routes_,
                                                              std::span(&trial, 1), exits);
                        });
                    };
                    const traffic::AlternativeRequest request{*graph, *detour_router, current, wanted, shared};
                    if (group->order) {
                        early = Routes::earlier_exit(request, window, occupants, *group->order, exit_budget, admitted);
                    } else if (exit_budget && shared.count() >= 2 && !group->peer && !group->joint &&
                               !group->merge && !plan.detour_review &&
                               branches.allows(*mission, step, current, plan.service_turn)) {
                        early = Routes::joint_exit(request, window, occupants, grant_edges,
                                                   preview(*graph), exit_budget, admitted);
                    }
                    if (early) capture.observe([&](json& f) {
                        f["group_exit_candidate"] = {{"nodes", early->path.nodes}, {"count", early->count},
                                                     {"shared", early->shared.to_ullong()}};
                    });
                }
                capture.finish(*graph, next_nodes, opposing, mission->robot_id);
                if (hold_for_review) {
                    if (hold_branch && timing.branch && candidate.rank.wait_ms < traffic::DetourTiming::max_exit_wait) {
                        // Повторный State сохраняет исходный срок на этой границе.
                        const auto left = traffic::DetourTiming::max_exit_wait - candidate.rank.wait_ms;
                        watch_state(allowed.blocking_robot, tick + std::chrono::milliseconds(left));
                    }
                    plan.base_wait.note("review");
                    continue;
                }
                if (group && !group->first) plan.base_wait.note("queue", group->lead_robot);
                std::string_view approach_after;
                if (group && (group->peer || (detour && group_exit && grant_edges))) {
                    // Сравнили два пути на одном снимке. Сразу защищаем выход
                    // выбранного робота до обработки остальных заявок.
                    auto* peer = group->peer ? &*group->peer : nullptr;
                    auto* merge = group->merge ? &*group->merge : nullptr;
                    if (merge) {
                        const auto& id = merge->lead.candidate.mission->id;
                        if (postponed.contains(id) || confirmations.contains(id) || grants + 2 > kMaxGrantsPerTick)
                            merge = nullptr;
                        else peer = &merge->lead;
                    }
                    const auto& first = peer ? peer->candidate : candidate;
                    const auto stop = peer ? peer->route.nodes.back() : next_nodes[grant_edges];
                    const auto decision = traffic::grant_decision(
                        peer ? traffic::GrantKind::Extension : traffic::GrantKind::Detour,
                        planning_started, first.rank.wait_ms, first.step_attempt, first.plan->grant_block.sample());
                    bool queued;
                    if (peer) {
                        dpv1::ExtendMissionRequest request;
                        request.set_mission_id(first.mission->id);
                        request.set_move_node_id(std::format("s{}", first.step));
                        request.set_revision(first.plan->progress[first.step].revision() + 1);
                        request.set_released_nodes(static_cast<std::uint32_t>(peer->route.nodes.size()));
                        queued = queue_extension(std::move(request), std::move(peer->route), decision, peer->shared);
                    } else {
                        queued = queue_detour(*mission, plan, step, *graph, current, *detour, grant_edges,
                                              decision, shared);
                    }
                    if (queued) {
                        update_held(first);
                        detour_waits_.erase(first.mission->id);
                        if (!peer) passages.reset();
                        spdlog::info("[traffic] opposing group: {} goes first to {} ({})",
                                     first.mission->id, graph->nodes[stop].id, peer ? "current route" : "detour");
                        if (grants == kMaxGrantsPerTick) break;
                        if (merge) {
                            // Резерв ближнего уже установлен. Проверяем две base вместе,
                            // даже если ближний ещё ни на метр не сдвинулся.
                            passages.reset();
                            auto& [count, guard] = merge->approach;
                            const auto approach = traffic::grant_decision(traffic::GrantKind::Detour, planning_started,
                                candidate.rank.wait_ms, candidate.step_attempt, plan.grant_block.sample());
                            if (traffic_gate_.detour_approach_clear(*graph, occupants, held, current, *detour, count,
                                    [&](auto node) { return graph->nodes[node].id == guard.lane.back(); }) &&
                                queue_detour(*mission, plan, step, *graph, current, *detour, count, approach)) {
                                spdlog::info("[traffic] merge: {} to {}, {} approaches {} against {}",
                                    first.mission->id, graph->nodes[stop].id, mission->id, guard.lane.back(), guard.mission);
                                extensions_.at(mission->id).merge_guard = std::move(guard);
                                update_held(candidate);
                                detour_waits_.erase(mission->id);
                                if (grants == kMaxGrantsPerTick) break;
                            }
                            continue;
                        }
                        if (!peer || !detour || !grant_edges) continue;

                        // Общий участок уже защищён. Подъезд уступающего
                        // пойдёт через обычный выбор заявок этого прохода.
                        approach_after = first.mission->id;
                        passages.reset();
                    }
                    if (!peer || merge) continue;
                }
                if (!grant_edges) {
                    if (!group || group->first) plan.base_wait.note("no_stop");
                    // При нулевой выдаче сохраняем зависимость от встречной заявки.
                    // Наличие выпущенной команды проверим после обработки всех предложений.
                    if (at_boundary) {
                        std::string_view blocker;
                        // Включаем ребро после последней допустимой точки.
                        for (std::size_t i = 0; i < std::min(next_edges.size(), clear + 1); ++i) {
                            const auto lane = opposite(i);
                            if (!lane.shared) continue;
                            const auto* peer = lane.peer;
                            if (!peer || !peer->mission->current_step ||
                                peer->step != static_cast<std::size_t>(*peer->mission->current_step) ||
                                extensions_.contains(peer->mission->id) ||
                                (!blocker.empty() && blocker != peer->mission->robot_id)) {
                                blocker = {};
                                break;
                            }
                            blocker = peer->mission->robot_id;
                        }
                        if (inventory.contains(blocker)) {
                            if (!group || group->first) plan.base_wait.note("opposing", blocker);
                            plan.grant_block.denied(traffic::GrantClock::now());
                            blocked.push_back({candidate, wanted.nodes.back(),
                                std::format("no grant boundary on the opposing route of robot {}", blocker),
                                true, true});
                            dependencies.push_back({mission->robot_id, blocker});
                        }
                    }
                    if (first_denied_stop) {
                        const auto index = *first_denied_stop;
                        stop_admitted(*mission, plan, step, next_nodes[index], index + 1 == next_nodes.size());
                    }
                    continue;
                }

                // Лидер уже получил резерв. Проверяем, куда теперь ведёт объезд уступающего.
                if (detour && at_boundary && !mission->transit_yield && mission->yield_from.empty() &&
                    !allowed.shorter_tail && (!group || !group->first)) {
                    const auto safe_here = [&](auto node) {
                        return can_wait(node) && stop_admitted(*mission, plan, step, node, false, false);
                    };
                    const auto previous_until = plan.detour_review ? plan.detour_review->until : decision_tick;
                    const auto* peer = traffic::FixedRouteGate::wait_before_detour(
                        current, wanted, *detour, grant_edges, held, timing, plan.detour_review, safe_here,
                        group ? group->contested_edge : std::nullopt);
                    if (peer) {
                        const auto until = plan.detour_review->until;
                        plan.base_wait.note("peer_state", peer->robot);
                        watch_state(peer->robot, until);
                        plan.grant_block.denied(traffic::GrantClock::now());
                        if (until != previous_until) {
                            // Запоминаем идентификаторы до того, как dispatch завершит миссию.
                            if (const auto* robot = traffic_availability_->live_status(peer->robot, mission_stream_instance_)) {
                                plan.detour_review->mission_id = robot->mission_id();
                                plan.detour_review->order_id = robot->observed_order().order_id();
                            }
                            spdlog::info("[traffic] blocked detour: {} holds at {} for {}, budget {} ms",
                                mission->id, graph->nodes[current.nodes.back()].id, peer->robot,
                                std::chrono::ceil<std::chrono::milliseconds>(until - decision_tick).count());
                        }
                        continue;
                    }
                }

                // Для инициативного продления проверяем границу и все узлы новой выдачи.
                // При чужой заявке этот проезд остаётся за обычной очередью.
                if (!at_entry && needs_uncontested_path &&
                    !std::ranges::all_of(next_nodes.first(grant_edges + 1), can_wait)) continue;

                // Сравнение может только сократить штатную выдачу. Встречный
                // проезд, согласованный выезд группы и объезд сохраняют свои правила.
                const bool linked_direct = turn && grants == linked_at && !detour && !group &&
                    !common_approach && !before_conflict && !rolling_junction && !branches.in_group(current);
                bool linked_approach = false;
                if (linked_direct && turn->approach) {
                    const auto end = turn->limit.edges.size() - current.edges.size();
                    if (end && end <= grant_edges && can_wait(next_nodes[end]) && can_stop(end) &&
                        std::ranges::none_of(std::views::iota(std::size_t{0}, end),
                            [&](auto i) { return opposite(i).shared; })) {
                        grant_edges = before_conflict = end;
                        shared.reset();
                        linked_approach = true;
                    }
                }

                // Выезд за горизонтом не расширяет поиск новых конфликтов,
                // но обычные проверки перекрёстков внутри горизонта сохраняются.
                const auto intersection_edges = group_exit
                    ? std::min(grant_edges, traffic::GrantWindow::intersection_lookahead) : grant_edges;
                const bool can_check_intersection = current.reached + 1 == old_size &&
                    candidate.rank.wait_ms < 30'000 &&
                    intersection_edges <= traffic::GrantWindow::intersection_lookahead;
                const auto* waiting_robot = can_check_intersection
                    ? traffic_availability_->live_status(mission->robot_id, mission_stream_instance_) : nullptr;
                if (can_check_intersection && (at_boundary || (waiting_robot && !waiting_robot->paused() &&
                    waiting_robot->safety().emergency_stop() == fms1::EMERGENCY_STOP_NONE &&
                    !waiting_robot->safety().field_violation() &&
                    stopped_on_node(*waiting_robot, *graph, graph->nodes[current.nodes.back()].id)))) {
                    const auto selected_detour = detour ? next_nodes : std::span<const std::uint32_t>{};
                    const auto is_waiting = [&](std::size_t index) {
                        return !extensions_.contains(ordered[index].mission->id);
                    };
                    for (std::size_t index = 1; index <= intersection_edges; ++index) {
                        const auto& node = graph->nodes[next_nodes[index]].id;
                        const auto against = index < next_edges.size() ? opposite(index) : OpposingLane{};
                        const bool reverse_claim = against.shared || opposite(index - 1).shared;
                        const bool handled_by_group = (at_entry && !reverse_claim) || (group && reverse_claim);
                        const GrantCandidate* peer = against.peer;
                        bool following_merge = false;
                        if (handled_by_group) {
                            if (!at_boundary || detour || index <= 1 || index >= intersection_edges ||
                                !window.is_junction(next_nodes[index])) continue;
                            const auto& next = graph->nodes[next_nodes[index + 1]].id;
                            const auto at_merge = [&](std::size_t i) {
                                if (!is_waiting(i)) return false;
                                const auto& other = ordered[i];
                                const auto released = static_cast<std::size_t>(other.plan->progress[other.step].released_nodes());
                                const auto& path = other.plan->routes[other.step];
                                return released + 1 < path.size() && path[released] == node &&
                                    path[released + 1] == next &&
                                    at_tail_boundary(*other.mission, *other.plan, other.step, *graph);
                            };
                            const auto close = intersections.sole_peer(graph->map_id, node, candidate_index, at_merge);
                            if (!close) continue;
                            peer = &ordered[*close];
                            following_merge = true;
                        } else if (!reverse_claim) {
                            const auto other = intersections.sole_peer(graph->map_id, node, candidate_index, is_waiting);
                            if (other) peer = &ordered[*other];
                        }
                        if (!peer || peer->rank.score < candidate.rank.score) continue;
                        // Не выдаём соседу въезд здесь. Обе прямые заявки
                        // сначала должны попасть в общую очередь перекрёстка.
                        if (linked_direct && !turn->approach && !reverse_claim && turn->peer == peer->mission->robot_id &&
                            peer->mission->current_step == static_cast<int>(peer->step)) continue;
                        if (distant_opponent && grant_edges == clear &&
                            peer->mission == distant_opponent->mission && peer->step == distant_opponent->step)
                            continue;

                        auto wait_at = index - 1;
                        const auto can_stage = [&](std::size_t i) {
                            return (!i || !window.is_junction(next_nodes[i])) && can_wait(next_nodes[i]) &&
                                stop_admitted(*mission, plan, step, next_nodes[i], false, false);
                        };
                        if (following_merge) {
                            // Подъезд дальнего заканчивается до общего узла. Если
                            // сам подъезд спорный, оставляем его на проверенной границе.
                            auto cap = std::size_t{0};
                            while (cap < wait_at && !opposite(cap).shared) ++cap;
                            wait_at = window.stage_before_group(issued, next_nodes, clear, cap, can_stage);
                            if (!wait_at && !can_stage(0)) continue;
                        } else {
                            // Уступающий ждёт перед общим участком или остаётся на прежней границе.
                            while (wait_at && (window.inside_corridor(next_nodes[wait_at]) ||
                                !can_wait(next_nodes[wait_at]) || !can_stop(wait_at))) --wait_at;
                            if (!wait_at && !can_stop(0)) continue;
                        }

                        if (!passages) passages.emplace(traffic_passages(active));
                        const auto first = admit_intersection_first(*graph, *timed, candidate, *peer,
                            {{next_nodes.first(intersection_edges + 1), next_edges.first(intersection_edges), remaining},
                             index, wait_at, selected_detour, following_merge},
                            *passages, opposing, waiting_goals, occupants, held, now_ms());
                        if (!first || (following_merge && !first->queued)) continue;

                        if (first->queued) {
                            update_held(*peer);
                            detour_waits_.erase(peer->mission->id);
                            const auto kind = first->order.last_shared_index > first->order.junction_index
                                ? "opposing passage" : "intersection";
                            spdlog::info("[traffic] {} {}: {} before {} (clears {} ms, arrival {} ms)",
                                kind, node, peer->mission->robot_id, mission->robot_id,
                                first->order.clearance, first->order.arrival);
                        }
                        if (following_merge) {
                            // Ближняя base уже зарезервирована. Проверяем, что
                            // усечённый подъезд дальнего остаётся свободен.
                            if (wait_at) {
                                auto approach = wanted;
                                approach.nodes.resize(old_size + wait_at);
                                approach.edges.resize(approach.nodes.size() - 1);
                                if (!traffic_gate_.check(*graph, occupants, held, approach).granted) wait_at = 0;
                            }
                            before_conflict = wait_at ? index - 1 : 0;
                            if (wait_at) {
                                grants_when_checked = grants;
                                spdlog::info("[traffic] mission {}: approach to {} before shared junction {}",
                                             mission->id, graph->nodes[next_nodes[wait_at]].id, node);
                            }
                            group.reset();
                            at_entry = ordinary_entry;
                            shared.reset();
                            rolling_junction = false;
                        }
                        if (!wait_at) plan.base_wait.note("queue", peer->mission->robot_id, node);
                        grant_edges = wait_at;
                        break;
                    }
                    if (grants == kMaxGrantsPerTick) break;
                    if (!grant_edges) continue;
                }
                const bool ready = ready_to_cross(*mission, plan, step, *graph, current);
                if (at_entry && !ready) {
                    plan.base_wait.note("step_state");
                    continue;
                }
                // После новой выдачи или смены очереди старый вариант неприменим.
                const bool agreed = group_exit && group && !detour && group->order.has_value();
                const bool selected_exit = early && group_exit && group && !detour &&
                    grant_edges == group->edge_limit && grants == grants_when_checked;
                if (selected_exit) {
                    allowed.detour = std::move(early->path);
                    next_nodes = detour->nodes;
                    next_edges = detour->edges;
                    grant_edges = early->count;
                    shared = early->shared;
                    if (agreed) {
                        auto& leader = group->order->sequence.front();
                        // У съезда другая геометрия. Для него пересчитаем порядок заново.
                        group->order->checked_exits = false;
                        leader.edges.assign(next_edges.begin(), next_edges.begin() + grant_edges);
                    }
                }
                // В общую очередь попадает только проверенная часть base.
                // Учитываем и перекрёсток за подходом, где встретятся заявки.
                auto bid = traffic::junction_bid(window, mission->map_id,
                    {next_nodes.first(grant_edges + 1), next_edges.first(grant_edges), remaining},
                    candidate.rank, ready, entry_group.has_value());
                auto route = current;
                route.nodes.insert(route.nodes.end(), next_nodes.begin() + 1, next_nodes.begin() + grant_edges + 1);
                route.edges.insert(route.edges.end(), next_edges.begin(), next_edges.begin() + grant_edges);
                const auto decision = traffic::grant_decision(
                    detour ? traffic::GrantKind::Detour : traffic::GrantKind::Extension,
                    planning_started, candidate.rank.wait_ms, candidate.step_attempt, plan.grant_block.sample());
                std::optional<std::uint32_t> following_exit;
                // После чужой выдачи повторно проверим также ребро за остановкой.
                if (common_approach || (allowed.first_approach && following_allowed &&
                    grant_edges < next_edges.size() && !can_wait(next_nodes[grant_edges]))) {
                    following_exit = next_edges[grant_edges];
                }
                // Есть проверенная граница. Итог зависит от остальных выдач в этом проходе.
                plan.base_wait.note("clear_pending", {}, graph->nodes[route.nodes.back()].id);
                bids.push_back(std::move(bid));
                pending.push_back({&candidate, std::move(route), detour, decision,
                                   group && group->first && (shared.any() || grant_edges == group->edge_limit),
                                   approach_after, shared,
                                   before_conflict, rolling_junction,
                                   grant_edges < next_edges.size() ? std::optional{next_nodes[grant_edges + 1]} : std::nullopt,
                                   following_exit, grants_when_checked,
                                   group_exit && grant_edges > traffic::GrantWindow::intersection_lookahead});
                pending.back().common_approach = common_approach;
                pending.back().linked_approach = linked_approach && before_conflict == grant_edges &&
                    grants == linked_at && grant_edges + old_size == turn->limit.nodes.size();
                pending.back().selected_exit = selected_exit;
                pending.back().branch_change = allowed.branch_change || (selected_exit && !agreed);
                if (agreed)
                    pending.back().departure_order = std::move(group->order);
                // Для обычной пары сравниваем путь до цели, а выдаём только проверенную base.
                if (at_boundary && ready && !group && !detour && !allowed.first_approach &&
                    !mission->transit_yield && mission->yield_from.empty() && approach_after.empty() &&
                    grant_edges >= 2 && grant_edges < clear && allowed.released_nodes == wanted.nodes.size() &&
                    !bids.back().junctions.empty()) pending.back().direct = std::move(wanted);
                // Сохраняем исходную цель только там, где разрешено ждать.
                // Срок ранее исчерпанного ожидания не начинаем заново.
                if (!selected_exit && detour && at_boundary && !allowed.shorter_tail && !mission->transit_yield &&
                    (!bids.back().junctions.empty() || allowed.bypassed_node) && can_wait(current.nodes.back()) &&
                    (!detour_waits_.contains(mission->id) || detour_waits_.at(mission->id).until > decision_tick)) {
                    if (!group && mission->yield_from.empty() && approach_after.empty())
                        pending.back().bypassed_node = allowed.bypassed_node;
                    pending.back().direct = std::move(wanted);
                }
            }
            if (grants == kMaxGrantsPerTick) {
                publish_waits();
                continue;
            }

            // Сравниваем только обычные выезды с подтверждённой остановки.
            // Не меняем принятый порядок группы и не задерживаем движение по base.
            const auto plain_exit = [&](std::size_t i) {
                const auto& p = pending[i];
                const auto& c = *p.candidate;
                const auto& m = *c.mission;
                return !p.detour && !p.group_first && !p.clears_for && !p.common_approach &&
                    !p.following_approach_exit && !p.before_conflict && !p.rolling_junction &&
                    p.shared.none() && p.approach_after.empty() && !p.departure_order &&
                    !m.transit_yield && m.yield_from.empty() && bids[i].can_go_first &&
                    !bids[i].junctions.empty() && healthy(m.robot_id) &&
                    confirmed_boundary(m, *c.plan, c.step, *maps_.find(m.map_id));
            };

            // Выбираем по готовым заявкам. После каждого принятия проверяем
            // следующий путь уже с новым резервом, до записи и отправки команды.
            const auto prefer_exit = [&](std::size_t first, std::size_t other) {
                const auto& turn = pending[first];
                const auto& exit = pending[other];
                // junction_order вызывает нас только для двух готовых заявок
                // одинакового ранга. У попутного проезда могут быть общие рёбра.
                const auto direct = [&](const PendingGrant& p) {
                    return !p.detour && !p.group_first && !p.side_exit && !p.common_approach &&
                        !p.before_conflict && !p.rolling_junction && !p.following_approach_exit &&
                        !p.departure_order && p.approach_after.empty() && !branches.in_group(p.route);
                };
                if (grants == linked_at && !linked.empty() && direct(turn) && direct(exit)) {
                    if (auto swap = traffic::linked_preference(linked, turn.route, exit.route)) {
                        pending[*swap ? other : first].linked_first = true;
                        return *swap;
                    }
                }
                if (!turn.direct || exit.detour ||
                    turn.grants_when_checked != grants || exit.grants_when_checked != grants) return false;
                const auto& a = *turn.candidate->mission;
                const auto& b = *exit.candidate;
                auto* router = maps_.router(a.map_id);
                if (!router || a.priority != b.mission->priority) return false;
                // После смены шага сравниваем уже две реальные выдачи.
                // При близких оценках сохраняем старшинство.
                const auto starts_step = [&](const auto& p) {
                    return p.candidate->step > 0 && traffic_routes_.at(p.route.robot).edges.empty();
                };
                if (!turn.detour && (starts_step(turn) || starts_step(exit)) &&
                    plain_exit(first) && plain_exit(other)) {
                    const auto path = [](const auto& p) -> traffic::IntersectionApproach {
                        return {std::span(p.nodes).subspan(p.reached), std::span(p.edges).subspan(p.reached), 0};
                    };
                    const auto& window = maps_.timed_detour(a.map_id)->grant_window;
                    if (const auto loss = traffic::step_order(window, path(turn.route), path(exit.route)))
                        return loss->prefer_peer(turn.candidate->rank, b.rank);
                }
                // Объезд из AddMission уже записан в плане и выглядит как продление.
                const auto& start = *turn.candidate;
                if (!turn.detour && start.step == 0 && start.plan->traffic_detours[0] &&
                    traffic_routes_.at(a.robot_id).edges.empty() && healthy(a.robot_id) &&
                    healthy(b.mission->robot_id) && !b.mission->transit_yield) {
                    const auto* graph = maps_.find(a.map_id);
                    const auto* planner = maps_.timed_detour(a.map_id);
                    const auto node = turn.direct->nodes.front();
                    if (!passages) passages.emplace(traffic_passages(active));
                    if (graph && planner && at_tail_boundary(a, *start.plan, 0, *graph) &&
                        confirmed_boundary(*b.mission, *b.plan, b.step, *graph) &&
                        passages->can_wait(a.map_id, graph->nodes[node].id, a.robot_id) &&
                        stop_admitted(a, *start.plan, 0, node, false, false) &&
                        traffic::prefer_start_after_exit(*graph, *router, planner->grant_window, occupants,
                            held, *turn.direct, exit.route, start.rank, b.rank)) {
                        spdlog::info("[traffic] prefer exit of {} before first base of {}", b.mission->id, a.id);
                        return true;
                    }
                }
                // Оба едут прямо. Уже принятые резервы этот выбор не меняет.
                if (!turn.detour) return exit.direct && traffic::prefer_merge(*router,
                    {*turn.direct, turn.route.edges.size(), bids[first]},
                    {*exit.direct, exit.route.edges.size(), bids[other]});
                const auto* graph = maps_.find(a.map_id);
                if (!graph || !exit.group_first || !exit.shared.any() ||
                    !confirmed_boundary(*b.mission, *b.plan, b.step, *graph)) return false;
                const auto budget = traffic::clear_before_detour(*graph, *router, occupants, held,
                    *turn.direct, *turn.detour, exit.route, bids[first], bids[other]);
                if (!budget) return false;
                const auto prior = detour_waits_.find(a.id);
                const auto until = Exit::deadline(Exit::Clock::now(), *budget,
                    bids[other].stop_at + traffic::passage_margin,
                    prior == detour_waits_.end() ? nullptr : &prior->second);
                if (!until) return false;
                pending[other].clears_for = turn.candidate;
                pending[other].until = *until;
                return true;
            };
            // Сопоставляем по первому занятому узлу, даже если у двух коротких
            // base пока разные перекрёстки. Не перебираем все пары роботов.
            using Origin = std::pair<std::string_view, std::uint32_t>;
            std::map<Origin, std::size_t> departures;
            if (std::ranges::any_of(pending, [](const auto& p) { return p.bypassed_node.has_value(); })) {
                for (std::size_t i = 0; i < pending.size(); ++i) {
                    const auto& p = pending[i];
                    if (!p.detour && p.grants_when_checked == grants && bids[i].can_go_first &&
                        p.route.reached < p.route.edges.size() && !p.candidate->mission->transit_yield)
                        departures.emplace(Origin{p.candidate->mission->map_id, p.route.nodes[p.route.reached]}, i);
                }
            }
            const auto review_after = [&](std::size_t i) -> std::optional<std::size_t> {
                auto& turn = pending[i];
                if (!turn.bypassed_node || turn.grants_when_checked != grants) return {};
                const auto& path = *turn.direct;
                const auto at = *turn.bypassed_node;
                const auto found = departures.find({path.map, path.nodes[at]});
                if (found == departures.end()) return {};
                const auto& exit = pending[found->second];
                const auto& a = *turn.candidate;
                const auto& b = *exit.candidate;
                const auto* graph = maps_.find(path.map);
                const auto* router = maps_.router(path.map);
                if (!graph || !router || a.mission->priority != b.mission->priority ||
                    a.rank.score != b.rank.score || !confirmed_boundary(*b.mission, *b.plan, b.step, *graph) ||
                    !traffic::recheck_after_extension(*router, path, at, *turn.detour,
                        turn.route.edges.size() - path.reached, exit.route) ||
                    !stop_admitted(*a.mission, *a.plan, a.step, path.nodes[path.reached], false, false)) return {};
                turn.review_after = found->second;
                return turn.review_after;
            };
            const auto order = departures.empty() ? traffic::junction_order(bids, prefer_exit)
                : traffic::junction_order(bids, prefer_exit, review_after);

            // Индекс намерений живёт один проход. На перекрёстке с несколькими
            // готовыми заявками или несколькими прогнозами работает обычная очередь.
            struct Intent {
                std::size_t bids = 0;
                Mission* owner = nullptr;
                std::size_t step = 0;
                traffic::Time eta = 0;
            };
            std::map<Origin, Intent> intents;
            for (const auto& bid : bids)
                for (const auto& visit : bid.junctions) ++intents[{bid.map, visit.node}].bids;
            if (!intents.empty()) for (auto* m : active) {
                if ((m->state != "RUNNING" && m->state != "ASSIGNED") || is_next(m->id) ||
                    m->transit_yield || !m->yield_from.empty() || extensions_.contains(m->id) ||
                    confirmations.contains(m->id) || postponed.contains(m->id)) continue;
                const auto& plan = plans_.at(m->id);
                const auto s = static_cast<std::size_t>(m->current_step.value_or(0));
                const auto& base = traffic_routes_.at(m->robot_id);
                if (s >= plan.progress.size() || s >= m->steps.size()) continue;
                const auto& state = plan.progress[s];
                // Новый заказ может ещё не иметь State. На месте достаточно
                // подтверждённой позиции. Движение требует State именно этого заказа.
                const bool at_goal = reaches_step_end(plan, s, base);
                const auto next = at_goal ? s + 1 : s;
                if (!next || next >= plan.routes.size() || next >= plan.edges.size() ||
                    !m->steps[next - 1].actions.empty() ||
                    plan.routes[next].size() < 3 || (!at_goal && !base.edges.empty()) ||
                    state.revision() != state.confirmed_revision() || !state.update_rejected().empty() ||
                    state.released_nodes() != base.nodes.size() || state.last_node_index() != base.reached ||
                    (plan.status_instance != mission_stream_instance_ &&
                     !(m->state == "ASSIGNED" && plan.status_instance.empty() && base.edges.empty()))) continue;
                const auto* graph = maps_.find(m->map_id);
                const auto* planner = maps_.timed_detour(m->map_id);
                if (!graph || !planner || plan.traffic_version != graph->version) continue;
                const auto entry = graph->find_node(plan.routes[next][1]);
                if (!entry || (!at_goal && confirmed_boundary(*m, plan, s, *graph))) continue;
                const auto pos = intents.find({m->map_id, *entry});
                if (pos == intents.end() || pos->second.bids != 1 || !healthy(m->robot_id)) continue;
                traffic::Time eta = 0;
                if (base.reached == base.edges.size()) {
                    const auto* r = traffic_availability_->live_status(m->robot_id, mission_stream_instance_);
                    if (!r || (!r->mission_id().empty() && r->mission_id() != m->id) ||
                        !stopped_on_node(*r, *graph, plan.routes[next].front())) continue;
                } else {
                    const auto motion = detour_observation(*graph, base, planner->forecast, now);
                    if (!motion.progress || motion.confirmed_exit_edges != base.edges.size() - base.reached) continue;
                    eta = planner->grant_window.remaining_time(std::span(base.edges).subspan(base.reached), *motion.progress);
                    if (eta > traffic::GrantWindow::renew_before) continue;
                }
                if (pos->second.owner) ++pos->second.bids; // Вторая гипотеза исключает пару.
                else pos->second = {1, m, next, eta};
            }
            for (auto i : order) {
                auto& proposal = pending[i];
                const auto& candidate = *proposal.candidate;
                const auto& mission = *candidate.mission;
                // Только успешно установленный резерв отменяет старый расчёт.
                // В следующем проходе обычный планировщик заново проверит оба пути.
                if (grants != proposal.grants_when_checked) candidate.plan->base_wait.note("recheck");
                if (proposal.review_after && pending[*proposal.review_after].reserved) {
                    spdlog::info("[traffic] mission {}: recheck detour after extension of {}", mission.id,
                                 pending[*proposal.review_after].candidate->mission->id);
                    continue;
                }
                const auto* graph = maps_.find(mission.map_id);
                // Очерёдность относится к одному снимку. После чужой новой выдачи
                // пересчитаем её в следующем проходе с уже установленным резервом.
                if ((proposal.shared.any() || proposal.before_conflict || proposal.rolling_junction || proposal.side_exit) &&
                    grants != proposal.grants_when_checked) {
                    // Снимок мог измениться только на первый из двух согласованных
                    // подъездов. Его реальная граница должна совпасть с расчётом.
                    if (!proposal.linked_approach || grants != linked_at + 1 ||
                        !traffic::linked_approach_after(linked, *added[linked_at].route, proposal.route)) continue;
                }
                if (extensions_.contains(mission.id) || confirmations.contains(mission.id) ||
                    postponed.contains(mission.id)) continue;
                // Другой робот мог получить проезд после нашего расчёта.
                // Участник новой очереди пересчитает поворот на следующем такте.
                if (proposal.branch_change && branches.in_group(proposal.route)) {
                    candidate.plan->base_wait.note("recheck");
                    continue;
                }
                if (mission.transit_yield && traffic_routes_.at(mission.robot_id).edges.empty() &&
                    (grants != proposal.grants_when_checked || !transit_yield_current(mission))) continue;
                const auto count = proposal.route.nodes.size();
                const auto stop = proposal.route.nodes.back();
                const auto& junctions = bids[i].junctions;
                const auto can_wait_now = [&](std::uint32_t node) {
                    if (!passages) passages.emplace(traffic_passages(active));
                    return passages->can_wait(graph->map_id, graph->nodes[node].id, mission.robot_id);
                };
                if (!proposal.approach_after.empty()) {
                    // Сюда входят резерв победителя и все выдачи перед этим подходом.
                    const auto& current = traffic_routes_.at(mission.robot_id);
                    if (!traffic_gate_.detour_approach_clear(*graph, occupants, held, current, *proposal.detour,
                                                            count - current.nodes.size(), can_wait_now)) continue;
                } else if (grants != proposal.grants_when_checked || proposal.linked_first || proposal.linked_approach) {
                    if (const auto exit = proposal.following_approach_exit) {
                        // Перепроверяем выезд после чужой новой выдачи. В base
                        // ставим только уже выбранный подъезд к месту ожидания.
                        auto checked = proposal.route;
                        checked.edges.push_back(*exit);
                        checked.nodes.push_back(graph->edges[*exit].to);
                        if (!traffic_gate_.check(*graph, occupants, held, checked).granted ||
                            !follow_stop(candidate, *graph, proposal.route.nodes[count - 2],
                                         stop, checked.nodes.back())) continue;
                    } else if (!traffic_gate_.check(*graph, occupants, held, proposal.route).granted) continue;
                    if (!junctions.empty() && proposal.after_stop && !can_wait_now(stop) &&
                        (proposal.detour || !follow_stop(candidate, *graph,
                            proposal.route.nodes[count - 2], stop, *proposal.after_stop))) continue;
                }
                bool queued;
                if (proposal.detour) {
                    const auto& base = traffic_routes_.at(mission.robot_id);
                    auto& review = candidate.plan->fork_review;
                    const auto changes = std::span(added).first(grants).subspan(proposal.grants_when_checked);
                    if (proposal.direct && !proposal.group_first && proposal.approach_after.empty() &&
                        mission.yield_from.empty() && (!changes.empty() || review)) {
                        const auto stopped = [&](const auto& peer) { return fork_peer(*graph, peer, now); };
                        const auto safe = [&](auto node) {
                            return can_wait_now(node) &&
                                stop_admitted(mission, *candidate.plan, candidate.step, node, false, false);
                        };
                        const auto& window = maps_.timed_detour(mission.map_id)->grant_window;
                        const auto clock = Exit::Clock::now();
                        const bool pending_review = review && review->route == base.key && review->reached == base.reached;
                        if (const auto* peer = traffic::wait_at_fork(window, base, *proposal.direct, *proposal.detour,
                                count - base.nodes.size(), held, changes, clock, candidate.rank.wait_ms,
                                review, stopped, safe)) {
                            candidate.plan->base_wait.note("peer_state", peer->robot);
                            watch_state(peer->robot, review->until);
                            candidate.plan->grant_block.denied(clock);
                            if (!pending_review)
                                spdlog::info("[traffic] fork: {} waits at {} for {} after reservation by {}, budget {} ms",
                                    mission.id, graph->nodes[base.nodes.back()].id, peer->robot, review->leader,
                                    std::chrono::ceil<std::chrono::milliseconds>(review->until - clock).count());
                            continue;
                        }
                    }
                    queued = queue_detour(mission, *candidate.plan, candidate.step, *graph, base,
                        *proposal.detour, count - base.nodes.size(), proposal.decision,
                        proposal.selected_exit ? proposal.shared : traffic::GrantWindow::PassageEdges{});
                } else {
                    dpv1::ExtendMissionRequest request;
                    request.set_mission_id(mission.id);
                    request.set_move_node_id(std::format("s{}", candidate.step));
                    request.set_revision(candidate.plan->progress[candidate.step].revision() + 1);
                    request.set_released_nodes(static_cast<std::uint32_t>(count));
                    const bool allow_shorter = !proposal.group_first && !proposal.clears_for &&
                        proposal.approach_after.empty() && proposal.shared.none() && !proposal.before_conflict &&
                        !proposal.rolling_junction && !proposal.checked_exit_after_lookahead &&
                        !proposal.following_approach_exit && !proposal.common_approach &&
                        !mission.transit_yield && mission.yield_from.empty();
                    // При выгоде даём соседу время подтвердить шаг. Его проезд
                    // останется закрытым до проверки настоящей заявки.
                    const auto intent = intents.find({mission.map_id, proposal.route.nodes[proposal.route.reached + 1]});
                    if (allow_shorter && intent != intents.end() && intent->second.bids == 1 && intent->second.owner &&
                        plain_exit(i) && can_wait_now(proposal.route.nodes[proposal.route.reached])) {
                        const auto& [visits, peer, step, eta] = intent->second;
                        auto& plan = plans_.at(peer->id);
                        const auto& window = maps_.timed_detour(mission.map_id)->grant_window;
                        if (!extensions_.contains(peer->id) && peer->priority == mission.priority &&
                            candidate.rank.score == mission.priority) {
                            const auto loss = traffic::preview_step(*graph, window, occupants, held, proposal.route,
                                traffic_routes_.at(peer->robot_id), eta, plan.routes[step], plan.edges[step],
                                [&](auto node, bool final) {
                                    return passages->can_wait(mission.map_id, graph->nodes[node].id, peer->robot_id) &&
                                        stop_admitted(*peer, plan, step, node, final, false);
                                });
                            if (loss) {
                                spdlog::info("[traffic] step order {} vs {} at {}: wait {} / {} ms, approach {} ms",
                                    mission.id, peer->id, graph->nodes[intent->first.second].id,
                                    loss->ready_first, loss->peer_first, eta);
                                const auto until = candidate.plan->grant_wait.review_step(tick,
                                    std::chrono::milliseconds(loss->review_ms()));
                                if (until && *until > Exit::Clock::now() && stop_admitted(mission,
                                        *candidate.plan, candidate.step, proposal.route.nodes[proposal.route.reached],
                                        false, false)) {
                                    candidate.plan->base_wait.note("peer_state", peer->robot_id,
                                        graph->nodes[intent->first.second].id);
                                    watch_state(peer->robot_id, *until);
                                    continue;
                                }
                            }
                        }
                    }
                    queued = queue_extension(std::move(request), std::move(proposal.route), proposal.decision,
                                             proposal.shared, proposal.before_conflict, proposal.rolling_junction,
                                             proposal.checked_exit_after_lookahead, allow_shorter && !proposal.linked_first,
                                             proposal.approach_to);
                }
                if (!queued) continue;
                proposal.reserved = true;
                update_held(candidate);
                if (proposal.linked_first)
                    spdlog::info("[traffic] linked order: {} reserved to {} before {}", mission.id,
                                 graph->nodes[stop].id, linked.at(mission.robot_id).peer);
                if (proposal.linked_approach)
                    spdlog::info("[traffic] linked approach: {} reserved to {}", mission.id, graph->nodes[stop].id);
                if (proposal.selected_exit && !proposal.departure_order)
                    spdlog::info("[traffic] joint exit: {} via {} ({} edges)", mission.id,
                                 graph->nodes[stop].id, count - 1 - proposal.route.reached);
                // Сохраняем очередь после настоящей постановки команды.
                // Укороченная выдача и отклонённая команда её не создают.
                if (auto& hint = proposal.departure_order;
                    hint && hint->issued(traffic_routes_.at(mission.robot_id))) {
                    hint->revision = extensions_.at(mission.id).request().revision();
                    if (proposal.detour)
                        spdlog::info("[traffic] group exit: {} via {} ({} edges)", mission.id,
                                     graph->nodes[stop].id, hint->sequence.front().edges.size());
                    departure_orders.insert_or_assign(mission.robot_id, std::move(*hint));
                }
                detour_waits_.erase(mission.id);
                // Запоминаем решение только после успешной постановки команды
                // и установки её настоящего локального резерва.
                if (const auto* waiting = proposal.clears_for) {
                    const auto& a = *waiting->mission;
                    const auto& exit = traffic_routes_.at(mission.robot_id);
                    const auto& request = extensions_.at(mission.id).request();
                    confirmations.insert_or_assign(a.id, Exit{
                        traffic_routes_.at(a.robot_id).key, exit.key, mission.id, mission.robot_id,
                        waiting->plan->progress[waiting->step].revision(), request.revision(),
                        candidate.step_attempt, exit.version, candidate.step, request.released_nodes(),
                        mission_stream_epoch_, proposal.until});
                    detour_waits_.erase(a.id);
                    watch_state(mission.robot_id, proposal.until);
                    spdlog::info("[traffic] exit before detour: {} reserved to {} for {} revision {}",
                                 mission.id, graph->nodes[stop].id, a.id, request.revision());
                }
                if (proposal.detour) passages.reset();
                if (proposal.common_approach)
                    spdlog::info("[traffic] common approach: {} extends to {} without replacing the tail",
                                 mission.id, graph->nodes[stop].id);
                else if (proposal.side_exit)
                    spdlog::info("[traffic] mission {}: side exit to {} while the goal is occupied",
                                 mission.id, graph->nodes[stop].id);
                else if (proposal.group_first)
                    spdlog::info("[traffic] opposing group: {} goes first to {}", mission.id, graph->nodes[stop].id);
                else if (!proposal.approach_after.empty())
                    spdlog::info("[traffic] opposing group: {} approaches to {} after reserving the passage for {}",
                        mission.id, graph->nodes[traffic_routes_.at(mission.robot_id).nodes.back()].id,
                        proposal.approach_after);
                else if (proposal.shared.any())
                    spdlog::info("[traffic] passage: {} clears to {}", mission.id, graph->nodes[stop].id);
                else if (proposal.rolling_junction)
                    spdlog::info("[traffic] rolling junction: {} extends to {}", mission.id, graph->nodes[stop].id);
                const auto& accepted = traffic_routes_.at(mission.robot_id);
                if (!junctions.empty() && accepted.nodes.size() == count) {
                    const auto& first = junctions.front();
                    spdlog::info("[traffic] junction {}: {} released to {} for mission {} (entry {} ms, crossing {} ms)",
                                 graph->nodes[first.node].id, mission.robot_id, graph->nodes[stop].id, mission.id,
                                 first.entry, bids[i].stop_at - first.entry);
                }
                spdlog::info("[traffic] mission {}: reserved {} nodes for {} (score {}, wait {} ms)",
                    mission.id, accepted.nodes.size(), proposal.detour ? "detour" : "extension",
                    candidate.rank.score, candidate.rank.wait_ms);
                if (grants == kMaxGrantsPerTick) break;
            }
            if (grants == kMaxGrantsPerTick) {
                publish_waits();
                continue;
            }
            const auto approach = [](const FollowingGrant& grant) -> traffic::IntersectionApproach {
                return {std::span(grant.route.nodes).subspan(grant.anchor),
                        std::span(grant.route.edges).subspan(grant.anchor), 0};
            };
            for (std::size_t i = 0; i < following.size() && grants < kMaxGrantsPerTick; ++i) {
                const auto* graph = maps_.find(following[i].route.map);
                const auto& window = maps_.timed_detour(graph->map_id)->grant_window;
                std::optional<std::size_t> other;
                std::size_t first = 0;
                for (auto j = i + 1; j < following.size(); ++j) {
                    if (following[j].route.map != graph->map_id) continue;
                    const auto order = traffic::first_following_approach(window,
                        {approach(following[i]), approach(following[j])},
                        {following[i].candidate->rank, following[j].candidate->rank});
                    if (!order) continue;
                    // При нескольких претендентах действует обычный приоритет очереди.
                    if (other) {
                        first = 0;
                        break;
                    }
                    other = j;
                    first = *order;
                }
                if (first == 1) std::swap(following[i], following[*other]);

                auto& grant = following[i];
                const auto& candidate = *grant.candidate;
                const auto& mission = *candidate.mission;
                if (extensions_.contains(mission.id) || postponed.contains(mission.id) ||
                    !follow_stop(candidate, *graph, grant.route.nodes[grant.route.nodes.size() - 2],
                                 grant.route.nodes.back(), grant.after_stop) ||
                    !traffic_gate_.check(*graph, occupants, held, grant.route).granted) continue;
                const auto& progress = candidate.plan->progress[candidate.step];
                dpv1::ExtendMissionRequest request;
                request.set_mission_id(mission.id);
                request.set_move_node_id(std::format("s{}", candidate.step));
                request.set_revision(progress.revision() + 1);
                request.set_released_nodes(static_cast<std::uint32_t>(grant.route.nodes.size()));
                const auto stop = grant.route.nodes.back();
                if (!queue_extension(std::move(request), std::move(grant.route), grant.decision)) continue;
                update_held(candidate);
                detour_waits_.erase(mission.id);
                spdlog::info("[traffic] mission {}: following approach to {}", mission.id, graph->nodes[stop].id);
            }
            if (grants == kMaxGrantsPerTick) {
                publish_waits();
                continue;
            }

            const auto cycles = traffic::waiting_cycles(dependencies);
            std::vector<bool> cyclic(blocked.size());
            std::erase_if(deadlock_retry_, [&](const auto& entry) { return entry.second <= tick; });
            bool searched = false;
            for (const auto& cycle : cycles) {
                if (std::ranges::any_of(cycle, [&](auto index) {
                        const auto& id = blocked[index].candidate.mission->id;
                        return extensions_.contains(id) || postponed.contains(id);
                    })) continue;
                for (auto index : cycle) cyclic[index] = true;
                if (searched || cycle.size() != 2) continue;
                const auto& a = blocked[cycle[0]];
                const auto& b = blocked[cycle[1]];
                if (!a.can_replace_tail || !b.can_replace_tail ||
                    a.candidate.mission->map_id != b.candidate.mission->map_id) continue;
                const auto* graph = maps_.find(a.candidate.mission->map_id);
                const auto* timed = maps_.timed_detour(graph->map_id);
                if (!passages) passages.emplace(traffic_passages(active));
                const auto request = [&](const BlockedGrant& wait) {
                    const auto* mission = wait.candidate.mission;
                    std::optional<std::uint32_t> next_goal;
                    if (a.opposing_stop || b.opposing_stop) {
                        const auto& plan = *wait.candidate.plan;
                        const auto next = next_moving_step(plan, wait.candidate.step);
                        if (next < plan.routes.size())
                            next_goal = graph->find_node(plan.routes[next].back()).value();
                    }
                    return traffic::DeadlockRequest{traffic_routes_.at(mission->robot_id), wait.goal,
                        mission->priority, wait.candidate.rank.wait_ms, [&, mission](auto node) {
                            return !timed->grant_window.inside_corridor(node) &&
                                passages->can_wait(mission->map_id, graph->nodes[node].id, mission->robot_id);
                        }, next_goal};
                };
                const auto ids = std::minmax(a.candidate.mission->robot_id, b.candidate.mission->robot_id);
                if (!deadlock_retry_.try_emplace({ids.first, ids.second}, tick + std::chrono::seconds(2)).second)
                    continue;

                searched = true;
                const auto planning_started = traffic::GrantClock::now();
                const std::array pair{request(a), request(b)};
                const auto move = traffic::plan_deadlock_move(*graph, maps_.default_speed(), traffic_gate_,
                                                            occupants, held, pair);
                if (!move) continue;
                const auto& selected = blocked[cycle[move->participant]].candidate;
                const auto decision = traffic::grant_decision(
                    traffic::GrantKind::Deadlock, planning_started, selected.rank.wait_ms,
                    selected.step_attempt, selected.plan->grant_block.sample());
                if (queue_detour(*selected.mission, *selected.plan, selected.step, *graph,
                                 pair[move->participant].base, move->route, move->grant_edges, decision)) {
                    detour_waits_.erase(selected.mission->id);
                    spdlog::info("[traffic] mission {}: reserved deadlock maneuver to {}", selected.mission->id,
                                 graph->nodes[traffic_routes_.at(selected.mission->robot_id).nodes.back()].id);
                }
            }

            publish_waits();
            constexpr std::uint64_t warning_after = 10'000;
            std::vector<AlarmEngine::TrafficWarning> warnings;
            for (std::size_t i = 0; i < blocked.size(); ++i) {
                const auto& item = blocked[i];
                const auto& candidate = item.candidate;
                const auto& mission = *candidate.mission;
                if (extensions_.contains(mission.id)) continue;
                const auto& owner = *inventory.at(dependencies[i].blocker);
                const bool prolonged = candidate.rank.wait_ms >= warning_after;
                const bool parked = owner.stationary && !owner.has_mission;
                warnings.push_back({mission.id, mission.robot_id,
                    std::format("{} at {}: {}{}", mission.robot_id,
                                candidate.plan->progress[candidate.step].last_node_id(),
                                cyclic[i] ? "mutual wait; " : "", item.reason),
                    prolonged && (parked || cyclic[i])});
            }
            traffic_alarms_->set_traffic_warnings(warnings);
        } catch (const std::exception& error) {
            continuity = {};
            traffic_fault_ = true;

            if (traffic_error_ != error.what()) {
                traffic_error_ = error.what();

                spdlog::error(
                    "[traffic] movement grants blocked: {}",
                    traffic_error_);
            }
        }
    }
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
            discard_unstaged_detour(*mission, pending->second.request());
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

    // Предыдущие шаги сверка уже признала завершёнными. Прежний резерв убираем
    // только если он относится к одному из этих шагов и совпадает с журналом.
    auto old = traffic_routes_.find(mission.robot_id);
    decltype(traffic_routes_)::node_type previous;
    if (old != traffic_routes_.end()) {
        const auto& held = old->second;
        for (int i = 0; i < *step; ++i) {
            const auto& saved = authority.steps[i].base;
            if (held.key != saved.key) continue;
            if (held.map != saved.map || held.version != saved.version ||
                held.nodes.size() > saved.nodes.size() || held.edges.size() > saved.edges.size() ||
                !std::equal(held.nodes.begin(), held.nodes.end(), saved.nodes.begin()) ||
                !std::equal(held.edges.begin(), held.edges.end(), saved.edges.begin())) return false;
            previous = traffic_routes_.extract(old);
            break;
        }
    }
    try {
        track_traffic(mission, plan, static_cast<std::size_t>(*step));
        return true;
    } catch (const std::exception& error) {
        if (!previous.empty()) traffic_routes_.insert(std::move(previous));
        spdlog::warn("[journal] cannot restore mission {}: {}", mission.id, error.what());
        return false;
    } catch (...) {
        if (!previous.empty()) traffic_routes_.insert(std::move(previous));
        throw;
    }
}
