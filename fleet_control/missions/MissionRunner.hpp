#ifndef FLEETMANAGERSYSTEM_MISSIONRUNNER_HPP
#define FLEETMANAGERSYSTEM_MISSIONRUNNER_HPP

#pragma once

#include <boost/asio/awaitable.hpp>
#include <boost/asio/io_context.hpp>
#include <boost/asio/steady_timer.hpp>
#include <chrono>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

#include "maps/MapStore.hpp"
#include "missions/MissionStore.hpp"
#include "missions/WorkPoint.hpp"
#include "missions/RouteParts.hpp"
#include "missions/RecoveryAssessment.hpp"
#include "missions/ExecutionRecovery.hpp"
#include "missions/RecoveryInventoryCache.hpp"
#include "missions/BaseApplication.hpp"
#include "missions/DispatchCheck.hpp"
#include "missions/PassTrace.hpp"
#include "missions/TrafficWakeup.hpp"
#include "missions/ControlCommandJournal.hpp"
#include "services/Services.hpp"
#include "fleet/AvailabilityTracker.hpp"
#include "traffic/FixedRouteGate.hpp"
#include "traffic/DeadlockPlanner.hpp"
#include "traffic/FirstPassage.hpp"
#include "traffic/GroupDetour.hpp"
#include "traffic/AssignmentTraffic.hpp"
#include "traffic/GrantWait.hpp"
#include "traffic/TrafficSnapshot.hpp"
#include "missions/PassageOrder.hpp"
#include "missions/BaseWait.hpp"
#include "traffic/ForkReview.hpp"
#include "traffic/TrafficPassages.hpp"
#include "traffic/JointPassage.hpp"
#include "traffic/JointBase.hpp"
#include "traffic/RouteReview.hpp"
#include "missions/following/FollowingReview.hpp"
#include "missions/QueueWait.hpp"
#include "missions/MoveObservation.hpp"
#include "missions/YieldPlanner.hpp"

class AlarmEngine;
namespace traffic { class PassHistory; struct ExitReview; struct ExitConfirmation; }
namespace assignment { struct StartForecast; class CandidateEvaluator; }

// Исполнение миссий (M-3c): назначенную миссию — в dispatch, статусы из dispatch — в документ миссии.
//
// Для каждого шага dispatch получает маршрут. Движение ограничивает выданная base.
// Движущийся робот участвует только в расчёте подходов.
class MissionRunner {
public:
    MissionRunner(asio::io_context& io_context, Services& services, MissionStore& missions, MapStore& maps);

    void start();   // стрим статусов миссий из dispatch и проверка затянувшихся
    void stop();

    void configure_trace(const std::string& missions);
    void configure_traffic(AvailabilityTracker& availability, AlarmEngine& alarms);
    void on_traffic_state(const fms::v1::RobotStatus* before, const fms::v1::RobotStatus& after);
    std::function<void()> on_checkpoint_jobs_drained;
    std::function<void()> on_work_point_change;
    bool traffic_ready() const;
    bool recovery_assignment_ready() const;
    static bool recovery_move(const Mission& mission);

    struct Assessment {
        traffic::GateResult route;
        std::string instance;
        std::uint64_t revision = 0;
        traffic::ProtectedRoute proposed;
    };
    Assessment assess_route(const std::string& mission_id, const std::string& robot_id);

    bool try_map_edit(const std::string& map);

    void end_map_edit(const std::string& map);

    std::optional<ExtensionCommand::State> extension_state(const std::string& mission_id) const;

    traffic::AssignmentTraffic assignment_traffic(const Graph& graph) const;
    // Ссылки на маршруты и защищённые выезды действуют только внутри visit.
    bool with_assignment_candidates(const Graph&, const traffic::AssignmentTraffic&,
        const std::function<void(const assignment::CandidateEvaluator&)>& visit);
    bool work_point_assignment(const Mission& mission, const Graph& graph, const std::string& robot,
                               std::uint32_t from, std::optional<routing::Route>* follow_up = nullptr,
                               bool require_exit = false);
    bool transit_yield_current(const Mission& move);
    std::optional<routing::Route> transit_yield_route(const Mission& move, const Graph& graph,
                                                     const std::string& robot, std::uint32_t from);
    std::optional<yielding::Request> point_departure();
    bool waiting_for_point_departure() const { return waiting_for_point_departure_; }

    bool allows_local_start(const Graph& graph, routing::Router& router,
                            const assignment::StartForecast& plan);

    struct InitialRoute {
        std::uint32_t map_version;
        routing::Route path;
        bool traffic_detour = false;
        bool require_exit = false;
    };

    // Передаём выбранный при назначении путь до первого шага в AddMission.
    void start_mission(Mission& mission, const std::string& start_node, bool scoped = false,
                       std::optional<InitialRoute> initial = std::nullopt);

    // Отменить начатую миссию: сохраняем CANCELING до RPC.
    // Намерение отмены сохраняется; NOT_FOUND не доказывает отмену.
    asio::awaitable<grpc::Status> cancel(const std::string& mission_id);

    // Оценка для очереди. Не меняет состояние миссий и не создаёт резервов.
    struct Finishing {
        std::string robot_id;
        std::uint32_t end_node;
        double edge_seconds;
    };
    enum class ForecastScope { Missions, IncludeYields };
    std::vector<Finishing> finishing_moves(const Graph& graph, routing::Router& router,
                                          ForecastScope scope = ForecastScope::Missions) const;

    // c2. Маршруты роботов для UI (GET /routes): что осталось проехать по текущему шагу и цели шагов
    struct RobotRoute {
        std::string progress_source = "last_known";
        std::string robot_id;
        std::string map_id;
        std::string mission_id;
        int step_index = 0;

        // Оставшаяся разрешённая часть пути.
        std::vector<std::string> nodes;
        std::vector<std::string> edges;

        // Ещё не разрешённая часть пути.
        std::vector<std::string> planned_nodes;
        std::vector<std::string> planned_edges;

        std::vector<std::string> goals;
        std::string next_mission_id;
    };
    std::vector<RobotRoute> routes(const std::string& map_id);   // map_id "" — все карты

private:
    bool traffic_ready(std::string_view planning_mission) const;
    bool traffic_inputs_ready(std::string_view planning_mission) const;
    using StreamRPC = agrpc::ClientRPC<&fms::dispatch::v1::FleetDispatch::Stub::PrepareAsyncStreamMissionStatus>;

    // Маршрут отправленной миссии
    struct Plan {
        std::uint32_t traffic_version = 0;
        // Живёт от постановки записи до установки пути по подтверждённому прогрессу.
        ControlCommandJournal::Handle tail_write;
        std::vector<fms::database::v1::ControlCommandRecord> restored_commands;
        struct Assessment { Mission request; recovery_assessment::LocalEvidence evidence; };
        mutable std::optional<Assessment> assessment;
        std::string status_instance;
        std::vector<std::uint32_t> step_attempts;
        std::vector<std::vector<std::string>> routes;   // узлы маршрута каждого шага (nodeId)
        std::vector<std::vector<std::string>> edges;    // рёбра маршрута каждого шага (edgeId), для UI
        std::vector<bool> traffic_detours;              // На этих шагах пересматриваем объезд ещё на ходу.
        traffic::RouteReview route_review;
        traffic::FollowingReview following_review;
        std::optional<traffic::QueueWait> queue_wait;
        std::vector<std::string> planned_nodes;
        std::vector<std::string> planned_edges;
        std::vector<double> seconds;                     // время каждого шага по графу
        std::string last_node;                           // где робот сейчас (из стрима)
        std::vector<fms::v1::MoveProgress> progress;
        traffic::GrantWait grant_wait;
        std::optional<traffic::DetourReview> detour_review;
        std::optional<traffic::ForkReview> fork_review;
        traffic::GrantBlockWindow grant_block;
        traffic::BaseWait base_wait;
        work_point::ApproachArrival point_arrival;
        std::optional<traffic::ServiceTurn> service_turn; // Выбор для следующего шага, без резерва.
        std::string stop_wait_reason;
        yielding::YieldPlanner yields;
        traffic::TransitStart transit_start;

        traffic::GrantWait::Position boundary_position(std::size_t step) const {
            const auto attempt = step < step_attempts.size() ? step_attempts[step] : 0;
            return {step, attempt, progress.at(step).last_node_index()};
        }
    };
    struct TrafficRound;
    struct GrantRequest;
    struct GrantRoute;
    struct GrantWindowCheck;
    void cancel_transit(const std::string& id);
    struct PassageCheck;
    struct TurnPass;
    struct BlockedGrant;
    void resolve_waits(const TurnPass&, std::span<const BlockedGrant>, traffic::GrantTime tick);
    void try_maneuver(const TurnPass&, const BlockedGrant&, const BlockedGrant&, bool check_next_goal);
    struct FirstGrant;
    struct DepartureReview;
    struct Crossing;
    struct PendingGrant;
    struct PassageRanking;
    struct PassageQueue;
    struct ProposalReview;
    struct GrantCandidate {
        Mission* mission;
        Plan* plan;
        std::size_t step;
        std::uint32_t step_attempt;
        traffic::GrantRank rank;
        std::int64_t assigned_at;
        traffic::StepSnapshot progress_at_start{};
    };
    traffic::GroupTurn::Next review_turn(const TurnPass&, const std::string&, traffic::GroupTurn&);
    void record_turn(const TurnPass&, const traffic::GroupTurn&, const GrantCandidate& owner,
                     const GrantCandidate& first, const traffic::AppliedBase&);
    bool try_turn_branch(const TurnPass&, const traffic::GroupTurn&, const GrantCandidate&, const Graph&,
                         const traffic::GrantWindow&);
    bool awaiting_exit(const traffic::ExitConfirmation&, const GrantCandidate&, const traffic::ExitReview&,
                       const std::function<bool(std::uint32_t)>& can_wait,
                       const std::function<bool(const traffic::ProtectedRoute&)>& clear_after);
    using WaitingGoals = std::multimap<std::pair<std::string_view, std::string_view>, const GrantCandidate*>;
    struct RequestIndex {
        // Адреса в waiting_goals относятся только к исходному списку заявок.
        RequestIndex() = default;
        RequestIndex(const RequestIndex&) = delete;
        RequestIndex(RequestIndex&&) = default;

        traffic::IntersectionRequests intersections;
        WaitingGoals waiting_goals;
    };
    using OpposingKey = std::tuple<std::string_view, std::string_view, std::string_view>;
    using OpposingRequests = std::multimap<OpposingKey, GrantCandidate>;
    // Данные одного синхронного расчёта. Индекс ссылается на элементы ordered.
    struct TrafficPass {
        std::vector<const Mission*> transit_moves;
        traffic::TrafficSnapshot snapshot;
        traffic::GrantWait::Clock::time_point tick;
        std::vector<GrantCandidate> ordered;
        RequestIndex requests;
        OpposingRequests opposing;
    };
    struct OpposingLane {
        bool shared = false;
        const GrantCandidate* peer = nullptr;
    };
    struct IntersectionProposal {
        traffic::IntersectionApproach route;
        std::size_t junction;
        std::size_t wait_at;
        std::span<const std::uint32_t> detour;
        bool following_merge = false;
    };
    struct IntersectionDecision {
        traffic::IntersectionOrder order;
        // Следующий шаг может быть известен до подтверждения. Тогда выбираем только порядок.
        std::optional<traffic::ProtectedRoute> route;
        traffic::GrantTime started;
    };
    // Следующая миссия робота
    struct Next {
        std::string mission_id;
        int64_t deadline_ms = 0;   // текущая не закончилась к этому времени — следующую обратно в очередь
    };

    asio::awaitable<void> send(std::string mission_id, std::string start_node, bool scoped, std::optional<InitialRoute> initial);
    bool queue_recovery_extension(const Mission& mission);
    Assessment assess_motion(const std::string& id, const std::string& robot, bool pending_add,
                             const fms::dispatch::v1::ExtendMissionRequest* pending_extend);
    void interrupt_base_waits();
    asio::awaitable<void> watch_dispatch();
    asio::awaitable<void> overdue_loop();
    using RecoveryCommands = std::vector<fms::database::v1::ControlCommandRecord>;
    struct PendingHandoff;
    struct CheckpointJob {
        std::shared_ptr<PendingHandoff> handoff;
        std::uint64_t epoch = 0;
        std::uint64_t version = 0;
        std::chrono::milliseconds delay{200};
        std::chrono::steady_clock::time_point due{};
        bool busy = false;
        std::string last_command;
        std::uint64_t proof_epoch = 0;
        std::uint64_t proof_source_epoch = 0;
        std::optional<recovery_assessment::LocalEvidence> assessment;
        std::optional<execution_recovery::ObservedMove> observed;
        std::uint64_t observed_revision = 0;
        std::uint64_t observed_source = 0;
        std::uint64_t observed_epoch = 0;
        std::chrono::steady_clock::time_point observed_until{};
    };
    using Job = std::shared_ptr<CheckpointJob>;
    void queue_checkpoint(const std::string& id);
    asio::awaitable<void> observe_checkpoint(const std::string& id, const Job& job,
        std::uint64_t epoch, const execution_recovery::Checkpoint& cp, const RecoveryCommands& journal,
        const execution_recovery::Authority& authority);
    const execution_recovery::ObservedMove* scoped_progress(const Mission& mission) const;
    bool checkpoint_current(const std::string& id, const Job& job, std::uint64_t epoch) const;
    asio::awaitable<void> checkpoint_loop();
    asio::awaitable<void> recover_checkpoint(std::string id, Job job, std::uint64_t epoch);
    asio::awaitable<void> handoff_checkpoint(std::string id, Job job, std::uint64_t epoch);
    asio::awaitable<void> restore(std::string mission_id, Job job = {}, std::uint64_t epoch = 0,
                                  RecoveryCommands commands = {},
                                  std::optional<execution_recovery::Authority> authority = std::nullopt);
    void request_restore(const std::string& mission_id);
    asio::awaitable<void> restore_loop();
    asio::awaitable<void> uncertain_loop();
    asio::awaitable<void> extension_loop();
    asio::awaitable<void> send_extension(const std::string& id);
    void schedule_extension(const std::string& id, ExtensionSchedule::Time due);
    struct BaseAdmission;
    struct BaseDispatch;
    static void fill_scope(fms::dispatch::v1::MotionScope&, const Assessment&, const std::string& robot,
                           std::uint32_t attempt, std::uint64_t robot_epoch);
    traffic::BaseResult queue_base(traffic::BaseGrant, traffic::GrantDecision,
                                   const traffic::BaseLimits&, traffic::PassReservations*);
    traffic::BaseResult try_queue_base(traffic::BaseGrant&, traffic::GrantDecision,
                                       const traffic::BaseLimits&, traffic::PassReservations*,
                                       traffic::replay::BaseCheck& refusal);
    bool at_tail_boundary(const Mission& mission, const Plan& plan, std::size_t step,
                          const Graph& graph) const;
    traffic::ForkReview::Peer fork_peer(const Graph& graph, const traffic::ProtectedRoute& peer,
                                        std::int64_t now) const;
    std::optional<traffic::MoveObservation> observe_move(const GrantCandidate&, std::int64_t now) const;
    traffic::DetourObservation detour_observation(
        const Graph& graph, const traffic::ProtectedRoute& base,
        const traffic::TrafficForecast& forecast, std::int64_t wall_now,
        traffic::Time max_sample_age = traffic::DetourTiming::limits.max_sample_age,
        const traffic::DetourReview* review = nullptr) const;
    traffic::DispatchCheck check_detour(const Mission& mission, const Plan& plan,
                      const fms::dispatch::v1::ExtendMissionRequest& request) const;
    std::vector<const Mission*> sync_traffic_bases(std::span<Mission* const> active);
    std::vector<GrantCandidate> grant_candidates(
        std::span<Mission* const> active, traffic::GrantWait::Clock::time_point tick);
    std::map<std::string, traffic::JointApproach> begin_traffic_pass(
        std::span<Mission* const> active, traffic::PassHistory& history, bool early);
    const fms::v1::RobotStatus* live_traffic_state(const std::string& robot) const;
    void recover_traffic_pass(std::span<Mission* const> active, std::int64_t now);
    TrafficPass prepare_traffic_pass(std::span<Mission* const> active, std::int64_t now,
                                     traffic::PassHistory& history);
    void publish_waits(std::span<const GrantCandidate> ordered) const;
    void watch_extension(const GrantCandidate& leader, const traffic::ProtectedRoute& before,
                         const traffic::AppliedBase& issued, traffic::PassHistory& history);
    static RequestIndex index_requests(std::span<const GrantCandidate> ordered);
    traffic::TrafficPassages traffic_passages(std::span<Mission* const> active) const;
    bool ready_to_cross(const Mission& mission, const Plan& plan, std::size_t step,
                        const Graph& graph, const traffic::ProtectedRoute& base) const;
    bool stopped_for_passage(const Mission& mission, const Plan& plan, std::size_t step,
                             const Graph& graph, const traffic::ProtectedRoute& base,
                             const fms::v1::RobotStatus& robot) const;
    OpposingRequests opposing_requests(std::span<Mission* const> active,
                                       std::span<const GrantCandidate> ordered);
    static OpposingLane opposing_lane(const OpposingRequests& requests, std::string_view map,
                                      std::string_view from, std::string_view to, std::string_view robot);
    static bool at_opposing_entry(const OpposingRequests& requests, const Mission& mission,
                                  std::span<const std::string> path);
    bool has_ready_opposing(const Graph& graph, const Mission& mission, const OpposingRequests& requests,
                            std::span<const std::uint32_t> path, std::int64_t now,
                            std::vector<traffic::ReadyPassage>* group = nullptr) const;
    bool with_passage_routes(const Graph&, const OpposingRequests&,
        const std::map<std::string_view, const GrantCandidate*>&,
        const std::function<bool(std::span<const traffic::PassageRoute>)>& visit) const;
    static traffic::ProtectedRoute requested_path(const Graph&, const GrantCandidate&,
                                                  const traffic::ProtectedRoute&);
    struct GroupPassage {
        bool first;
        std::size_t edge_limit;
        std::string_view lead_robot;
        traffic::GrantWindow::PassageEdges shared{}; // Встречные рёбра при выдаче до проверенного выхода.
        // Если рассматривается объезд, победитель на основном маршруте должен
        // получить выбранный выход по тому же снимку, где сравнили обе заявки.
        struct PeerGrant {
            GrantCandidate candidate;
            traffic::ProtectedRoute route;
            traffic::GrantWindow::PassageEdges shared;
        };
        std::optional<PeerGrant> peer{};
        struct MergeGrant { PeerGrant lead; traffic::MergeApproach approach; };
        std::optional<MergeGrant> merge{};
        struct JointGrant {
            GrantCandidate peer;
            traffic::JointPassage paths;
            bool ready;
        };
        std::optional<JointGrant> joint{};
        // Первая встречная заявка без выбранного лидера, только на текущем шаге.
        std::optional<std::size_t> contested_edge{};
        // Проверенное место перед въездом. Само по себе не даёт разрешения ехать.
        std::optional<std::uint32_t> peer_stop{};
        std::optional<traffic::DepartureOrder> order{};
        bool retained_order = false;
    };
    struct GroupResult {
        bool finished = false;
        std::string_view approach_after{};
    };
    struct Yield {
        std::size_t stop;
        std::size_t junction;
        bool following_merge;
    };
    std::optional<GroupPassage> choose_group(const FirstGrant&, const traffic::GateResult* detour = nullptr);
    traffic::passage::Lead select_lead(const TurnPass&, const GroupPassage&, bool detour_exit) const;
    GroupResult apply_group(const FirstGrant&, GroupPassage&, const routing::Route* detour,
                            std::size_t edges, traffic::GrantWindow::PassageEdges shared, bool group_exit);
    void grant_merge_approach(const FirstGrant&, const routing::Route&, const GroupPassage::MergeGrant&);
    std::optional<Yield> check_crossings(const Crossing&);
    const GrantCandidate* crossing_peer(const Crossing&, std::size_t junction, bool following_merge) const;
    std::optional<Yield> try_crossing(const Crossing&, std::size_t junction);
    std::optional<Yield> apply_crossing(const Crossing&, const GrantCandidate&, const IntersectionProposal&,
                                        IntersectionDecision);
    std::optional<GroupPassage> opposing_group(
        const Graph& graph, const traffic::TimedDetourPlanner& planner, const GrantCandidate& candidate,
        const OpposingRequests& opposing, const traffic::TrafficPassages& passages,
        const traffic::PassReservations& reservations, std::int64_t now,
        const traffic::IssuedDepartures& issued,
        const routing::Route* detour = nullptr, std::size_t detour_clear = 0);
    std::optional<GroupPassage> early_passage(
        const Graph& graph, const traffic::TimedDetourPlanner& planner, const GrantCandidate& candidate,
        const traffic::IntersectionApproach& route, std::size_t clear, const traffic::TrafficPassages& passages,
        std::span<const traffic::TrafficOccupant> occupants, std::span<const traffic::ProtectedRoute> held,
        const OpposingRequests& opposing, const std::function<bool(std::size_t)>& safe_stop, std::int64_t now);
    bool clears_before_next_step(const Graph& graph, const traffic::TimedDetourPlanner& planner,
                                 const GrantCandidate& peer, std::span<const std::uint32_t> edges,
                                 std::int64_t now) const;
    struct Arrival {
        std::size_t issued;
        traffic::Time to_boundary;
        bool defer;
    };
    std::optional<traffic::Time> stopped_approach_time(const Graph&, const GrantCandidate&,
        const traffic::ProtectedRoute&, std::size_t current_step, std::int64_t now) const;
    std::optional<Arrival> intersection_arrival(const Crossing&, const GrantCandidate&, bool following_merge,
                                                std::int64_t now) const;
    std::optional<traffic::ProtectedRoute> intersection_exit(const Crossing&, const GrantCandidate&,
        const IntersectionProposal&, const traffic::IntersectionApproach&, std::size_t issued, std::size_t stop);
    std::optional<IntersectionDecision> propose_intersection_first(
        const Crossing&, const GrantCandidate&, const IntersectionProposal&, std::int64_t now);
    std::optional<std::vector<traffic::IntersectionDependency>> intersection_dependencies(
        const Graph& graph, const traffic::GrantWindow& window,
        const GrantCandidate& first, const GrantCandidate& peer,
        const IntersectionProposal& proposal, const WaitingGoals& waiting_goals,
        std::span<const traffic::TrafficOccupant> occupants, std::span<const traffic::ProtectedRoute> held);
    traffic::DispatchCheck check_reserved_route(const Graph& graph, const traffic::ProtectedRoute& base) const;
    bool with_joint_exits(const Graph& graph, const std::string& robot,
        const std::function<bool(routing::Router&, std::span<const traffic::TrafficOccupant>,
                                 std::span<const traffic::RequiredDeparture>)>& check,
        std::span<const std::string> guards = {});
    traffic::DispatchCheck check_joint_grant(const Mission& mission, const ExtensionCommand& command);
    static bool can_replan_actions(const nlohmann::json& actions);
    static std::size_t next_moving_step(const Plan& plan, std::size_t step);
    static bool reaches_step_end(const Plan& plan, std::size_t step, const traffic::ProtectedRoute& base,
                                 const fms::dispatch::v1::ExtendMissionRequest* extension = nullptr);
    enum class PointCheck { Normal, Rolling };
    struct StopReview {
        std::optional<traffic::ServiceTurn> turn;
        traffic::DispatchCheck check{"stop_context"};
    };
    bool stop_admitted(const Mission& mission, Plan& plan, std::size_t step,
                       std::uint32_t position, bool finishes_step, bool log_denial = true,
                       StopReview* review = nullptr, PointCheck check = PointCheck::Normal);
    std::vector<std::uint32_t> terminal_stops(
        const Graph& graph, std::span<const traffic::TrafficOccupant> fleet) const;
    const fms::v1::RobotStatus* confirmed_boundary(const Mission& mission, const Plan& plan,
                                                  std::size_t step, const Graph& graph) const;
    void observe_point_arrival(const Mission& mission, Plan& plan, std::size_t step) const;
    work_point::QueuePosition point_queue_position(const Mission& mission, std::size_t step) const;
    work_point::QueueChoice point_queue(const Mission& mission, std::size_t step,
                                        std::span<Mission* const> active) const;
    bool rolling_point_entry(const Graph& graph, const Mission& mission, std::size_t step,
                             std::span<Mission* const> active) const;
    bool point_entry(const Mission& mission, const Plan& plan, std::size_t step, bool issued,
                     PointCheck check = PointCheck::Normal);
    struct DepartureProtection {
        std::vector<std::uint32_t> goals;
        std::vector<traffic::ParkingContinuation> exits;
        std::vector<traffic::TransitPassage> passages;
    };
    DepartureProtection departure_protection(const Graph& graph, std::span<Mission* const> active,
                                             std::string_view departing_robot, bool record_passages = false) const;
    bool departure_stop_free(const Graph& graph, std::string_view robot, std::uint32_t node,
        std::span<Mission* const> active, std::optional<traffic::TrafficPassages>& passages,
        std::string_view starting = {}) const;
    std::optional<traffic::RequiredDeparture> required_departure(
        const Graph& graph, const Mission& mission, const Plan& plan, std::size_t step,
        std::span<Mission* const> active, std::span<const std::uint32_t> parked,
        DepartureProtection& protection, std::optional<traffic::TrafficPassages>& passages);
    std::optional<routing::Route> point_departure_path(const Graph& graph, std::uint32_t from, const std::string& robot,
        std::span<Mission* const> active, std::span<const traffic::TrafficOccupant> occupants,
        std::optional<std::uint32_t> destination = {}, const Mission* guest = nullptr);
    const traffic::ProtectedRoute* confirmed_transit_base(const Mission& move) const;
    std::optional<traffic::TransitClearance> transit_clearance(
        const GrantCandidate& candidate, const Graph& graph, const traffic::ProtectedRoute& current,
        std::span<const Mission* const> moves, std::int64_t now, std::chrono::steady_clock::time_point tick);
    std::vector<std::string> yield_candidates(const Graph&, std::span<Mission* const>,
                                               const yielding::YieldPlanner&) const;
    void start_transit_yield(yielding::YieldPlanner&, yielding::Request, std::int64_t now_ms,
                             const traffic::TransitYield&, double direct_seconds);
    bool try_transit_yield(const GrantCandidate& candidate, const Graph& graph,
        std::span<Mission* const> active, std::span<const traffic::TrafficOccupant> occupants,
        std::span<const traffic::ProtectedRoute> held, const traffic::ProtectedRoute& wanted,
        const traffic::GateResult& allowed, std::int64_t now, bool& searched);
    asio::awaitable<void> save_transit_yield(Mission move);
    asio::awaitable<void> cancel_stale_transit_yield(std::string id);
    bool point_ready(const Mission& mission, std::size_t step);
    bool drop_departed(const Mission& mission, const Graph& graph, std::size_t step);
    const Mission* drop_document(const std::string& id);
    void refresh_drop_documents(std::span<Mission* const> active);
    asio::awaitable<void> read_drop_document(std::string id);

    void observe_extension(const fms::v1::MissionStatus& status);

    bool update_plan(Plan& plan, const fms::v1::MissionStatus& status,
                     const ExtensionCommand* extension = nullptr);

    void on_update(const fms::dispatch::v1::MissionStatusUpdate& update);
    void reconcile(const fms::dispatch::v1::MissionSnapshot& snapshot);

    // Миссия для dispatch. nullopt и why — маршрута нет
    std::optional<fms::v1::Mission> build(const Mission& mission, const std::string& start_node, std::string& why,
                                         const InitialRoute* initial, const routing::Route* follow_up);
    static void copy_status(Mission& mission, const fms::v1::MissionStatus& status);
    void apply(Mission& mission, const fms::v1::MissionStatus& status, std::uint64_t final_version = 0);   // статус из dispatch → документ
    void back_to_queue(Mission& mission, const std::string& why);
    // why — причина для истории (c3): нужна, когда нет error (отмена оператором)
    void finish(Mission& mission, const std::string& state, std::optional<MissionError> error,
                const std::string& why = "");
    // Текущая миссия робота закончилась: следующую — в dispatch (completed) или обратно в очередь
    void release_next(const std::string& robot_id, bool completed, const std::string& end_node);
    bool is_next(const std::string& mission_id) const;

    asio::io_context& io_context_;
    Services& services_;
    MissionStore& missions_;
    MapStore& maps_;
    std::set<std::string> sending_;          // AddMission в пути: сверка не должна вернуть их в очередь
    std::map<std::string, Plan> plans_;      // миссия → маршрут; есть у отправленных в dispatch
    // Пока маршрута нет, сохраняем последний статус из стрима.
    // GetMission не должен заменить его более старым статусом.
    std::map<std::string, fms::v1::MissionStatus> waiting_plans_;

    // Не запускаем несколько GetMission одновременно для одной миссии.
    std::set<std::string> restoring_;
    std::map<std::string, Next> next_;       // робот → его следующая миссия (c1b)
    StreamRPC* stream_ = nullptr;            // текущий стрим — stop() его прерывает
    asio::steady_timer reconnect_timer_;
    asio::steady_timer overdue_timer_;
    asio::steady_timer restore_timer_;
    std::set<std::string> uncertain_;
    asio::steady_timer uncertain_timer_;
    traffic::BaseManager base_manager_;
    traffic::replay::PassTrace pass_trace_;
    // Только чтение. В обеих таблицах видны изменения текущего прохода.
    const traffic::BaseManager::Commands& extensions_ = base_manager_.commands();
    const traffic::BaseManager::Routes& traffic_routes_ = base_manager_.routes();
    asio::steady_timer extension_timer_;

    void track_traffic(const Mission&, const Plan&, std::size_t step, traffic::BaseManager::History completed = {});

    using Wake = traffic::TrafficWakeup;
    bool wake_traffic(Wake::Cause cause);
    bool paired_move(const Mission& mission) const;
    void arm_traffic_timer();
    asio::awaitable<void> traffic_loop();

    AvailabilityTracker* traffic_availability_ = nullptr;
    AlarmEngine* traffic_alarms_ = nullptr;
    traffic::DeadlockPlanner deadlocks_;
    bool traffic_snapshot_ = false;
    std::string mission_stream_instance_;
    std::uint64_t mission_stream_epoch_ = 0;
    bool traffic_fault_ = false;

    std::string traffic_error_;
    std::set<std::string> traffic_editing_;
    std::map<std::string, std::string> traffic_wait_reason_;
    std::map<std::string, traffic::DetourWait> detour_waits_;
    traffic::JointCycle joint_cycle_;
    traffic::PassageOrder passage_order_;
    traffic::TrafficWakeup traffic_wakeup_;
    std::map<std::string, Mission> drop_documents_;
    std::map<std::string, std::chrono::steady_clock::time_point> drop_lookup_due_;
    std::set<std::string> drop_lookups_;
    bool waiting_for_point_departure_ = false;
    bool creating_transit_yield_ = false;

    traffic::FixedRouteGate traffic_gate_;
    asio::steady_timer traffic_timer_;


    ControlCommandJournal::Handle stage_command(const std::string& id, fms::database::v1::ControlCommandKind kind, const std::string& payload, const std::string& move_id = {},std::uint32_t revision = 0);

    asio::awaitable<grpc::Status> journaled_cancel(std::string id, std::string reason = "canceled by operator");
    asio::awaitable<void> journal_startup();

    bool restore_journal_base(Mission& mission, Plan& plan, const fms::v1::Mission& effective,
                              const fms::v1::MissionStatus& status, const execution_recovery::Authority& authority);

    std::map<std::string, Job> checkpoint_jobs_;
    asio::steady_timer checkpoint_timer_;
    std::size_t checkpoint_inflight_ = 0;

    using Inventory = fms::dispatch::v1::GetRecoveryInventoryResponse;
    asio::awaitable<void> inventory_loop();
    const Inventory* current_inventory() const;
    void invalidate_inventory();
    void wake_inventory_if_idle();
    std::optional<recovery_assessment::Local> assessment_evidence(const std::string& pending_add = {}) const;

    asio::steady_timer inventory_timer_{io_context_};
    recovery_assessment::InventoryCache inventory_cache_;
    std::uint64_t assessment_source_epoch_ = 0;
    bool inventory_idle_ = false;
    std::chrono::steady_clock::time_point inventory_next_read_{};

    std::uint32_t journal_attempt(const std::string& id) const;

    ControlCommandJournal command_journal_;
    std::map<std::string, std::uint32_t> journal_attempts_;
    std::set<std::string> add_rpc_started_;
    std::set<std::string> local_adds_;
    asio::steady_timer journal_timer_;
    bool journal_loaded_ = false;

    bool stopped_ = false;
};

#endif //FLEETMANAGERSYSTEM_MISSIONRUNNER_HPP
