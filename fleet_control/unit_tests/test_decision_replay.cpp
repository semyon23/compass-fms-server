#include "LinkedFrame.hpp"
#include "FollowingScene.hpp"
#include "ReplayScene.hpp"
#include "QueueReplay.hpp"
#include "fleet/Availability.hpp"
#include "assignment/ReadyAllocation.hpp"
#include "assignment/StartForecast.hpp"
#include "missions/FinishingMove.hpp"
#include "missions/following/FollowingReview.hpp"
#include "traffic/RouteTail.hpp"
#include "traffic/GroupDetour.hpp"
#include "traffic/RouteAlternatives.hpp"
#include "traffic/RouteEvaluation.hpp"
#include "traffic/TurnRoutes.hpp"
#include "missions/ExitConfirmation.hpp"
#include "missions/GroupTurnPause.hpp"
#include "missions/PassageOrder.hpp"
#include "missions/PassHistory.hpp"
#include "traffic/ClearBeforeDetour.hpp"
#include "traffic/ForkReview.hpp"
#include "missions/WorkPoint.hpp"
#include "traffic/DecisionRecord.hpp"
#include "traffic/TrafficSnapshot.hpp"
#include "traffic/TrafficDecision.hpp"
#include "traffic/BaseBoundary.hpp"
#include "traffic/GroupPassage.hpp"
#include "traffic/EarlyPassage.hpp"
#include "traffic/ParkingExit.hpp"
#include "traffic/PointPassage.hpp"
#include "traffic/SideExit.hpp"
#include "traffic/JunctionApproach.hpp"
#include "traffic/WaitContinuity.hpp"
#include "traffic/JointPassage.hpp"
#include "traffic/admission/ProposalCheck.hpp"
#include "traffic/LinkedPassages.hpp"
#include "traffic/JointBase.hpp"
#include "traffic/MergeApproach.hpp"
#include "traffic/MergeOrder.hpp"
#include "traffic/StepIntent.hpp"
#include "traffic/TrafficPassages.hpp"
#include "traffic/TransitYield.hpp"
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <algorithm>
#include <array>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <format>
#include <set>
#include <string_view>

namespace {
using namespace traffic;
using replay::json;
using replay::Clock;
using replay::LinkedFrame;
using replay::read_map;
using replay::read_motion;

std::optional<DetourWait> read_detour_wait(const json& frame, Clock::time_point tick) {
    std::optional<DetourWait> wait;
    const auto& w = frame.at("prior_wait");
    if (!w.is_null()) {
        wait = DetourWait{w.at("route").get<std::string>(), w.at("blocker").get<std::string>(),
            w.at("base").get<std::string>(), w.at("reached").get<std::size_t>(),
            tick + std::chrono::milliseconds(w.at("left_ms").get<std::int64_t>()), w.at("reason").get<std::string>()};
        if (w.contains("blocker_order")) wait->blocker_order = w.at("blocker_order").get<DetourOrder>();
        if (w.contains("timed_path")) w.at("timed_path").get_to(wait->timed_path);
        wait->confirmed_exit = w.value("confirmed_exit", false);
        if (w.contains("queue")) wait->queue = w.at("queue").get<OpposingQueue>();
        wait->parallel_exit = w.value("parallel_exit", false);
        wait->fork_exit = w.value("fork_exit", false);
        if (w.contains("continuation_left_ms"))
            wait->continuation_deadline = tick + std::chrono::milliseconds(w.at("continuation_left_ms").get<Time>());
        if (const auto review = w.find("review"); review != w.end()) {
            wait->review = DetourStateReview{review->at("state_at_ms").get<Time>(),
                tick + std::chrono::milliseconds(review->at("left_ms").get<Time>()),
                review->value("awaiting_extension", false), review->value("awaiting_arrival", false),
                review->value("awaiting_step_start", false)};
        }
    }
    return wait;
}

// Повторяем проверку на том же снимке. Готовность встречной заявки
// не заменяем направлением движения владельца резерва.
void replay_request(const RouteRequest& request, const DetourTiming& timing, const json& frame) {
    const auto& chain = frame.at("following_chain");
    REQUIRE(chain.size() == 1);
    const auto& head = chain.front();
    const auto& row = frame.at("route_request");
    const bool release = head.value("final_update", false);
    const bool boundary = head.value("boundary_update", false);
    REQUIRE(row.at("owner") == head.at("key"));
    const bool extending = head.value("extending", false);
    const bool arriving = head.value("arriving", false);
    const bool sync = extending || arriving;
    const bool unknown = release || extending || boundary;
    REQUIRE(row.at("reason") == (boundary ? "boundary_sync" :
        release ? "release" : sync ? "crossing_sync" : "crossing"));
    const bool pending = extending && head.at("state") == "pending";
    REQUIRE(head.at("state") == (pending ? "pending" : unknown ? "out_of_sync" :
                                 arriving ? "stopped" : "moving"));
    REQUIRE(head.at("direction") == (unknown ? "unknown" : "other"));
    FollowingQueue::Link link{head.at("robot"), head.at("target"),
        pending ? FollowingQueue::State::Pending : unknown ? FollowingQueue::State::OutOfSync :
            arriving ? FollowingQueue::State::Stopped : FollowingQueue::State::Moving,
        unknown ? FollowingQueue::Direction::Unknown : FollowingQueue::Direction::Other,
        head.at("recheck_at"), head.at("occupied"), head.at("progress"), head.at("key"),
        head.at("free_edges"), head.at("revision"), head.at("has_exit")};
    link.final_update = release;
    link.boundary_update = boundary;
    link.extending = extending;
    link.arriving = arriving;
    std::vector<ReadyPassage> peers;
    if (row.contains("opposing"))
        for (const auto& peer : row.at("opposing")) peers.push_back({peer.get<ProtectedRoute>(), {}});
    REQUIRE(timing.ready_opposing);
    REQUIRE(timing.ready_opposing(std::span(request.path.nodes).subspan(request.path.reached)) == !peers.empty());
    const auto check = request.before_turn(link, timing, peers);
    REQUIRE(check.reason == (boundary ? RouteRequest::Reason::BoundarySync : release ? RouteRequest::Reason::Release :
                             sync ? RouteRequest::Reason::CrossingSync : RouteRequest::Reason::Crossing));
    REQUIRE(check.clearance_ms == row.at("clearance_ms"));
    REQUIRE(check.clear_after_exit == row.at("clear_after_exit"));
    const auto& result = frame.at("following_choice");
    if (boundary) {
        REQUIRE((result.at("action") == "sync" || result.at("action") == "unconfirmed"));
        REQUIRE(result.at("left_ms").get<Time>() <= DetourTiming::max_state_review);
        if (result.at("action") == "sync")
            REQUIRE(result.at("left_ms").get<Time>() <= frame.at("prior_wait").at("left_ms").get<Time>());
    } else REQUIRE(result.at("action") == (release || sync ? "sync" : "wait"));
    if (sync) REQUIRE(result.at("left_ms").get<Time>() <= DetourTiming::max_state_review);
    REQUIRE(result.at("advance_edges") == 0);
    if (release) REQUIRE(result.at("left_ms").get<Time>() <= frame.at("prior_wait").at("left_ms").get<Time>());
}

// До 20е.5б.1 все ответы без изменения варианта записывались как detour.
// Не интерпретируем их как подтверждённый выигрыш объезда.
bool following_changes_candidate(const json& row) {
    const auto& action = row.at("action");
    if (action == "wait" || action == "sync" || action == "approach" || action == "unconfirmed") return true;
    const bool known = action == "detour" || action == "not_applicable" ||
                       action == "out_of_sync" || action == "expired";
    REQUIRE(known);
    REQUIRE(row.at("peer") == "");
    REQUIRE(row.at("left_ms") == 0);
    REQUIRE(row.value("advance_edges", 0) == 0);
    return false;
}

GateResult replay_inputs(const Graph& graph, routing::Router& router, const TimedDetourPlanner& planner,
                         const json& frame, const std::vector<ProtectedRoute>& held,
                         const std::vector<TrafficOccupant>& occupants, bool compare_history, Clock::time_point tick,
                         std::size_t* boundary_count = nullptr, bool same_progress = true) {
    const auto wanted = frame.at("wanted").get<ProtectedRoute>();
    REQUIRE(wanted.map == graph.map_id);
    REQUIRE(wanted.version == graph.version);
    // Время воспроизведения заморожено. Срок ожидания отсчитывается от этого кадра.
    const auto wait = read_detour_wait(frame, tick);
    const auto observe = [&](const ProtectedRoute& peer) { return read_motion(frame, peer); };
    const auto can_wait = [&](std::uint32_t node) {
        return frame.at("can_wait").at(std::to_string(node)).get<bool>();
    };
    // В старых кадрах проверка встречной очереди ещё не выполнялась.
    std::function<bool(std::span<const std::uint32_t>)> ready_opposing;
    if (const auto recorded = frame.find("ready_opposing"); recorded != frame.end()) {
        ready_opposing = [recorded](std::span<const std::uint32_t> path) {
            const json nodes = std::vector(path.begin(), path.end());
            const auto match = std::ranges::find_if(*recorded, [&](const auto& row) {
                return row.at("path") == nodes;
            });
            REQUIRE(match != recorded->end());
            return match->at("queued").get<bool>();
        };
    }
    std::optional<TransitClearance> transit_clearance;
    if (const auto saved = frame.find("transit_clearance"); saved != frame.end()) {
        transit_clearance = TransitClearance{saved->at("base").get_ref<const std::string&>(),
            tick + std::chrono::milliseconds(saved->at("left_ms").get<std::int64_t>()),
            saved->value("awaiting_arrival", false)};
        if (saved->contains("start_left_ms"))
            transit_clearance->start_until = tick + std::chrono::milliseconds(saved->at("start_left_ms").get<std::int64_t>());
    }
    DetourTiming timing{planner, observe, tick, wait ? &*wait : nullptr, std::move(ready_opposing), transit_clearance};
    if (frame.value("compare_branches", false)) {
        timing.branch.emplace(frame.at("wait_ms").get<std::uint64_t>(), [&](std::uint32_t node) {
            return frame.at("branch_stops").at(std::to_string(node)).get<bool>();
        });
    }
    if (frame.value("check_fork", false)) {
        timing.fork.emplace(router, [&](std::uint32_t node, bool) {
            return frame.at("fork_stops").at(std::to_string(node)).get<bool>();
        }, [&](auto, auto, auto) {
            // Старый журнал не подтверждает направление на обоих узлах.
            return frame.value("fork_followers", false);
        });
    }
    // В старых журналах есть только флаг очереди. Не придумываем отсутствующие пути.
    if (const auto paths = frame.find("queue_paths"); paths != frame.end()) {
        timing.opposing_queue = [&, paths] {
            std::vector<ReadyPassage> peers;
            for (const auto& path : *paths) peers.push_back({path.get<ProtectedRoute>(), {}});
            return opposing_clearance(planner.grant_window, wanted, peers);
        };
    }
    if (frame.value("wait_reused", false)) {
        // На этом такте поиск пути не выполнялся. Проверяем свидетельства
        // выезда и прежнюю границу, затем сверяем записанный результат.
        REQUIRE(wait);
        REQUIRE(wait->until > tick);
        REQUIRE(wait->confirmed_exit);
        REQUIRE_FALSE(wait->review);
        REQUIRE(wait->route_key == wanted.key);
        REQUIRE(can_wait(wanted.nodes.at(wanted.reached)));
        const auto leader = std::ranges::find(held, wait->blocker, &ProtectedRoute::robot);
        REQUIRE(leader != held.end());
        REQUIRE(leader->key == wait->blocker_key);
        REQUIRE(leader->reached == wait->blocker_reached);
        const auto motion = observe(*leader);
        REQUIRE(motion.moving_order);
        REQUIRE(motion.confirmed_exit_edges > 0);
        if (wait->blocker_order) REQUIRE(motion.moving_order == wait->blocker_order);
        REQUIRE(timing.opposing_queue);
        auto ready = timing.opposing_queue();
        REQUIRE(ready);
        if (wait->queue) {
            REQUIRE(include_exits(*ready, issued_exits(*wait->queue, wanted, held, planner.grant_window)));
            REQUIRE(*ready == *wait->queue);
        } else REQUIRE(ready->members.empty());
        const GateResult kept{false, wait->reason, wanted.reached + 1, {}, wait, wait->blocker};
        REQUIRE(replay::gate_record(kept, tick) == frame.at("gate"));
        return kept;
    }
    const auto same_direction = [&](std::span<const std::uint32_t> path, std::size_t i) {
        if (!i || i + 1 >= path.size()) return false;
        return frame.at("following_stops").at(std::format("{}/{}/{}", path[i - 1], path[i], path[i + 1])).get<bool>();
    };
    std::function<bool(std::size_t)> follow;
    if (frame.value("stage_junction", false)) follow = [&](auto i) { return same_direction(wanted.nodes, i); };
    const bool allow_following_approach = frame.value("allow_following_approach", false);
    auto actual = FixedRouteGate{}.plan_extension(graph, occupants, held, wanted, can_wait,
        frame.at("router").get<bool>() ? &router : nullptr, &timing, frame.at("confirm").get<bool>(),
        &planner.grant_window, frame.value("stage_first_base", false), follow,
        frame.value("recheck_clear_tail", frame.value("recheck_departure", false)), allow_following_approach,
        frame.value("recheck_cyclic_approach", false));
    // Для проверки нового решения заканчиваем до сравнения со старой выдачей.
    if (!compare_history) return actual;
    const auto owner = std::ranges::find(held, wanted.robot, &ProtectedRoute::robot);
    REQUIRE(owner != held.end());
    const auto old = owner->nodes.size();
    REQUIRE(old > 0);
    if (auto row = frame.find("continuation"); row != frame.end() && row->at("applied").get<bool>())
        replay::replay_continuation(graph, occupants, held, *owner, wanted, *row, tick, actual);
    const bool opposing_entry = frame.value("opposing_entry", false);
    const auto group = frame.find("group_stop");
    const bool clearance = group != frame.end() && group->value("clearance", false);
    const auto checked_prefix = frame.value("group_checked_prefix", std::size_t{0});
    if (opposing_entry) {
        REQUIRE((actual.first_approach && !actual.granted && !actual.wait && !actual.detour));
        REQUIRE(frame.at("group_stop").at("first").get<bool>());
        actual = FixedRouteGate{}.check(graph, occupants, held, wanted);
        REQUIRE(actual.granted);
    } else if (checked_prefix) {
        REQUIRE(clearance);
        REQUIRE_FALSE(actual.granted);
        auto prefix = wanted;
        REQUIRE(checked_prefix <= prefix.nodes.size() - old);
        prefix.nodes.resize(old + checked_prefix);
        prefix.edges.resize(prefix.nodes.size() - 1);
        actual = FixedRouteGate{}.check(graph, occupants, held, prefix);
        REQUIRE(actual.granted);
    }
    auto actual_record = replay::gate_record(actual, tick);
    // В ранних журналах есть основной дедлайн, а общий предел продолжения
    // ожидания ещё не записывался. Остальные поля сравниваем по-прежнему.
    if (actual.wait && !frame.at("gate").at("wait").contains("continuation_left_ms"))
        actual_record["wait"].erase("continuation_left_ms");
    const auto& expected_wait = frame.at("gate").at("wait");
    if (actual.wait && expected_wait.is_object()) {
        // В старых одиночных кадрах нет состава ранее оценённой очереди.
        if (!expected_wait.contains("queue")) actual_record["wait"].erase("queue");
        const auto expected_left = expected_wait.at("left_ms").get<Time>();
        const auto actual_left = actual_record.at("wait").at("left_ms").get<Time>();
        // В журнал попадают целые миллисекунды, а исходный расчёт
        // дедлайна учитывает дробную часть времени до продления base.
        if (std::abs(actual_left - expected_left) <= 1)
            actual_record["wait"]["left_ms"] = expected_left;
    }
    REQUIRE(actual_record.dump() == frame.at("gate").dump());
    // Сначала сверили предложение gate. Теперь отделяем ожидание от выдачи.
    const auto queue_stop = [&] {
        return can_wait(wanted.nodes.at(old - 1)) ||
            replay::horizon_wait(graph, planner.grant_window, occupants, held, *owner, frame, actual);
    };
    bool following_wait = false;
    if (const auto row = frame.find("queue_hold"); row != frame.end()) {
        REQUIRE_FALSE(frame.contains("queue_route"));
        REQUIRE(actual.granted);
        REQUIRE(actual.detour);
        REQUIRE(actual.bypassed_node);
        const auto& chain = frame.at("following_chain");
        REQUIRE(chain.size() == 1);
        const auto& head = chain.front();
        REQUIRE(head.at("key") == row->at("owner"));
        REQUIRE(head.at("target") == row->at("target"));
        REQUIRE(*actual.bypassed_node == old + head.at("free_edges").get<std::size_t>());
        REQUIRE(queue_stop());
        REQUIRE(frame.at("window_edges").get<std::size_t>() > 0);
        const auto ms = row->at("left_ms").get<Time>();
        REQUIRE(ms > 0);
        REQUIRE(ms <= GroupTurn::max_wait);
        if (row->at("reason") == "release") {
            REQUIRE(head.at("final_update").get<bool>());
            REQUIRE(ms <= DetourTiming::max_state_review);
        } else {
            REQUIRE(head.at("state") == "moving");
            if (row->at("reason") == "member_state") REQUIRE(ms <= DetourTiming::max_state_review);
            else REQUIRE(row->at("reason") == "forecast");
        }
        following_wait = true;
    }
    if (const auto row = frame.find("queue_route"); row != frame.end()) {
        REQUIRE(actual.granted);
        REQUIRE(actual.detour);
        REQUIRE(actual.bypassed_node);
        const auto& chain = frame.at("following_chain");
        REQUIRE(chain.size() == 1);
        REQUIRE(chain.front().at("direction") == "other");
        REQUIRE(chain.front().at("state") == "moving");
        REQUIRE(row->at("sequence").front() == chain.front().at("key"));
        REQUIRE(*actual.bypassed_node == old + chain.front().at("free_edges").get<std::size_t>());
        if (row->at("action") == "approach") {
            const auto count = row->at("advance_edges").get<std::size_t>();
            REQUIRE(count > 0);
            REQUIRE(count <= chain.front().at("free_edges").get<std::size_t>());
            REQUIRE(can_wait(wanted.nodes.at(old - 1 + count)));
            REQUIRE_FALSE(planner.grant_window.is_junction(wanted.nodes.at(old - 1 + count)));
            actual = FollowingReview::approach(graph, occupants, held, wanted, count);
            REQUIRE(actual.granted);
            REQUIRE(actual.released_nodes == old + count);
        } else if (row->contains("left_ms")) {
            REQUIRE(row->at("action") == "wait");
            REQUIRE(queue_stop());
            REQUIRE(row->at("left_ms").get<Time>() > 0);
            REQUIRE(row->at("left_ms").get<Time>() <= GroupTurn::max_wait);
            REQUIRE(frame.at("window_edges").get<std::size_t>() > 0);
            following_wait = true;
        }
    }
    if (const auto row = frame.find("following_choice"); row != frame.end() && following_changes_candidate(*row)) {
        REQUIRE(actual.granted);
        REQUIRE(actual.detour);
        REQUIRE(wanted.reached + 1 == old);
        REQUIRE(wanted.edges.size() >= old);
        const auto& chain = frame.at("following_chain");
        REQUIRE_FALSE(chain.empty());
        REQUIRE(chain.back().at("robot") == row->at("peer"));
        const auto& window = planner.grant_window;
        const auto direct = tail_cost(graph, window, std::span(wanted.nodes).subspan(old - 1),
                                     std::span(wanted.edges).subspan(old - 1));
        const auto via = tail_cost(graph, window, actual.detour->nodes, actual.detour->edges);
        REQUIRE(direct);
        REQUIRE(via);
        REQUIRE(row->at("direct_ms") == direct->drive + direct->penalty);
        REQUIRE(row->at("detour_ms") == via->drive + via->penalty);
        const auto left = row->at("left_ms").get<Time>();
        const bool approach = row->at("action") == "approach";
        const bool before_window = approach && row->contains("detour_edges") && row->at("detour_edges") == 0;
        const bool unconfirmed = row->at("action") == "unconfirmed";
        if (unconfirmed) {
            REQUIRE(left == 0);
            REQUIRE(row->at("advance_edges") == 0);
            if (frame.contains("route_request")) {
                REQUIRE(frame.at("route_request").at("reason") == "boundary_sync");
            } else {
                REQUIRE(chain.size() == 1);
                REQUIRE(chain.front().at("state") == "unknown");
                REQUIRE(chain.front().at("free_edges") == 0);
                REQUIRE(chain.front().at("target") == graph.nodes.at(wanted.nodes.at(old)).id);
            }
        } else if (before_window) REQUIRE(left >= 0);
        else REQUIRE(left > 0);
        REQUIRE(left <= DetourTiming::max_exit_wait);
        REQUIRE(left <= via->drive + via->penalty - direct->drive - direct->penalty);
        const bool request = frame.contains("route_request");
        if (request) replay_request({graph, occupants, held, wanted, *actual.detour}, timing, frame);
        if (row->at("action") == "sync") {
            REQUIRE(left <= DetourTiming::max_state_review);
        } else if (!request && !unconfirmed) {
            REQUIRE(chain.front().at("direction") == "same");
            REQUIRE(chain.back().at("state") == "moving");
            REQUIRE(chain.back().at("recheck_at") != "");
        }
        if (!approach) {
            REQUIRE((unconfirmed || row->at("action") == "wait" || row->at("action") == "sync"));
            REQUIRE(can_wait(wanted.nodes[old - 1]));
            if (!row->contains("detour_edges")) {
                REQUIRE_FALSE(frame.contains("window_edges"));
                return {.released_nodes = old};
            }
            // Пересчитаем и окно отклонённого объезда. Пустое окно не даёт срока.
            REQUIRE(row->at("detour_edges").get<std::size_t>() > 0);
            REQUIRE(row->at("detour_edges") == frame.at("window_edges"));
            following_wait = true;
        }
    }
    if (const auto row = frame.find("following_choice"); row != frame.end() && row->at("action") == "approach") {
        const auto& chain = frame.at("following_chain");
        const auto& window = planner.grant_window;
        const auto advance = row->value("advance_edges", std::size_t{0});
        if (advance) {
            REQUIRE(chain.size() == 1);
            REQUIRE(advance <= chain.front().at("free_edges").get<std::size_t>());
            REQUIRE(advance < wanted.edges.size() - wanted.reached);
            const auto stop = wanted.reached + advance;
            REQUIRE_FALSE(window.is_junction(wanted.nodes.at(stop)));
            REQUIRE(same_direction(wanted.nodes, stop));
            const auto& link = chain.front();
            const auto lead = std::ranges::find(held, link.at("robot").get<std::string>(), &ProtectedRoute::robot);
            REQUIRE(lead != held.end());
            REQUIRE(link.at("key") == lead->key);
            REQUIRE(link.at("occupied") == link.at("progress"));
            REQUIRE(link.at("occupied") == graph.nodes.at(lead->nodes.at(lead->reached)).id);
            REQUIRE(follows_at(wanted, old + link.at("free_edges").get<std::size_t>(), *lead));
        } else {
            REQUIRE(actual.detour->edges.at(0) == wanted.edges[old - 1]);
            REQUIRE_FALSE(window.is_junction(wanted.nodes[old]));
            REQUIRE(can_wait(wanted.nodes[old]));
        }
        const auto count = advance ? advance : 1;
        actual = FollowingReview::approach(graph, occupants, held, wanted, count);
        REQUIRE(actual.granted);
        REQUIRE(actual.released_nodes == old + count);
    }
    // Проверка отдельного пути могла найти объезд. Общее сравнение запретило выдачу.
    if (const auto row = frame.find("continuation"); row != frame.end() &&
        row->contains("passage") && row->at("action") == "recheck") {
        REQUIRE_FALSE(row->at("applied").get<bool>());
        REQUIRE(row->at("passage").at("selected").is_null());
        REQUIRE_FALSE(frame.contains("window_edges"));
        return actual;
    }
    // Для поздней уступки заново проверяем фактическую границу base.
    const bool yielding = frame.value("wait_for_transit_yield", false);
    if (yielding && !frame.contains("window_edges")) return actual;
    if (const auto turn = frame.find("opposing_turn"); turn != frame.end()) {
        // Очередь прервала расчёт до выбора окна. Выдачи на этом такте нет.
        REQUIRE(actual.detour);
        REQUIRE(actual.bypassed_node);
        REQUIRE_FALSE(frame.contains("window_edges"));
        const auto leader = std::ranges::find(held, turn->at("owner").get<std::string>(), &ProtectedRoute::key);
        REQUIRE(leader != held.end());
        const auto leave = turn->at("leave").get<std::size_t>();
        REQUIRE(leave > leader->reached);
        REQUIRE(leave < leader->nodes.size());
        const auto peer = turn->at("peer").get<std::string>();
        REQUIRE(std::ranges::contains(held, peer, &ProtectedRoute::key));
        const auto first = turn->at("first").get<std::string>();
        REQUIRE((first.empty() || first == wanted.key || first == peer));
        return actual;
    }
    if (const auto stop = frame.find("junction_approach"); stop != frame.end()) {
        // В журнале записано предложение до арбитража. Сверяем границу и резервы.
        REQUIRE(actual.free_nodes == old + 1);
        REQUIRE(wanted.nodes.size() > old + 1);
        REQUIRE(*stop == wanted.nodes[old]);
        auto prefix = *owner;
        prefix.nodes.push_back(wanted.nodes[old]);
        prefix.edges.push_back(wanted.edges[old - 1]);
        REQUIRE(FixedRouteGate{}.check(graph, occupants, held, prefix).granted);
        return actual;
    }
    if (const auto hint = frame.find("joint_approach"); hint != frame.end()) {
        routing::Route route;
        hint->at("nodes").get_to(route.nodes);
        hint->at("edges").get_to(route.edges);
        const auto count = hint->at("released").get<std::size_t>();
        REQUIRE(FixedRouteGate{}.detour_approach_clear(graph, occupants, held, *owner, route, count, can_wait));
        actual = {.granted = true, .released_nodes = old + count, .detour = std::move(route)};
    }

    if (const auto turn = frame.find("service_turn"); turn != frame.end()) {
        // После отказа на прямом пути MissionRunner ещё может выехать
        // через сохранённую развилку. Повторяем этот этап перед выбором окна.
        REQUIRE_FALSE(actual.granted);
        REQUIRE(frame.at("stage_first_base").get<bool>());
        REQUIRE(old == 1);
        const auto edges = turn->at("edges").get<std::vector<std::uint32_t>>();
        const auto fork = planner.grant_window.single_access(wanted.nodes.front()) ? 1U : 0U;
        REQUIRE(edges.size() > fork);
        const ServiceTurn saved{wanted.key, edges[fork]};
        std::vector<std::uint32_t> parked;
        for (const auto& route : held)
            if (route.terminal_parking) parked.push_back(route.nodes.back());
        for (const auto& robot : occupants)
            if (robot.map == graph.map_id && robot.stationary && !robot.has_mission)
                parked.push_back(graph.node_index.at(robot.node));
        // Старый кадр содержит проверенные места остановки, но не чужие
        // будущие цели. Не разрешаем остановку без записи в can_wait.
        const ServiceDepartureLimits limits{planner.grant_window, parked, {}, [&](auto node) {
            return frame.at("can_wait").contains(std::to_string(node)) && can_wait(node);
        }};
        const auto via = service_turn(graph, router, wanted, occupants, held, limits, &saved);
        REQUIRE(via);
        REQUIRE(via->route.edges == edges);
        REQUIRE(via->released_edges == turn->at("released").get<std::size_t>());
        actual = {.granted = true, .released_nodes = old + via->released_edges, .detour = via->route};
    }

    const bool has_window = actual.granted && actual.released_nodes > old;
    REQUIRE(has_window == frame.contains("window_edges"));
    if (!has_window) return actual;
    const auto nodes = actual.detour ? std::span(actual.detour->nodes) : std::span(wanted.nodes).subspan(old - 1);
    const auto edges = actual.detour ? std::span(actual.detour->edges) : std::span(wanted.edges).subspan(old - 1);
    // Для раннего выезда группа появилась после проверки обычной границы.
    // Сначала повторяем эту проверку без ещё не выбранной группы.
    const bool early = frame.value("early_clearance", false);
    const bool junctions = frame.value("stage_junction",false);
    BoundaryOrder order{.at_entry = opposing_entry || (clearance && !early) ||
                            (junctions && planner.grant_window.is_junction(nodes[1])),
                        .clears_future = frame.at("clears_future").get<bool>()};
    const GrantWindow::PassageEdges mask{frame.value("shared_edges", frame.value("winner_edges", 0ULL))};
    if (group != frame.end() && !early) {
        order.group = {group->at("first").get<bool>(),group->at("edge_limit").get<std::size_t>(),
                       clearance ? mask : GrantWindow::PassageEdges{}};
    }
    const auto clear = order.checked_edges(old,actual.released_nodes-old,actual.free_nodes,actual.detour.has_value());
    REQUIRE(clear <= edges.size());
    REQUIRE(clear < nodes.size());
    const BoundaryTest shared = [&](std::size_t i) {
        return std::ranges::any_of(frame.at("opposing"), [&](const auto& claim) {
            return claim.at("edge_index") == i;
        });
    };
    const auto parking = [&](std::size_t i) {
        return frame.at("parking").at(std::to_string(i)).get<bool>();
    };
    const auto stop = [&](std::size_t i) { return order.allows(i,edges.size(),clear,shared) && parking(i); };
    const auto remaining = frame.at("remaining").get<Time>();
    std::size_t result = 0;
    if (junctions) {
        const auto issued = std::span(owner->nodes).subspan(owner->reached);
        // Старые кадры не содержат весь State, список соседних заявок и данные допуска
        // рабочей точки. Повторяем вызовы этих внешних проверок по записанным ответам.
        const bool rolling = frame.value("rolling_candidate",false);
        const bool staged = frame.value("staged_before_group",false);
        const bool through = frame.value("through_passage",false);
        const bool waiting = frame.value("base_request",false) || staged || through || early;
        const BoundaryRequest request{
            .issued=issued, .path={nodes,edges,remaining}, .clear=clear, .order=order,
            .detour=actual.detour.has_value(), .first_approach=actual.first_approach,
            .allow_following_approach=allow_following_approach, .waiting_for_release=waiting,
            .at_boundary=early || through, .allow_through=through};
        const auto chosen = choose_boundary(planner.grant_window,request,{
            .can_wait=can_wait, .parking=parking, .opposing=shared,
            .following=[&](auto i){ return same_direction(nodes,i); },
            .ready=[&]{ return issued.size()>1 ? rolling : waiting && same_progress; },
            .only_followers=[&](std::size_t i) {
                return frame.contains("rolling_followers") &&
                    frame.at("rolling_followers").at(std::to_string(i)).get<bool>();
            },
            .shared_node=[&](auto i) {
                return !early && !through && i < mask.size() && mask[i-1] && mask[i];
            },
            .rolling_goal=[&]{ return frame.value("rolling_point",false); },
            .early_exit=[&](const BoundaryTest& safe) -> std::optional<GrantWindow::Passage> {
                if (!early) return {};
                REQUIRE(clearance);
                const auto exit = group->at("edge_limit").get<std::size_t>();
                REQUIRE(exit <= clear);
                REQUIRE(safe(exit));
                return GrantWindow::Passage{exit,mask};
            }});
        if (boundary_count) ++*boundary_count;
        result = chosen.edges;
        REQUIRE(chosen.rolling_checked == rolling);
        REQUIRE((chosen.kind == BaseBoundary::Kind::RollingGoal) == frame.value("rolling_point",false));
        REQUIRE((chosen.kind == BaseBoundary::Kind::Early) == early);
        REQUIRE((chosen.kind == BaseBoundary::Kind::Through) == through);
        REQUIRE((chosen.kind == BaseBoundary::Kind::Staged) == staged);
        if (staged) {
            REQUIRE_FALSE(group->at("first").get<bool>());
            REQUIRE(chosen.before_conflict == frame.value("staging_limit",order.group->edges));
        }
        REQUIRE(chosen.shared == mask);
    } else {
        // Исторический формат до ввода проверки перекрёстков.
        result = actual.first_approach ? GrantWindow::last_usable_stop(clear,[&](auto i) {
            return (i+1==nodes.size() || can_wait(nodes[i]) ||
                    (!actual.detour && allow_following_approach && same_direction(nodes,i))) && stop(i);
        }) : planner.grant_window.limit(nodes.first(clear+1),edges.first(clear),remaining,can_wait,stop);
    }
    if (frame.value("check_common_approach", false)) {
        REQUIRE(result == 0);
        REQUIRE(group == frame.end());
        if (auto approach = FixedRouteGate::common_approach(planner.grant_window, *owner, wanted,
                actual, shared, [&](auto i) { return same_direction(nodes, i) && stop(i); })) {
            actual = std::move(*approach);
            result = actual.released_nodes - old;
        }
    }
    if (frame.value("check_departure_loop", false) &&
        FixedRouteGate::review_departure_loop(planner.grant_window, *owner, wanted, actual, result,
            [&](auto i) { return (i + 1 == nodes.size() || can_wait(nodes[i])) && stop(i); }))
        result = 0;
    if (actual.hold_before_fork(result, group != frame.end())) {
        REQUIRE(frame.value("hold_before_fork", false));
        result = 0;
    } else {
        REQUIRE_FALSE(frame.value("hold_before_fork", false));
    }
    REQUIRE(result == frame.at("window_edges").get<std::size_t>());
    if (following_wait) return {.released_nodes = old};
    if (yielding) {
        REQUIRE(group == frame.end());
        REQUIRE(TransitYield::should_check(actual, old, result));
    }
    return actual;
}

GateResult replay_frame(const Graph& graph, routing::Router& router, const TimedDetourPlanner& planner,
                        const json& frame, bool compare_history = true, Clock::time_point tick = {}) {
    return replay_inputs(graph, router, planner, frame, frame.at("held").get<std::vector<ProtectedRoute>>(),
                         frame.at("occupants").get<std::vector<TrafficOccupant>>(), compare_history, tick);
}
} // namespace

TEST_CASE("A 183: replay keeps the old base during reconciliation and after a missed update",
          "[following-boundary][decision-replay]") {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/following_boundary.json";
    auto f = json::parse(std::ifstream(file)).at("183");
    following_test::Frame scene("", &f);
    TimedDetourPlanner planner(scene.graph, 1.);
    routing::Router router(scene.graph, 1.);
    const auto old = replay_frame(scene.graph, router, planner, f);
    REQUIRE(old.granted);
    REQUIRE(old.detour);
    REQUIRE(f.at("window_edges") == 2);
    const auto prior = read_detour_wait(f, {});
    REQUIRE(prior);
    const DetourTiming timing{planner, [](const auto&) { return DetourObservation{}; }, {}, &*prior};
    const RouteRequest request{scene.graph, scene.fleet, scene.held, scene.wanted, *old.detour};
    const auto chain = scene.queue();
    REQUIRE(chain.size() == 1);
    const auto check = request.before_turn(chain.front(), timing, {});
    REQUIRE(check.reason == RouteRequest::Reason::BoundarySync);
    f.erase("issued_order");
    f["following_chain"] = chain;
    f["route_request"] = {{"reason", "boundary_sync"}, {"owner", chain.front().key},
                          {"clearance_ms", 0}, {"clear_after_exit", false}};
    FollowingReview review;
    for (const int ms : {0, 1000}) {
        const auto now = Clock::time_point{} + std::chrono::milliseconds(ms);
        const auto result = review.choose({scene.graph, planner.grant_window, scene.wanted, *old.detour,
            chain, now, prior->until, true, false, 0, true, check});
        REQUIRE(result.action == (ms ? FollowingReview::Action::Unconfirmed : FollowingReview::Action::Sync));
        f["prior_wait"]["left_ms"] = 9305 - ms;
        f["prior_wait"]["continuation_left_ms"] = 29305 - ms;
        f["following_choice"] = {{"action", ms ? "unconfirmed" : "sync"}, {"peer", result.peer},
            {"advance_edges", result.edges}, {"detour_edges", f.at("window_edges")},
            {"direct_ms", result.direct_ms}, {"detour_ms", result.detour_ms},
            {"left_ms", ms ? 0 : std::chrono::ceil<std::chrono::milliseconds>(result.until - now).count()}};
        const auto kept = replay_frame(scene.graph, router, planner, f, true, now);
        CHECK_FALSE(kept.granted);
        CHECK_FALSE(kept.detour);
        CHECK(kept.released_nodes == scene.wanted.reached + 1);
    }
}

TEST_CASE("B30 compares the old detour with a request without issuing a new base",
          "[route-request][decision-replay]") {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/route_request.json";
    const auto line = GENERATE("4978", "6350");
    CAPTURE(line);
    const auto data = json::parse(std::ifstream(file)).at(line);
    following_test::Frame scene("", &data);
    TimedDetourPlanner planner(scene.graph, 1.);
    routing::Router router(scene.graph, 1.);
    auto f = data.at("context");
    for (auto k : {"wanted", "held", "occupants"}) f[k] = data.at(k);
    f["following_chain"] = json::array({data.at("link")});
    const auto old = replay_frame(scene.graph, router, planner, f);
    REQUIRE(old.granted);
    REQUIRE(old.detour);

    // В журнале 4978 не запрашивали разрешение ждать. Восстанавливаем
    // активные заявки из order, полученных до этого кадра.
    std::map<std::string, std::array<std::vector<std::string>, 1>> routes;
    TrafficPassages passages;
    for (const auto& claim : data.at("claims")) {
        const auto id = claim.at("robot").get<std::string>();
        const auto it = std::ranges::find(scene.held, id, &ProtectedRoute::robot);
        REQUIRE(it != scene.held.end());
        claim.at("nodes").get_to(routes[id][0]);
        passages.add_active_step(it->map, it->robot, routes.at(id), {0, it->reached, it->nodes.size(), true});
    }
    const auto& path = scene.wanted;
    const auto stop = path.nodes[path.reached];
    REQUIRE(passages.can_wait(path.map, scene.graph.nodes[stop].id, path.robot));
    REQUIRE_FALSE(planner.grant_window.is_junction(stop));
    f["can_wait"][std::to_string(stop)] = true;
    const auto id = data.at("link").at("robot").get<std::string>();
    scene.robots.at(id).mutable_observed_order()->set_idle(data.at("peers").front().at("state").at("idle"));
    const auto chain = scene.queue();
    REQUIRE(chain.size() == 1);
    f["following_chain"] = chain;
    const auto prior = read_detour_wait(f, {});
    const DetourTiming timing{planner, [&](const auto& peer) { return read_motion(f, peer); },
                              {}, prior ? &*prior : nullptr};
    std::vector<ReadyPassage> opposing;
    if (data.contains("opposing"))
        for (const auto& p : data.at("opposing")) opposing.push_back({p.get<ProtectedRoute>(), {}});
    const RouteRequest request{scene.graph, scene.fleet, scene.held, path, *old.detour};
    const auto check = request.before_turn(chain.front(), timing, opposing);
    REQUIRE(check.reason != RouteRequest::Reason::None);
    const bool release = check.reason == RouteRequest::Reason::Release;
    const auto until = prior ? prior->until : Clock::time_point{} + std::chrono::seconds(10);
    const auto result = FollowingReview{}.choose({scene.graph, planner.grant_window, path, *old.detour,
        chain, {}, until, true, false, 0, true, check});
    REQUIRE(result.action == (release ? FollowingReview::Action::Sync : FollowingReview::Action::Wait));
    f.erase("issued_order");
    f["route_request"] = {{"reason", release ? "release" : "crossing"}, {"owner", chain.front().key},
                          {"clearance_ms", check.clearance_ms}, {"clear_after_exit", check.clear_after_exit}};
    if (data.contains("opposing")) f["route_request"]["opposing"] = data.at("opposing");
    f["following_choice"] = {{"action", release ? "sync" : "wait"}, {"peer", result.peer},
        {"advance_edges", 0}, {"detour_edges", f.at("window_edges")}, {"direct_ms", result.direct_ms},
        {"detour_ms", result.detour_ms},
        {"left_ms", std::chrono::ceil<std::chrono::milliseconds>(result.until.time_since_epoch()).count()}};
    const auto held = replay_frame(scene.graph, router, planner, f);
    CHECK_FALSE(held.granted);
    CHECK_FALSE(held.detour);
    CHECK(held.released_nodes == path.reached + 1);
}

TEST_CASE("B29 retains the issued leader and identifies the immediate opponent on the detour",
          "[following-order][decision-replay]") {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/following_order.json";
    const auto row = json::parse(std::ifstream(file)).at("B29-3-512");
    following_test::Frame scene("", &row);
    TimedDetourPlanner planner(scene.graph, 1.);
    routing::Router router(scene.graph, 1.);
    auto f = row.at("context");
    for (auto k : {"wanted", "held", "occupants"}) f[k] = row.at(k);
    const auto links = scene.queue();
    f["following_chain"] = links;
    const auto gate = replay_frame(scene.graph, router, planner, f);
    REQUIRE(gate.granted);
    REQUIRE(gate.detour);
    REQUIRE(gate.bypassed_node);
    REQUIRE(links.size() == 1);
    const auto& nodes = scene.wanted.nodes;
    const auto blocked = nodes.at(*gate.bypassed_node);
    REQUIRE(scene.graph.nodes.at(blocked).id == links.front().occupied);
    REQUIRE(f.at("group_stop").at("first") == true);
    REQUIRE(f.at("group_stop").at("clearance") == true);
    REQUIRE(f.at("window_edges") == 4);
    REQUIRE(scene.graph.nodes.at(gate.detour->nodes.at(4)).id == "n069");
    REQUIRE(f.at("opposing").size() == 1);
    CHECK(f.at("opposing").front().at("robot") == row.at("waiting").front().at("robot"));
    CHECK(f.at("ready_opposing").front().at("queued") == true);
    CHECK(row.at("waiting").size() == 3);
}

TEST_CASE("A usable detour window can lead to waiting on the original first base",
          "[following-first][following-departure][decision-replay]") {
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto rows = json::parse(std::ifstream(dir / "following_departure.json"));
    for (const auto* key : {"B27-8-847", "B28-8-846"}) {
        CAPTURE(key);
        const auto& row = rows.at(key);
        following_test::Frame scene("", &row);
        TimedDetourPlanner planner(scene.graph, 1.);
        routing::Router router(scene.graph, 1.);
        auto f = row.at("context");
        for (auto k : {"wanted", "held", "occupants"}) f[k] = row.at(k);
        const auto links = scene.queue();
        f["following_chain"] = links;
        const auto original = replay_frame(scene.graph, router, planner, f);
        REQUIRE(original.detour);
        REQUIRE(f.at("stage_first_base") == true);
        REQUIRE(f.at("window_edges") == 2);
        // Моделируем ответ допуска для свободной стартовой точки. До этой
        // правки FMS не запрашивала остановку на ней в первой выдаче.
        const auto start = scene.wanted.nodes.front();
        REQUIRE_FALSE(planner.grant_window.is_junction(start));
        f["can_wait"][std::to_string(start)] = true;
        FollowingReview review;
        const auto choice = review.choose({scene.graph, planner.grant_window, scene.wanted,
            *original.detour, links, {}, {}, true, false, 0, true});
        REQUIRE(choice.action == FollowingReview::Action::Wait);
        f["following_choice"] = {{"action","wait"}, {"peer",choice.peer}, {"advance_edges",0},
            {"detour_edges",f.at("window_edges")}, {"direct_ms",choice.direct_ms},
            {"detour_ms",choice.detour_ms},
            {"left_ms",std::chrono::duration_cast<std::chrono::milliseconds>(choice.until.time_since_epoch()).count()}};
        const auto kept = replay_frame(scene.graph, router, planner, f);
        CHECK_FALSE(kept.granted);
        CHECK_FALSE(kept.detour);
        CHECK(kept.released_nodes == 1);
    }
}

TEST_CASE("An oncoming claim beyond the detour window still permits a bounded wait",
          "[following-limit][decision-replay]") {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/following_limit.json";
    const auto rows = json::parse(std::ifstream(file));
    const auto key = GENERATE("B29-4-692", "B29-8-801");
    CAPTURE(key);
    const auto& row = rows.at(key);
    following_test::Frame scene("", &row);
    TimedDetourPlanner planner(scene.graph, 1.);
    routing::Router router(scene.graph, 1.);
    auto f = row.at("context");
    for (auto k : {"wanted", "held", "occupants"}) f[k] = row.at(k);
    auto chain = scene.queue();
    f["following_chain"] = chain;
    REQUIRE(f.at("following_chain") == row.at("following"));
    REQUIRE(f.at("ready_opposing").front().at("queued") == false);
    REQUIRE(f.at("prior_wait").is_null());
    const auto original = replay_frame(scene.graph, router, planner, f);
    REQUIRE(original.detour);
    const auto edges = f.at("window_edges").get<std::size_t>();
    REQUIRE(edges == 2);
    const auto& stop = f.at("group_stop");
    const std::optional<following_test::Passage> group{following_test::Passage{
        .first = stop.at("first").get<bool>(), .edge_limit = stop.at("edge_limit").get<std::size_t>(),
        .lead_robot = stop.at("lead_robot").get<std::string>(),
        .contested_edge = stop.at("contested_edge").get<std::size_t>()}};
    REQUIRE(group->contested_edge == f.at("opposing").front().at("edge_index").get<std::size_t>());
    REQUIRE(group->edge_limit > edges);

    // В старой сборке запрос остановки в исходной точке пропускался.
    // Восстанавливаем заявки всех активных роботов на момент этого решения.
    TrafficPassages claims;
    for (const auto& path : row.at("paths")) {
        const auto& robot = path.at("robot").get_ref<const std::string&>();
        const auto released = path.at("released").get<std::size_t>();
        std::size_t i = 0;
        for (const auto index : path.at("nodes").get<std::vector<std::uint32_t>>())
            claims.add(scene.graph.map_id, scene.graph.nodes.at(index).id, robot,
                i++ < released ? TrafficPassages::Part::Retained : TrafficPassages::Part::UnreleasedTail);
    }
    const auto at = scene.wanted.nodes.at(scene.wanted.reached);
    REQUIRE_FALSE(planner.grant_window.is_junction(at));
    REQUIRE(claims.can_wait(scene.graph.map_id, scene.graph.nodes.at(at).id, scene.wanted.robot));
    f["can_wait"][std::to_string(at)] = true;
    FollowingReview review;
    FollowingReview::Input input{scene.graph, planner.grant_window, scene.wanted, *original.detour,
                                 chain, {}, {}, true, false, 0, true};
    // После выбора окна проверяем именно его группу. Удержание не меняет выданную base.
    const auto check = [&] {
        if (!FollowingReview::allows_review(group, edges)) return FollowingReview::Choice{};
        return review.choose(input);
    };
    // Само ограничение на объезд не подтверждает выезд лидера и не даёт места для ожидания.
    input.safe_here = false;
    CHECK(check().action == FollowingReview::Action::NotApplicable);
    input.safe_here = true;
    const auto state = chain.back().state;
    chain.back().state = FollowingQueue::State::Paused;
    CHECK(check().action == FollowingReview::Action::NotApplicable);
    CHECK_FALSE(review.deadline(scene.wanted));
    chain.back().state = state;
    const auto choice = check();
    CAPTURE(edges, group->edge_limit, *group->contested_edge, choice.direct_ms, choice.detour_ms);
    REQUIRE(choice.action == FollowingReview::Action::Wait);
    CHECK(choice.until == input.now + std::chrono::seconds(10));
    CHECK(choice.peer == chain.back().robot);
    CHECK(choice.direct_ms == (scene.wanted.reached ? 20723 : 46289));
    CHECK(choice.detour_ms == (scene.wanted.reached ? 88916 : 75167));
    f["following_choice"] = {{"action","wait"}, {"peer",choice.peer}, {"advance_edges",0},
        {"detour_edges",edges}, {"direct_ms",choice.direct_ms}, {"detour_ms",choice.detour_ms},
        {"left_ms",std::chrono::duration_cast<std::chrono::milliseconds>(choice.until - input.now).count()}};
    const auto kept = replay_frame(scene.graph, router, planner, f);
    CHECK_FALSE(kept.granted);
    CHECK_FALSE(kept.detour);
    CHECK(kept.released_nodes == scene.wanted.reached + 1);
    input.now += std::chrono::seconds(3);
    CHECK(check().until == choice.until);
    input.now = choice.until;
    CHECK(check().action == FollowingReview::Action::Expired);
    CHECK(review.expired(scene.wanted, input.now));
    review = {};
    input.deadline = input.now + std::chrono::milliseconds(400);
    CHECK(check().until == *input.deadline);
    input.now = *input.deadline;
    input.deadline.reset();
    CHECK(check().action == FollowingReview::Action::Expired);
}

TEST_CASE("v10 can reserve a shared goal on the last approach edge",
          "[rolling-point][decision-replay]") {
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto map = json::parse(std::ifstream(dir / "v10_route_return.json")).at("map");
    const auto g = read_map(map);
    const auto speed = map.at("speed").get<double>();
    TimedDetourPlanner planner(g, speed);
    routing::Router router(g, speed);
    const auto rows = json::parse(std::ifstream(dir / "v10_rolling_point.json"));
    REQUIRE(rows.size() == 3);
    for (const auto& row : rows) {
        // Кадры перед остановкой в n052, n054 и n048.
        auto f = row.at("frame");
        CAPTURE(f.at("fn"));
        REQUIRE(f.at("rolling_candidate") == true);
        REQUIRE(f.at("window_edges") == 0);
        const auto wanted = f.at("wanted").get<ProtectedRoute>();
        const auto held = f.at("held").get<std::vector<ProtectedRoute>>();
        const auto fleet = f.at("occupants").get<std::vector<TrafficOccupant>>();
        REQUIRE(replay_frame(g, router, planner, f).released_nodes == wanted.nodes.size());
        REQUIRE(FixedRouteGate{}.check(g, fleet, held, wanted).granted);

        std::vector<std::string> own;
        for (auto v : std::span(wanted.nodes).subspan(wanted.reached)) own.push_back(g.nodes[v].id);
        const auto& peer = row.at("peer");
        const auto route = peer.at("nodes").get<std::vector<std::string>>();
        const auto other = row.at("others").get<std::vector<std::vector<std::string>>>();
        const std::array peers{work_point::EntryPath{route, peer.at("released").get<std::size_t>(), false}};
        const auto free = [&](auto id) {
            return std::ranges::none_of(other, [&](const auto& path) { return std::ranges::contains(path, id); });
        };
        REQUIRE(work_point::rolling_entry(g, planner.grant_window, {own, 2, true}, peers, free));

        // Повторная проверка в журнале использует прежнюю base целиком.
        f["rolling_point"] = true;
        f["window_edges"] = own.size() - 2;
        replay_frame(g, router, planner, f);
    }
}

TEST_CASE("v10 can clear n019 before the opposing robot arrives", "[opposing-approach-window][decision-replay]") {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_n019_approach.json";
    std::ifstream input(file);
    REQUIRE(input.good());
    const auto saved = json::parse(input);
    const auto graph = read_map(saved.at("map"));
    const auto speed = saved.at("map").at("speed").get<double>();
    const TimedDetourPlanner planner(graph, speed);
    const auto& window = planner.grant_window;
    routing::Router router(graph, speed);
    const FixedRouteGate gate;
    const auto& frame = saved.at("frame");
    // В исходном кадре физический проезд есть, а команда не получает ни одного ребра.
    REQUIRE(replay_frame(graph, router, planner, frame).granted);
    REQUIRE(frame.at("window_edges") == 0);

    const auto wanted = frame.at("wanted").get<ProtectedRoute>();
    auto held = frame.at("held").get<std::vector<ProtectedRoute>>();
    auto occupants = frame.at("occupants").get<std::vector<TrafficOccupant>>();
    auto& leader = *std::ranges::find(held, wanted.robot, &ProtectedRoute::robot);
    const auto& opponent = saved.at("opponent");
    auto& peer = *std::ranges::find(held, opponent.at("robot").get<std::string>(), &ProtectedRoute::robot);
    const auto anchor = leader.edges.size();
    const auto path = std::span(wanted.nodes).subspan(anchor);
    const auto edges = std::span(wanted.edges).subspan(anchor);
    const auto ids = [&](auto nodes) {
        std::vector<std::string> result;
        for (auto node : nodes) result.push_back(graph.nodes[node].id);
        return result;
    };

    const auto& sample = opponent.at("motion");
    REQUIRE(sample.at("sequence") == 2 * peer.reached);
    const auto age = sample.at("age_ms").get<Time>();
    auto motion = planner.forecast.progress_at(graph, peer.edges, peer.reached,
        {DetourTiming::now - age, sample.at("x").get<double>(),
         sample.at("y").get<double>(), sample.at("theta").get<double>()}, 0.5);
    REQUIRE(motion);
    motion->confirmed_edges = sample.at("confirmed_edges").get<std::size_t>();
    const auto peer_arrival = window.confirmed_approach_time(
        std::span(peer.edges).subspan(peer.reached), *motion, DetourTiming::now);
    REQUIRE(peer_arrival);
    CHECK(*peer_arrival > window.remaining_time(edges, {0, 1.0}) + 3'000);

    auto peer_wanted = peer;
    for (const auto& part : opponent.at("plan")) {
        if (part.at("seq").get<std::size_t>() <= 2 * peer.edges.size()) continue;
        peer_wanted.nodes.push_back(graph.find_node(part.at("id").get<std::string>()).value());
    }
    const auto peer_edges = opponent.at("edges").get<std::vector<std::string>>();
    for (const auto& id : std::span(peer_edges).subspan(peer.edges.size() - peer.reached)) {
        peer_wanted.edges.push_back(graph.edge_index.at(id));
    }
    const auto peer_path = std::span(peer_wanted.nodes).subspan(peer.edges.size());
    const auto shared = opposing_passage_edges(ids(path), ids(peer_path));
    REQUIRE(shared[1]);
    REQUIRE(shared[2]);
    const std::array stopped{
        StoppedPassage{path, {1, 0}, shared, true},
        StoppedPassage{peer_path, {2, 0}, opposing_passage_edges(ids(peer_path), ids(path)), false},
    };
    const auto choose = [&](std::optional<Time> arrival) {
        return plan_opposing_passage(window, {}, stopped, [&](std::size_t member, std::size_t stop) {
            REQUIRE(member == 0);
            auto prefix = wanted;
            prefix.nodes.resize(anchor + stop + 1);
            prefix.edges.resize(anchor + stop);
            return std::ranges::find(peer_path, path[stop]) == peer_path.end() &&
                gate.check(graph, occupants, held, prefix).granted;
        }, OpposingApproachWindow{0, edges, arrival});
    };
    const auto state_at = [&](const ProtectedRoute& base, std::size_t index) {
        auto& robot = *std::ranges::find(occupants, base.robot, &TrafficOccupant::robot);
        const auto& position = graph.nodes[base.nodes[index]];
        robot.node = position.id;
        robot.pose->x = position.x;
        robot.pose->y = position.y;
        robot.pose->sequence = static_cast<std::uint32_t>(2 * index);
    };

    SECTION("the confirmed distance allows the full exit to n066") {
        const auto first = choose(peer_arrival);
        REQUIRE(first); // AMR 04 ещё едет к n041 по уже выданной base.
        CHECK(first->member == 0);
        REQUIRE(first->edges == 4);
        CHECK(first->shared == shared);
        CHECK(ids(path.first(first->edges + 1)) == std::vector<std::string>{"n042", "n019", "n085", "n012", "n066"});

        // Проверка границы перед командой тоже видит всю общую полосу.
        CHECK(window.junction_end(std::span(leader.nodes).subspan(leader.reached), path, first->edges,
            true, [&](auto i) { return i == first->edges; }, first->shared) == first->edges);
        leader = wanted;
        peer.reached = peer.edges.size();
        peer_wanted.reached = peer.reached;
        state_at(peer, peer.reached);
        CHECK_FALSE(gate.check(graph, occupants, held, peer_wanted).granted);

        // Встречная заявка остаётся закрытой до актуального State за общим участком.
        leader.reached = leader.edges.size();
        CHECK_FALSE(gate.check(graph, occupants, held, peer_wanted).granted);
        state_at(leader, leader.reached);
        CHECK(gate.check(graph, occupants, held, peer_wanted).granted);
    }

    SECTION("the opposing robot already reached its boundary at n041") {
        peer.reached = peer.edges.size();
        peer_wanted.reached = peer.reached;
        state_at(peer, peer.reached);
        REQUIRE(gate.check(graph, occupants, held, wanted).granted);
        CHECK_FALSE(choose(0)); // Въезд через окно уступает обычной очереди.

        auto ready = stopped;
        ready[1].ready = true;
        const auto peer_tail = std::span(peer_wanted.edges).subspan(peer.reached);
        const auto timing = [&](std::size_t member, auto tail, const ProtectedRoute& full) {
            return PassageTiming{window.remaining_time(tail.first(1), {0, 1.0}),
                window.remaining_time(tail.subspan(1), {0, 1.0}), ready[member].rank,
                gate.check(graph, occupants, held, full).granted};
        };
        const std::array timings{timing(0, edges, wanted), timing(1, peer_tail, peer_wanted)};
        const auto first = plan_opposing_passage(window, timings, ready, [&](std::size_t member, std::size_t end) {
            auto prefix = member == 0 ? wanted : peer_wanted;
            const auto count = (member == 0 ? anchor : peer.reached) + end;
            prefix.nodes.resize(count + 1);
            prefix.edges.resize(count);
            return gate.check(graph, occupants, held, prefix).granted;
        });
        REQUIRE(first); // У готового встречного старший приоритет и свободный выход.
        CHECK(first->member == 1);
    }

    SECTION("the remaining time must cover the exit and the clearance margin") {
        CHECK_FALSE(choose(window.remaining_time(edges, {0, 1.0}) + 2'999));
        --motion->confirmed_edges;
        CHECK_FALSE(choose(window.confirmed_approach_time(
            std::span(peer.edges).subspan(peer.reached), *motion, DetourTiming::now)));
    }

    SECTION("an occupied exit closes the early grant despite the long approach") {
        occupants.push_back({"parked", graph.map_id, "n066", true, false, 0.55});
        CHECK_FALSE(choose(peer_arrival));
    }
}

TEST_CASE("v10 opposing leader receives the exit past n083", "[opposing-exit-grant][group-passage]") {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_opposing_exit.json";
    std::ifstream input(file);
    REQUIRE(input.good());
    const auto fixture = json::parse(input);
    const auto graph = read_map(fixture.at("map"));
    const GrantWindow window(graph, fixture.at("map").at("speed").get<double>());
    const FixedRouteGate gate;
    const auto paths = fixture.at("paths").get<std::array<std::vector<std::string>, 2>>();
    const auto issued = fixture.at("issued").get<std::array<std::vector<std::string>, 2>>();
    const auto missions = fixture.at("source").at("missions").get<std::array<std::string, 2>>();
    const std::array robots{std::string{"amr-04"}, std::string{"amr-06"}};
    const auto node = [&](const std::string& id) { return graph.find_node(id).value(); };
    const auto route = [&](std::size_t member, const auto& ids) {
        ProtectedRoute path{robots[member], missions[member] + "/0/s0", graph.map_id, graph.version};
        for (const auto& id : ids) path.nodes.push_back(node(id));
        for (std::size_t i = 1; i < path.nodes.size(); ++i) {
            const auto edge = std::ranges::find_if(graph.edges, [&](const GraphEdge& e) {
                return e.from == path.nodes[i - 1] && e.to == path.nodes[i];
            });
            REQUIRE(edge != graph.edges.end());
            path.edges.push_back(static_cast<std::uint32_t>(edge - graph.edges.begin()));
        }
        return path;
    };
    const std::array tails{route(0, paths[0]), route(1, paths[1])};
    std::array held{route(0, issued[0]), route(1, issued[1])};
    for (auto& base : held) base.reached = base.edges.size();
    const auto starts = held;
    const auto prefix = [&](std::size_t member, std::size_t edges) {
        auto base = starts[member];
        const auto& tail = tails[member];
        REQUIRE(base.nodes.back() == tail.nodes.front());
        base.nodes.insert(base.nodes.end(), tail.nodes.begin() + 1, tail.nodes.begin() + edges + 1);
        base.edges.insert(base.edges.end(), tail.edges.begin(), tail.edges.begin() + edges);
        return base;
    };
    const std::array wanted{prefix(0, tails[0].edges.size()), prefix(1, tails[1].edges.size())};

    const auto place_at = [&](TrafficOccupant& robot, std::uint32_t at) {
        const auto& position = graph.nodes[at];
        robot.node = position.id;
        robot.pose = ObservedTrafficPose{position.x, position.y, {}, 0};
    };
    std::vector<TrafficOccupant> fleet;
    for (const auto& [id, at] : fixture.at("positions").items()) {
        const bool active = id == "amr-04" || id == "amr-06";
        auto& robot = fleet.emplace_back(TrafficOccupant{id, graph.map_id, {}, !active, active, 0.55});
        place_at(robot, node(at.get<std::string>()));
    }
    const auto state_at = [&](std::size_t member, std::size_t index) {
        auto& robot = *std::ranges::find(fleet, robots[member], &TrafficOccupant::robot);
        place_at(robot, held[member].nodes[index]);
        robot.pose->order = missions[member] + "-s0";
        robot.pose->sequence = static_cast<std::uint32_t>(2 * index);
    };
    state_at(0, held[0].reached);
    state_at(1, held[1].reached);
    const std::array stopped{
        StoppedPassage{tails[0].nodes, {5, 153'712}, opposing_passage_edges(paths[0], paths[1]), true},
        StoppedPassage{tails[1].nodes, {4, 130'847}, opposing_passage_edges(paths[1], paths[0]), true},
    };
    const auto choose = [&] {
        std::array<PassageTiming, 2> timings;
        for (std::size_t i = 0; i < wanted.size(); ++i) {
            const auto edges = std::span(tails[i].edges);
            // Остановка у цели на встречном ребре не освобождает проезд.
            timings[i] = {window.remaining_time(edges.first(1), {0, 1}),
                          window.remaining_time(edges.subspan(1), {0, 1}), stopped[i].rank,
                          !stopped[i].shared[edges.size() - 1] && gate.check(graph, fleet, held, wanted[i]).granted};
        }
        return plan_opposing_passage(window, timings, stopped, [&](std::size_t i, std::size_t end) {
            const auto& other = tails[1 - i].nodes;
            return std::ranges::find(other, tails[i].nodes[end]) == other.end() &&
                gate.check(graph, fleet, held, prefix(i, end)).granted;
        });
    };

    SECTION("selecting a full route preserves the checked exit from the opposing road") {
        REQUIRE(gate.check(graph, fleet, held, wanted[1]).granted);
        const auto first = choose();
        REQUIRE(first);
        CHECK(first->member == 1);
        REQUIRE(first->edges == 3); // n048 → n083 → n049 → n046.
        CHECK(first->shared == stopped[1].shared);

        auto grant = prefix(1, first->edges);
        const auto anchor = held[1].reached;
        // Повторная проверка перед записью журнала сохраняет проверенную границу.
        CHECK(window.junction_end(std::span(held[1].nodes).subspan(anchor), std::span(grant.nodes).subspan(anchor),
            first->edges, false, [&](auto i) { return i == first->edges; }, first->shared) == first->edges);
        held[1] = std::move(grant);
        held[1].reached = anchor + 2; // n049.
        state_at(1, held[1].reached);
        CHECK_FALSE(gate.check(graph, fleet, held, wanted[0]).granted);
        held[1].reached = anchor + first->edges;
        // Сначала обновился маршрутный прогресс. Для снятия защиты нужен State из n046.
        CHECK_FALSE(gate.check(graph, fleet, held, wanted[0]).granted);
        state_at(1, held[1].reached);
        CHECK(gate.check(graph, fleet, held, wanted[0]).granted);
    }

    SECTION("a parked robot at n046 prevents a grant into the opposing road") {
        auto& parked = *std::ranges::find(fleet, "amr-01", &TrafficOccupant::robot);
        place_at(parked, node("n046"));
        CHECK_FALSE(choose());
    }
}

TEST_CASE("v10 verifies the exit past the opposing group horizon", "[opposing-exit-lookahead][decision-replay]") {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_n006_opposing_exit.json";
    std::ifstream input(file);
    REQUIRE(input.good());
    const auto saved = json::parse(input);
    const auto graph = read_map(saved.at("map"));
    const GrantWindow window(graph, saved.at("map").at("speed").get<double>());
    const FixedRouteGate gate;
    const auto held = saved.at("held").get<std::vector<ProtectedRoute>>();
    auto occupants = saved.at("occupants").get<std::vector<TrafficOccupant>>();
    const auto wanted = saved.at("opposing").at("wanted").get<ProtectedRoute>();
    const auto leader = saved.at("leader").at("wanted").get<ProtectedRoute>();
    const auto& base = *std::ranges::find(held, wanted.robot, &ProtectedRoute::robot);
    const auto& lead_base = *std::ranges::find(held, leader.robot, &ProtectedRoute::robot);
    const auto edges = std::span(wanted.edges).subspan(base.edges.size());
    const auto nodes = std::span(wanted.nodes).subspan(base.edges.size());
    constexpr auto horizon = GrantWindow::intersection_lookahead;
    REQUIRE(edges.size() == horizon + 1);
    REQUIRE(graph.nodes[nodes[horizon]].id == "n019");
    REQUIRE(graph.nodes[nodes.back()].id == "n065");

    GrantWindow::PassageEdges shared;
    for (const auto& claim : saved.at("opposing").at("opposing"))
        shared.set(claim.at("edge_index").get<std::size_t>());
    REQUIRE(shared[horizon - 1]);
    REQUIRE_FALSE(shared[horizon]);

    bool occupied = false;
    SECTION("the exit is clear") { }
    SECTION("a parked robot occupies the exit") {
        occupied = true;
        occupants.push_back({"parked", graph.map_id, "n065", true, false, 0.55});
    }

    // Проверяем реальный префикс №2, включая ребро из n019 в n065.
    const auto exit = opposing_exit_after_lookahead(edges.size(), shared,
        [&](std::size_t i) { return !shared[i] && !window.is_junction(nodes[i + 1]); },
        [&](std::size_t end) {
            auto prefix = wanted;
            prefix.edges.resize(base.edges.size() + end);
            prefix.nodes.resize(prefix.edges.size() + 1);
            return gate.check(graph, occupants, held, prefix).granted;
        });
    CHECK(exit == (occupied ? 0 : horizon + 1));

    const auto lead_nodes = std::span(leader.nodes).subspan(lead_base.edges.size());
    const GrantWindow::PassageEdges lead_shared{saved.at("leader").at("shared_edges").get<unsigned long long>()};
    // При одинаковом прогнозе сохраняется прежний выбор по рангу.
    const std::array stopped{
        StoppedPassage{nodes, {2, 0}, shared, true, exit != 0},
        StoppedPassage{lead_nodes, {1, 0}, lead_shared, true},
    };
    const std::array timings{
        PassageTiming{0, 40'000, stopped[0].rank, exit != 0},
        PassageTiming{0, 40'000, stopped[1].rank, true},
    };
    const auto first = plan_opposing_passage(window, timings, stopped, [&](std::size_t i, std::size_t end) {
        return i == 0 ? end == exit : end == lead_nodes.size() - 1;
    });
    REQUIRE(first);
    CHECK(first->member == (occupied ? 1 : 0));
    CHECK(first->edges == (occupied ? lead_nodes.size() - 1 : horizon + 1));
    CHECK(first->shared == (occupied ? lead_shared : shared));
    if (!occupied) {
        const auto issued = std::span(base.nodes).subspan(base.reached);
        CHECK(matches_opposing_exit_after_lookahead(window, issued, nodes.first(first->edges + 1), first->shared));
        CHECK_FALSE(matches_opposing_exit_after_lookahead(window, issued, nodes.first(horizon + 1), first->shared));
    }
}

TEST_CASE("Opposing exit search stops before the next conflict", "[opposing-exit-lookahead]") {
    constexpr auto horizon = GrantWindow::intersection_lookahead;
    GrantWindow::PassageEdges shared;
    shared.set(horizon - 1);
    // Первый узел за полосой непригоден для остановки.
    const auto safe_stop = [](std::size_t i) { return i >= horizon + 2; };
    CHECK(opposing_exit_after_lookahead(horizon + 3, shared, [](auto) { return true; }, safe_stop) == horizon + 2);
    CHECK(opposing_exit_after_lookahead(horizon + 3, shared,
        [](std::size_t i) { return i < horizon + 1; }, safe_stop) == 0);
    shared.set(0);
    CHECK(opposing_exit_after_lookahead(horizon + 3, shared, [](auto) { return true; }, safe_stop) == 0);
    shared.reset(0);
    shared.set(horizon);
    CHECK(opposing_exit_after_lookahead(horizon + 3, shared, [](auto) { return true; }, safe_stop) == 0);
    shared.reset();
    CHECK(opposing_exit_after_lookahead(horizon + 3, shared, [](auto) { return true; }, safe_stop) == 0);
}

TEST_CASE("v10 can take the side exit while the mission goal is occupied", "[side-exit][decision-replay]") {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_n055_side_exit.json";
    std::ifstream input(file);
    REQUIRE(input.good());
    const auto saved = json::parse(input);
    const auto graph = read_map(saved.at("map"));
    const auto speed = saved.at("map").at("speed").get<double>();
    routing::Router router(graph, speed);
    GrantWindow window(graph, speed);
    const FixedRouteGate gate;
    auto frame = saved.at("nearEarly");
    bool parked_at_exit = false;
    bool expect_exit = false;
    bool peer_at_entry = false;
    bool crossing_reserved = false;
    SECTION("same goal, clear side exit before the other bases reach the junction") { expect_exit = true; }
    SECTION("a parked robot blocks the exit") { parked_at_exit = true; }
    SECTION("another robot has already received the junction") {
        frame = saved.at("afterFourGrant");
        crossing_reserved = true;
    }
    SECTION("a peer can already reach the junction before the exit clears") { peer_at_entry = true; }

    auto held = frame.at("held").get<std::vector<ProtectedRoute>>();
    auto occupants = frame.at("occupants").get<std::vector<TrafficOccupant>>();
    const auto wanted = frame.at("wanted").get<ProtectedRoute>();
    const auto* side = "n044";
    const auto stop = graph.find_node(side).value();
    if (parked_at_exit) occupants.push_back({"parked", graph.map_id, side, true, false, 0.55});
    if (peer_at_entry) {
        const auto entrance = graph.find_node("n043").value();
        auto& peer = *std::ranges::find(held, "amr-01", &ProtectedRoute::robot);
        peer.nodes = {entrance};
        peer.edges.clear();
        peer.reached = 0;
        auto& occupant = *std::ranges::find(occupants, "amr-01", &TrafficOccupant::robot);
        occupant.node = graph.nodes[entrance].id;
        occupant.pose = ObservedTrafficPose{graph.nodes[entrance].x, graph.nodes[entrance].y, {}, 0};
    }

    const auto& base = *std::ranges::find(held, wanted.robot, &ProtectedRoute::robot);
    const auto direct = gate.plan_extension(graph, occupants, held, wanted, [](auto) { return false; });
    REQUIRE_FALSE(direct.granted);
    const auto approach = side_exit_approach(graph, router, window, occupants, held, wanted, direct,
        [&](auto node) { return node == stop; });
    if (!expect_exit) {
        CHECK_FALSE(approach);
        if (crossing_reserved) {
            // Даже если выбор объезда начался на старом кадре,
            // уже выданная чужая base остаётся в силе.
            auto old_denial = direct;
            old_denial.blocking_robot = saved.at("nearEarly").at("gate").at("blocker").get<std::string>();
            CHECK_FALSE(side_exit_approach(graph, router, window, occupants, held, wanted, old_denial,
                [&](auto node) { return node == stop; }));
        }
        return;
    }

    // Проверяем только base до n044. n060 остаётся целью в horizon.
    REQUIRE(approach);
    CHECK(approach->released_edges == 2);
    REQUIRE(approach->route.nodes.size() > 3);
    CHECK(graph.nodes[approach->route.nodes.front()].id == "n055");
    CHECK(graph.nodes[approach->route.nodes[1]].id == "n006");
    CHECK(approach->route.nodes[2] == stop);
    CHECK(approach->route.nodes.back() == wanted.nodes.back());
    auto selected = base;
    selected.edges.insert(selected.edges.end(), approach->route.edges.begin(), approach->route.edges.begin() + 2);
    selected.nodes.insert(selected.nodes.end(), approach->route.nodes.begin() + 1, approach->route.nodes.begin() + 3);
    CHECK(gate.check(graph, occupants, held, selected).granted);
    auto continuation = selected;
    continuation.edges.insert(continuation.edges.end(), approach->route.edges.begin() + 2, approach->route.edges.end());
    continuation.nodes.insert(continuation.nodes.end(), approach->route.nodes.begin() + 3, approach->route.nodes.end());
    CHECK_FALSE(gate.check(graph, occupants, held, continuation).granted);

    // До подтверждения прибытия текущая выдача по-прежнему защищена.
    *std::ranges::find(held, wanted.robot, &ProtectedRoute::robot) = selected;
    CHECK_FALSE(side_exit_approach(graph, router, window, occupants, held, continuation, direct,
        [&](auto node) { return node == stop; }));

    // После State в n044 и ухода соседа с цели обычная выдача
    // продолжает тот же заказ с сохранённым уже пройденным префиксом.
    auto& arrived = *std::ranges::find(held, wanted.robot, &ProtectedRoute::robot);
    arrived.reached = arrived.edges.size();
    continuation.reached = arrived.reached;
    auto& nearby = *std::ranges::find(occupants, wanted.robot, &TrafficOccupant::robot);
    nearby.node = side;
    nearby.pose = ObservedTrafficPose{graph.nodes[stop].x, graph.nodes[stop].y, {},
        static_cast<std::uint32_t>(2 * arrived.reached)};
    auto& blocker = *std::ranges::find(held, direct.blocking_robot, &ProtectedRoute::robot);
    const auto cleared = graph.find_node("n074").value();
    blocker.nodes = {cleared};
    blocker.edges.clear();
    blocker.reached = 0;
    auto& departed = *std::ranges::find(occupants, direct.blocking_robot, &TrafficOccupant::robot);
    departed.node = graph.nodes[cleared].id;
    departed.pose = ObservedTrafficPose{graph.nodes[cleared].x, graph.nodes[cleared].y, {}, 0};
    CHECK(gate.plan_extension(graph, occupants, held, continuation, [](auto) { return true; }, &router).granted);
}

TEST_CASE("A confirmed transit departure can start before taking a long detour",
          "[transit-yield-start][decision-replay]") {
    const auto path = std::filesystem::path(__FILE__).parent_path() / "fixtures/transit_exit_start.json";
    std::ifstream input(path);
    REQUIRE(input.good());
    const auto fixture = json::parse(input);
    const auto graph = read_map(fixture.at("map"));
    const auto speed = fixture.at("map").at("speed").get<double>();
    routing::Router router(graph, speed);
    const TimedDetourPlanner planner(graph, speed);
    auto frame = fixture.at("frame");

    // Сохранённый кадр WSL. Робот принял P–J–Q, но ещё не сообщил driving=true.
    const auto recorded = replay_frame(graph, router, planner, frame);
    REQUIRE(recorded.detour);
    CHECK(recorded.detour->nodes == std::vector<std::uint32_t>{1, 6, 4});

    // Начало выезда может отложить объезд. Резерв J пока удерживается.
    auto& clearance = frame["transit_clearance"];
    clearance["start_left_ms"] = 900;
    const auto waiting = replay_frame(graph, router, planner, frame, false);
    REQUIRE(waiting.wait);
    CHECK_FALSE(waiting.granted);
    CHECK(waiting.released_nodes == 1);
    CHECK(waiting.wait->until == Clock::time_point{} + std::chrono::milliseconds(29596));

    // ACK в потоке миссий уже подтверждает эти рёбра, даже если поток State отстал.
    auto states_lag = frame;
    states_lag["observations"]["amr-06"].erase("confirmed_exit_edges");
    CHECK(replay_frame(graph, router, planner, states_lag, false).wait.has_value());

    SECTION("The robot misses the start deadline") {
        clearance["start_left_ms"] = 0;
    }
    SECTION("The complete exit would exceed the original wait budget") {
        clearance["left_ms"] = 9000;
    }
    const auto detour = replay_frame(graph, router, planner, frame, false);
    REQUIRE(detour.detour);
    CHECK(detour.detour->nodes == recorded.detour->nodes);
}

TEST_CASE("A State at parking keeps waiting on the captured transit departure", "[transit-yield-arrival][decision-replay]") {
    const auto path = std::filesystem::path(__FILE__).parent_path() / "fixtures/transit_exit_arrival.json";
    std::ifstream input(path);
    REQUIRE(input.good());
    const auto fixture = json::parse(input);
    const auto graph = read_map(fixture.at("map"));
    const auto speed = fixture.at("map").at("speed").get<double>();
    routing::Router router(graph, speed);
    const TimedDetourPlanner planner(graph, speed);
    auto frame = fixture.at("frame");

    // В журнале 9d268b2 State уже показывает остановку у Q, но lastNodeId ещё J.
    const auto recorded = replay_frame(graph, router, planner, frame);
    REQUIRE(recorded.detour);
    CHECK(recorded.detour->nodes == std::vector<std::uint32_t>{1, 6, 4});

    // Новый признак приходит из того же State. Сохранённые резервы ещё действуют.
    frame["transit_clearance"]["awaiting_arrival"] = true;
    const auto waiting = replay_frame(graph, router, planner, frame, false);
    REQUIRE(waiting.wait);
    CHECK_FALSE(waiting.granted);
    CHECK(waiting.released_nodes == 1);
    CHECK(waiting.wait->until == Clock::time_point{} + std::chrono::milliseconds(16906));
}

TEST_CASE("v10 short routes open after the parked robots yield", "[transit-yield][transit-yield-v10]") {
    const auto fixture = std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_transit_yield.json";
    std::ifstream input(fixture);
    REQUIRE(input.good());
    const auto saved = json::parse(input);
    const auto graph = read_map(saved.at("map"));
    const auto speed = saved.at("map").at("speed").get<double>();
    routing::Router router(graph, speed);
    const GrantWindow window(graph, speed);
    for (const auto* key : {"sharedBlockers", "oneBlocker"}) {
        CAPTURE(key);
        const auto& frame = saved.at(key);
        auto occupants = frame.at("occupants").get<std::vector<TrafficOccupant>>();
        const auto held = frame.at("held").get<std::vector<ProtectedRoute>>();
        const auto goals = frame.at("goals").get<std::vector<std::uint32_t>>();
        const auto idle = frame.at("idle").get<std::vector<std::string>>();
        const auto wanted = frame.at("wanted").get<ProtectedRoute>();
        const auto direct = router.path_seconds(std::span(wanted.edges).subspan(wanted.reached));
        const auto detour = frame.at("detourSeconds").get<double>();
        std::vector<ParkingContinuation> exits;
        for (const auto& base : held) {
            const auto goal = graph.find_node(frame.at("stepGoals").at(base.robot).get<std::string>());
            REQUIRE(goal);
            if (base.nodes.back() != *goal) exits.push_back({base.nodes.back(), *goal, false, base.robot});
        }
        const TransitSnapshot snapshot{occupants, held, goals, exits};

        REQUIRE_FALSE(FixedRouteGate{}.check(graph, occupants, held, wanted).granted);
        const auto plan = plan_transit_yield(graph, router, window, snapshot, wanted, idle, detour - direct);
        REQUIRE(plan);
        REQUIRE(plan->moves.size() == (std::string_view(key) == "sharedBlockers" ? 2 : 1));
        CHECK(plan->seconds + direct < detour);
        std::set<std::string> starts;
        for (const auto& move : plan->moves) {
            const auto from = graph.nodes[move.route.nodes.front()].id;
            CAPTURE(move.robot, from, graph.nodes[move.route.nodes.back()].id);
            starts.insert(from);
            // Служебный путь должен быть проходим и в очередном реальном снимке.
            REQUIRE(transit_parking_path(graph, router, window, snapshot, move.robot,
                                         move.route.nodes.front(), move.route.nodes.back()));
            const auto peer = std::ranges::find(occupants, move.robot, &TrafficOccupant::robot);
            REQUIRE(peer != occupants.end());
            peer->node = graph.nodes[move.route.nodes.back()].id;
            peer->pose.reset();
        }
        if (std::string_view(key) == "sharedBlockers") CHECK(starts == std::set<std::string>{"n084", "n086"});
        else CHECK(starts == std::set<std::string>{"n079"});
        CHECK(FixedRouteGate{}.check(graph, occupants, held, wanted).granted);
    }
}

TEST_CASE("A transit yield can start from n005 and cross to safe parking", "[transit-first-grant][decision-replay]") {
    const auto fixture = std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_transit_yield.json";
    std::ifstream input(fixture);
    REQUIRE(input.good());
    const auto saved = json::parse(input);
    const auto graph = read_map(saved.at("map"));
    const auto speed = saved.at("map").at("speed").get<double>();
    routing::Router router(graph, speed);
    const GrantWindow window(graph, speed);
    const auto node = [&](const std::string& id) { return graph.find_node(id).value(); };

    // Маршруты из журнала AddMission для m-wy1vy5yl и служебной уступки.
    const auto recorded = [&](std::string robot, std::string key, std::initializer_list<std::string> ids) {
        ProtectedRoute route{std::move(robot), std::move(key), graph.map_id, graph.version, {}, {}, 0};
        for (const auto& id : ids) {
            if (!route.nodes.empty())
                route.edges.push_back(graph.edge_index.at(graph.nodes[route.nodes.back()].id + "_" + id));
            route.nodes.push_back(node(id));
        }
        return route;
    };
    const auto waiting = recorded("amr-02", "wait/0/s0",
        {"n054", "n005", "n055", "n006", "n018", "n007", "n050", "n008", "n070"});
    const auto departure = recorded("amr-01", "yield/0/s0",
        {"n005", "n055", "n006", "n018", "n007", "n050", "n008", "n040", "n059"});
    auto blockers = std::vector<TrafficOccupant>{
        {"amr-01", graph.map_id, "n005", true, false, 0.55},
        {"amr-02", graph.map_id, "n054", true, true, 0.55},
        {"amr-03", graph.map_id, "n062", true, false, 0.55},
        {"amr-04", graph.map_id, "n001", true, false, 0.55},
        {"amr-05", graph.map_id, "n023", true, false, 0.55},
        {"amr-06", graph.map_id, "n065", true, false, 0.55},
    };
    const std::array bases{recorded("amr-02", waiting.key, {"n054"}),
                           recorded("amr-01", departure.key, {"n005"})};
    REQUIRE(window.approach_end(departure.nodes) == 1);
    REQUIRE(window.inside_corridor(node("n055")));
    REQUIRE_FALSE(FixedRouteGate{}.check(graph, blockers, bases, waiting).granted);

    SECTION("only the checked parking stop can end the first grant") {
        const std::array goals{node("n070")};
        const std::array exits{ParkingContinuation{node("n054"), node("n070"), false, "amr-02"}};
        std::vector<TransitPassage> passages;
        for (auto edge : waiting.edges) passages.push_back({"amr-02", edge});
        const auto selected = plan_transit_yield(graph, router, window,
            {blockers, std::span(bases).first(1), goals, exits, passages}, waiting,
            std::array<std::string, 1>{"amr-01"}, TransitYield::max_wait_seconds);
        REQUIRE(selected);
        REQUIRE(selected->moves.size() == 1);
        // Свободная боковая ветка позволяет уехать на одно ребро вместо дальнего кармана n059.
        const auto& nearby = selected->moves.front().route;
        REQUIRE(nearby.nodes.size() == 2);
        CHECK(nearby.nodes.front() == node("n005"));
        CHECK_FALSE(std::ranges::contains(waiting.nodes, nearby.nodes.back()));

        // Полностью проверенный длинный выезд по-прежнему допустим, если ближний вариант закрыт.
        const auto old = FixedRouteGate{}.plan_extension(graph, blockers, bases, departure,
            [](auto) { return false; }, nullptr, nullptr, false, &window, true);
        REQUIRE(old.reason == "no safe stop before the first junction");
        const auto grant = transit_departure_grant(graph, window, blockers, bases, departure);
        REQUIRE(grant.granted);
        CHECK(grant.released_nodes == departure.nodes.size());

        // Пока AMR 01 держит base через общий проезд, AMR 02 остаётся в n054.
        const std::array in_use{bases.front(), departure};
        CHECK_FALSE(FixedRouteGate{}.check(graph, blockers, in_use, waiting).granted);
        blockers.front().node = "n059";
        const std::array arrived{bases.front(), recorded("amr-01", departure.key, {"n059"})};
        CHECK(FixedRouteGate{}.check(graph, blockers, arrived, waiting).granted);
    }

    SECTION("an occupied intersection prevents the complete grant") {
        blockers.push_back({"parked", graph.map_id, "n006", true, false, 0.55});
        CHECK_FALSE(transit_departure_grant(graph, window, blockers, bases, departure).granted);
    }

    SECTION("a free node on the waiting route is unsuitable for parking") {
        std::vector<TransitPassage> passages;
        for (auto edge : waiting.edges) passages.push_back({"amr-02", edge});
        CHECK_FALSE(transit_parking_path(graph, router, window,
            {blockers, std::span(bases).first(1), {}, {}, passages}, "amr-01", node("n005"), node("n055")));
    }
}

TEST_CASE("v10 transit yield uses a free waypoint off the waiting route",
          "[transit-nearest-waypoint][decision-replay]") {
    const auto fixture = std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_transit_yield.json";
    std::ifstream input(fixture);
    REQUIRE(input.good());
    const auto saved = json::parse(input);
    const auto graph = read_map(saved.at("map"));
    const auto speed = saved.at("map").at("speed").get<double>();
    routing::Router router(graph, speed);
    const GrantWindow window(graph, speed);
    const auto node = [&](const std::string& id) { return graph.find_node(id).value(); };
    const auto lane = [&](const std::string& id) { return graph.edge_index.at(id); };

    // Ручная заявка m-7682zfw1. Два робота стоят на её пути, третий закрывает карман n066.
    const std::array occupants{
        TrafficOccupant{"amr-01", graph.map_id, "n012", true, false, 0.55},
        TrafficOccupant{"amr-02", graph.map_id, "n019", true, false, 0.55},
        TrafficOccupant{"amr-03", graph.map_id, "n062", true, false, 0.55},
        TrafficOccupant{"amr-04", graph.map_id, "n001", true, false, 0.55},
        TrafficOccupant{"amr-05", graph.map_id, "n023", true, false, 0.55},
        TrafficOccupant{"amr-06", graph.map_id, "n065", true, true, 0.55},
    };
    const ProtectedRoute base{"amr-06", "wait/0/s0", graph.map_id, graph.version, {node("n065")}, {}, 0};
    const ProtectedRoute wanted{"amr-06", base.key, graph.map_id, graph.version,
        {node("n065"), node("n019"), node("n086"), node("n001"), node("n052"), node("n079")},
        {lane("n065_n019"), lane("n019_n086"), lane("n086_n001"), lane("n001_n052"), lane("n052_n079")}, 0};
    const std::array goals{node("n079")};
    const std::array exits{ParkingContinuation{node("n065"), node("n079"), false, "amr-06"}};
    const std::array<std::string, 2> idle{"amr-02", "amr-04"};
    TransitSnapshot frame{occupants, std::span(&base, 1), goals, exits};

    SECTION("the two blockers can each move one edge off the waiting route") {
        REQUIRE(window.inside_corridor(node("n085")));
        REQUIRE(window.inside_corridor(node("n056")));
        const auto plan = plan_transit_yield(graph, router, window, frame, wanted, idle, 30);
        REQUIRE(plan);
        REQUIRE(plan->moves.size() == 2);
        CHECK(plan->seconds < 10);
        auto parked = occupants;
        std::map<std::string, std::string> stops;
        for (const auto& move : plan->moves) {
            const auto stop = graph.nodes[move.route.nodes.back()].id;
            stops.emplace(move.robot, stop);
            auto robot = std::ranges::find(parked, move.robot, &TrafficOccupant::robot);
            REQUIRE(robot != parked.end());
            const ProtectedRoute home{move.robot, "clear/0/s0", graph.map_id, graph.version,
                {move.route.nodes.front()}, {}, 0};
            const ProtectedRoute departure{move.robot, home.key, graph.map_id, graph.version,
                move.route.nodes, move.route.edges, 0};
            const std::array issued{base, home};
            REQUIRE(transit_departure_grant(graph, window, parked, issued, departure).granted);
            robot->node = stop;
        }
        CHECK(stops.at("amr-02") == "n085");
        CHECK(stops.at("amr-04") == "n056");
        CHECK(FixedRouteGate{}.check(graph, parked, std::span(&base, 1), wanted).granted);
    }

    SECTION("an active passage keeps the nearest waypoint available for its owner") {
        const std::array passages{TransitPassage{"amr-03", lane("n085_n012")}};
        frame.passages = passages;
        CHECK_FALSE(transit_parking_path(graph, router, window, frame, "amr-02", node("n019"), node("n085")));
        const auto plan = plan_transit_yield(graph, router, window, frame, wanted, idle, 30);
        REQUIRE(plan);
        const auto amr02 = std::ranges::find(plan->moves, "amr-02", &TransitMove::robot);
        REQUIRE(amr02 != plan->moves.end());
        CHECK(amr02->route.nodes.back() == node("n042"));
    }
}

TEST_CASE("A waypoint beside an active edge must leave body clearance", "[transit-nearest-waypoint]") {
    Graph graph{.map_id = "test", .version = 1};
    graph.nodes = {{"wait", -3, 0}, {"blocker", 0, 0}, {"goal", 4, 0}, {"stop", 0, 3},
        {"pocket", 0, 6}, {"near", -2, 3.8}, {"far", 2, 3.8}};
    for (std::uint32_t i = 0; i < graph.nodes.size(); ++i)
        graph.node_index.emplace(graph.nodes[i].id, i);
    graph.edges = {{"approach", 0, 1, 3}, {"through", 1, 2, 4}, {"park", 1, 3, 3},
        {"back", 3, 1, 3}, {"pocket", 3, 4, 3}, {"leave", 4, 3, 3}, {"cross", 5, 6, 4}};
    routing::Router router(graph, 1.0);
    const GrantWindow window(graph, 1.0);
    const std::array occupants{
        TrafficOccupant{"waiter", "test", "wait", true, true, 0.55},
        TrafficOccupant{"parked", "test", "blocker", true, false, 0.55},
        TrafficOccupant{"peer", "test", "near", true, true, 0.55},
    };
    const std::array bases{ProtectedRoute{"waiter", "wait/0/s0", "test", 1, {0}, {}, 0},
                           ProtectedRoute{"peer", "peer/0/s0", "test", 1, {5}, {}, 0}};
    TransitSnapshot frame{occupants, bases, {}, {}};
    REQUIRE(transit_parking_path(graph, router, window, frame, "parked", 1, 3));

    // У пересекающего ребра другие ID узлов, но корпус в stop перекроет его.
    const std::array passages{TransitPassage{"peer", 6}};
    frame.passages = passages;
    CHECK_FALSE(transit_parking_path(graph, router, window, frame, "parked", 1, 3));
}

TEST_CASE("A pocket next to the blocker needs only one released edge", "[transit-first-grant]") {
    Graph graph{.map_id = "test", .version = 1};
    graph.nodes = {{"wait", -3, 0}, {"blocker", 0, 0}, {"goal", 4, 0}, {"pocket", 0, 3}};
    for (std::uint32_t i = 0; i < graph.nodes.size(); ++i)
        graph.node_index.emplace(graph.nodes[i].id, i);
    graph.edges = {{"approach", 0, 1, 3}, {"through", 1, 2, 4}, {"park", 1, 3, 3}, {"leave", 3, 1, 3}};
    routing::Router router(graph, 1.0);
    const GrantWindow window(graph, 1.0);
    const std::array occupants{
        TrafficOccupant{"waiter", "test", "wait", true, true, 0.55},
        TrafficOccupant{"parked", "test", "blocker", true, false, 0.55},
    };
    const ProtectedRoute base{"waiter", "wait/0/s0", "test", 1, {0}, {}, 0};
    const ProtectedRoute waiting{"waiter", base.key, "test", 1, {0, 1, 2}, {0, 1}, 0};
    const std::array goals{2U};
    const auto selected = plan_transit_yield(graph, router, window, {occupants, std::span(&base, 1), goals, {}},
        waiting, std::array<std::string, 1>{"parked"}, 12);
    REQUIRE(selected);
    REQUIRE(selected->moves.size() == 1);

    // Уже соседний узел освобождает проезд. Дальнейший маршрут в base не нужен.
    const auto& route = selected->moves.front().route;
    CHECK(route.nodes == std::vector<std::uint32_t>{1, 3});
    const std::array issued{base, ProtectedRoute{"parked", "yield/0/s0", "test", 1, {1}, {}, 0}};
    const ProtectedRoute departure{"parked", issued.back().key, "test", 1, route.nodes, route.edges, 0};
    const auto grant = transit_departure_grant(graph, window, occupants, issued, departure);
    REQUIRE(grant.granted);
    CHECK(grant.released_nodes == 2);
}

TEST_CASE("Replay keeps the last fraction of a traffic wait", "[decision-replay]") {
    const Clock::time_point tick{};
    DetourWait w{"A/1", "B", "B/1", 2, tick + std::chrono::microseconds(1), "peer moving"};
    CHECK(replay::wait_record(&w, tick).at("left_ms").get<int>() == 1);
    CHECK(replay::wait_record(&w, w.until).at("left_ms").get<int>() == 0);
    CHECK(replay::wait_record(nullptr, tick).is_null());
}

TEST_CASE("Replay records a confirmed order between fresh observations", "[decision-replay][detour-state-wait]") {
    const Clock::time_point tick{};
    const DetourOrder order{10, 4};
    const DetourWait waiting{"A/1", "B", "B/1", 2, tick + std::chrono::seconds(3), "peer moving", order};
    const auto saved = replay::wait_record(&waiting, tick);
    CHECK(saved.at("blocker_order").get<DetourOrder>() == order);
    CHECK(saved.at("left_ms").get<int>() == 3'000);

    // Устаревший кадр сохраняет заказ для ожидания. Прогноз по нему не строится.
    const auto between_states = replay::observation({false, std::nullopt, order});
    CHECK_FALSE(between_states.at("fresh").get<bool>());
    CHECK(between_states.at("progress").is_null());
    CHECK(between_states.at("moving_order").get<DetourOrder>() == order);
}

TEST_CASE("Replay keeps the SIPP path associated with a saved wait", "[decision-replay][ready-opposing-detour]") {
    const Clock::time_point tick{};
    const DetourWait wait{"A/1", "B", "B/1", 0, tick + std::chrono::seconds(3),
                          "peer moving", DetourOrder{1, 2}, {0, 1, 3}};
    CHECK(replay::wait_record(&wait, tick).at("timed_path").get<std::vector<std::uint32_t>>() == wait.timed_path);
}

TEST_CASE("Replay distinguishes a clear path from a denied stopping point", "[decision-replay]") {
    Graph g;
    g.map_id = "test";
    g.version = 1;
    g.nodes = {{"A"}, {"B"}};
    g.edges = {{"AB", 0, 1, 2}};
    g = read_map(replay::map_record(g, 1));
    ProtectedRoute base{"r", "m/s0", "test", 1, {0}, {}, 0};
    auto wanted = base;
    wanted.nodes.push_back(1);
    wanted.edges.push_back(0);
    GateResult allowed{true, "", 2};
    const bool occupied = GENERATE(false, true);
    std::vector<TrafficOccupant> occupants{{"r", "test", "A", true, true}};
    json f{{"wanted", wanted}, {"held", std::vector{base}}, {"router", false},
           {"confirm", false}, {"remaining", 0}, {"prior_wait", nullptr}};
    if (occupied) {
        // Стоящий B закрывает сам путь, до выбора конца base дело не доходит.
        occupants.push_back({"parked", "test", "B", true, false});
        allowed = {false, "node B is reserved by robot parked", 1, {}, {}, "parked"};
    } else {
        const auto case_id = GENERATE(0, 1, 2);
        const bool shared = case_id != 0;
        const bool group_first = case_id == 2;
        f["opposing"] = json::array();
        if (shared) {
            for (const bool future : {false, true})
                f["opposing"].push_back({{"edge_index", 0}, {"future", future}});
        }
        if (group_first) f["group_stop"] = {{"first", true}, {"edge_limit", 1}};
        if (!shared || group_first) f["parking"]["1"] = true;
        f["clears_future"] = false;
        f["window_edges"] = shared && !group_first ? 0 : 1;
    }
    f["occupants"] = occupants;
    f["gate"] = replay::gate_record(allowed, {});
    routing::Router router(g, 1);
    replay_frame(g, router, TimedDetourPlanner(g, 1), f);
}

TEST_CASE("First approach falls back when stopping at C would close an exit",
          "[first-junction-base][decision-replay]") {
    Graph g;
    g.map_id = "test";
    g.version = 1;
    g.nodes = {{"A"}, {"B"}, {"C"}, {"X"}, {"D"}, {"P"}};
    g.edges = {{"AB",0,1,1}, {"BC",1,2,1}, {"CX",2,3,1}, {"XD",3,4,1}, {"PX",5,3,1}};
    g = read_map(replay::map_record(g, 1));
    ProtectedRoute start{"r", "m/s0", "test", 1, {0}, {}, 0};
    ProtectedRoute path{"r", "m/s0", "test", 1, {0,1,2,3,4}, {0,1,2,3}, 0};
    const bool b_free = GENERATE(false, true);
    // Участок A–B–C свободен, но парковка в C перекроет чужой выезд.
    // Проверяем конечную выдачу: до B или сохранение старта.
    json frame{{"wanted", path}, {"held", std::vector{start}},
               {"occupants", std::vector<TrafficOccupant>{{"r", "test", "A", true, true}}},
               {"router", false}, {"confirm", false}, {"prior_wait", nullptr}, {"stage_first_base", true},
               {"can_wait", {{"1", true}, {"2", true}}}, {"parking", {{"1", b_free}, {"2", false}}},
               {"opposing", json::array()}, {"clears_future", false}, {"remaining", 0},
               {"gate", replay::gate_record(GateResult{true, "", 3}, {})}, {"window_edges", b_free ? 1 : 0}};
    routing::Router router(g, 1);
    replay_frame(g, router, TimedDetourPlanner(g, 1), frame);
}

TEST_CASE("Replay keeps a following stop at the first approach boundary",
          "[following-departure][decision-replay]") {
    Graph g;
    g.map_id = "test";
    g.version = 1;
    g.nodes = {{"A"}, {"P"}, {"X"}, {"G"}, {"S"}, {"B"}};
    g.edges = {{"AP",0,1,1}, {"PX",1,2,1}, {"XG",2,3,1}, {"SX",4,2,1}, {"BA",5,0,1}};
    g = read_map(replay::map_record(g, 1));
    const ProtectedRoute base{"first", "first/s0", "test", 1, {0}, {}, 0};
    const ProtectedRoute follower{"second", "second/s0", "test", 1, {5}, {}, 0};
    const ProtectedRoute wanted{"first", "first/s0", "test", 1, {0, 1, 2, 3}, {0, 1, 2}, 0};
    const bool confirmed = GENERATE(false, true);
    json frame{{"wanted", wanted}, {"held", std::vector{base, follower}},
               {"occupants", std::vector<TrafficOccupant>{{"first", "test", "A", true, true},
                                                         {"second", "test", "B", true, true}}},
               {"router", false}, {"confirm", false}, {"prior_wait", nullptr},
               {"stage_first_base", true}, {"stage_junction", true},
               {"remaining", 0}, {"clears_future", false},
               {"can_wait", {{"1", false}}}, {"following_stops", {{"0/1/2", true}}}};
    if (confirmed) {
        // P также нужен попутному роботу. Проверяем выбор P и конечную границу выдачи.
        frame["allow_following_approach"] = true;
        frame["parking"] = {{"1", true}};
        frame["opposing"] = json::array();
        frame["window_edges"] = 1;
        frame["gate"] = replay::gate_record(GateResult{true, "", 2}, {});
    } else {
        // Старый кадр использует прежнее правило первой выдачи.
        frame["gate"] = replay::gate_record(GateResult{false, "no safe stop before the first junction", 1}, {});
    }
    routing::Router router(g, 1);
    replay_frame(g, router, TimedDetourPlanner(g, 1), frame);
}

TEST_CASE("Replay distinguishes a following queue from a crossing claim",
          "[rolling-followers][rolling-junction][decision-replay]") {
    Graph g;
    g.map_id = "test";
    g.version = 1;
    g.nodes = {{"A"}, {"P"}, {"X"}, {"Q"}, {"R"}, {"B"}, {"C"}};
    g.edges = {{"AP",0,1,1}, {"PX",1,2,1}, {"XQ",2,3,1}, {"QR",3,4,1},
               {"BA",5,0,1}, {"CA",6,0,1}, {"BX",5,2,1}};
    g = read_map(replay::map_record(g, 1));
    const ProtectedRoute base{"r", "m/s0", "test", 1, {0, 1}, {0}, 0};
    const ProtectedRoute wanted{"r", "m/s0", "test", 1, {0, 1, 2, 3, 4}, {0, 1, 2, 3}, 0};
    const auto peer_claim = GENERATE(false, true);
    json frame{{"wanted", wanted}, {"held", std::vector{base}},
               {"occupants", std::vector<TrafficOccupant>{{"r", "test", "A", true, false}}},
               {"router", false}, {"confirm", false}, {"prior_wait", nullptr},
               {"stage_junction", true}, {"rolling_candidate", true},
               {"can_wait", {{"1", true}, {"2", !peer_claim}, {"3", true}}}, {"parking", {{"2", true}}},
               {"opposing", json::array()}, {"clears_future", false}, {"remaining", 1'000},
               {"gate", replay::gate_record(GateResult{true, "", wanted.nodes.size()}, {})},
               {"window_edges", peer_claim ? 0 : 2}};
    if (peer_claim && GENERATE(false, true)) {
        // Попутный на P. Боковая заявка в X всё ещё запрещает проезд.
        const bool same_entry = GENERATE(false, true);
        frame["can_wait"]["1"] = false;
        frame["rolling_followers"] = {{"0", true}, {"1", same_entry}};
        if (same_entry) frame["window_edges"] = 2;
    }
    routing::Router router(g, 1);
    replay_frame(g, router, TimedDetourPlanner(g, 1), frame);
}

TEST_CASE("Replay renews a confirmed approach with two released edges",
          "[rolling-junction][decision-replay]") {
    const auto [long_approach, requested, exit_ready, peer_claim] = GENERATE(
        table<bool, bool, bool, bool>({
            {false, false, true, false},
            {true,  false, true, false},
            {true,  true,  true, false},
            {false, false, false, false},
            {true,  true,  false, false},
            {false, false, true, true},
            {true,  true,  true, true},
        }));

    Graph g;
    g.map_id = "test";
    g.version = 1;
    g.nodes = {{"A"}, {"B"}, {"P"}, {"X"}, {"Q"}, {"Y"}, {"G"}, {"C"}, {"D"}};
    // State подтверждает движение от A по выданному A–B–P. Продление
    // включает X и выход Q. Следующее пересечение Y остаётся в horizon.
    g.edges = {{"AB",0,1,long_approach ? 10.0 : 2.0}, {"BP",1,2,2},
               {"PX",2,3,1}, {"XQ",3,4,1}, {"QY",4,5,1}, {"YG",5,6,1},
               {"CA",7,0,1}, {"DA",8,0,1}, {"CX",7,3,1}, {"DY",8,5,1}};
    g = read_map(replay::map_record(g, 1));
    const ProtectedRoute base{"r", "m/s0", "test", 1, {0, 1, 2}, {0, 1}, 0};
    const ProtectedRoute wanted{"r", "m/s0", "test", 1, {0, 1, 2, 3, 4, 5, 6}, {0, 1, 2, 3, 4, 5}, 0};
    const TimedDetourPlanner planner(g, 1);
    const auto remaining = planner.grant_window.state_renewal_time(base.edges, requested);
    REQUIRE(remaining.has_value() == (!long_approach || requested));
    if (!remaining) return;

    // Проверяем ту же границу выдачи, что в журнале. Отклонённый выход
    // или заявка другого робота на X оставляют прежнюю base до P.
    json frame{{"wanted", wanted}, {"held", std::vector{base}},
               {"occupants", std::vector<TrafficOccupant>{{"r", "test", "A", true, false}}},
               {"router", false}, {"confirm", false}, {"prior_wait", nullptr},
               {"base_request", requested}, {"stage_junction", true}, {"rolling_candidate", true},
               {"can_wait", {{"2", true}, {"3", !peer_claim}, {"4", true}}}, {"parking", {{"2", exit_ready}}},
               {"opposing", json::array()}, {"clears_future", false}, {"remaining", *remaining},
               {"gate", replay::gate_record(GateResult{true, "", wanted.nodes.size()}, {})},
               {"window_edges", exit_ready && !peer_claim ? 2 : 0}};
    routing::Router router(g, 1);
    replay_frame(g, router, planner, frame);
}

// Явный запуск по сохранённому control.log. Обычный прогон не требует файла.
TEST_CASE("Replay a captured control decision log", "[.][decision-replay-file]") {
    const char* path = std::getenv("FMS_TRAFFIC_REPLAY_LOG");
    if (!path) SKIP("set FMS_TRAFFIC_REPLAY_LOG to a captured control.log");
    std::ifstream log(path);
    REQUIRE(log.is_open());
    PassHistory history;
    Graph graph;
    std::optional<routing::Router> router;
    std::optional<TimedDetourPlanner> planner;
    std::size_t count = 0, calculated = 0, recorded = 0;
    replay::RobotProgress progress;
    constexpr std::string_view event = "[traffic-cycle] ";
    constexpr std::string_view header = "[traffic-replay-map] ", entry = "[traffic-replay] ";
    for (std::string line; std::getline(log, line);) {
        if (auto pos = line.find(event); pos != line.npos) {
            progress.observe(json::parse(line.substr(pos + event.size())));
            continue;
        }
        if (auto pos = line.find(header); pos != line.npos) {
            progress = {};
            const auto body = json::parse(line.substr(pos + header.size()));
            graph = read_map(body);
            const auto speed = body.at("speed").get<double>();
            planner.emplace(graph, speed);
            router.emplace(graph, speed);
        } else if (auto pos = line.find(entry); pos != line.npos) {
            REQUIRE(planner.has_value());
            const auto f = json::parse(line.substr(pos + entry.size()));
            CAPTURE(count, f.at("mission").dump(), f.at("at_ms").dump());
            // В журнале есть позиции и резервы, но нет полного RobotStatus.
            // Решение проверяем на данных, которые прошли через новый снимок.
            const auto held = f.at("held").get<std::vector<ProtectedRoute>>();
            const auto fleet = f.at("occupants").get<std::vector<TrafficOccupant>>();
            TrafficSnapshot::Bases bases;
            for (const auto& route : held) bases.emplace(route.robot, route);
            // Кадры одного файла проверяем в одном условном сеансе. Полного State в них нет.
            const auto snapshot = history.start_snapshot(1, f.at("at_ms").get<std::int64_t>(), fleet, bases,
                [](const auto&) { return nullptr; });
            REQUIRE(snapshot.held() == held);
            REQUIRE(snapshot.occupants() == fleet);
            if (f.contains("window_edges") && f.value("stage_junction",false)) ++recorded;
            const auto gate = replay_inputs(graph, *router, *planner, f, snapshot.held(), snapshot.occupants(),
                                            true, {}, &calculated, progress.matches(f));
            // Проверяем переход от рассчитанного допуска к действию. В старом кадре
            // нет полного State. Наличие роутера подтверждает остановку, обратное неверно.
            const auto path = f.at("wanted").get<ProtectedRoute>();
            const auto& base = snapshot.base(path.robot);
            const DetourTiming timing{*planner, {}, {}};
            const bool confirmed = f.value("router",false);
            const ContinuationPlanner p({base,path,bases,timing,false,confirmed,false,false});
            const auto decision = p.decide(gate);
            using Action = TrafficDecision::Action;
            if (decision.action == Action::RequestYield) {
                REQUIRE(confirmed);
                REQUIRE_FALSE(gate.wait);
                REQUIRE_FALSE(gate.shorter_tail);
                REQUIRE(decision.edges == 0);
            }
            // При отказе в уступке используем тот же проверенный вариант.
            const auto move = decision.action == Action::RequestYield ? p.travel(gate) : decision;
            const auto issued = base.nodes.size();
            if (!gate.granted || gate.released_nodes <= issued) {
                REQUIRE(move.action == Action::Wait);
                REQUIRE(move.edges == 0);
            } else {
                REQUIRE(move.edges == gate.released_nodes - issued);
                REQUIRE(move.replace_tail == gate.detour.has_value());
                if (gate.detour) REQUIRE(move.edges <= gate.detour->edges.size());
                else REQUIRE(gate.released_nodes <= path.nodes.size());
            }
            ++count;
        }
    }
    REQUIRE(log.eof());
    REQUIRE(count > 0);
    REQUIRE(calculated == recorded);
}

TEST_CASE("v10 crosses n050 while the next claimant is still on its released approach",
          "[first-clear-passage][decision-replay]") {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_first_clear_passage.json";
    std::ifstream input(file);
    REQUIRE(input.is_open());
    const auto saved = json::parse(input);
    const auto graph = read_map(saved.at("map"));
    const TimedDetourPlanner planner(graph, saved.at("map").at("speed").get<double>());
    const auto& window = planner.grant_window;
    const auto& frame = saved.at("first");
    const auto wanted = frame.at("wanted").get<ProtectedRoute>();
    auto held = frame.at("held").get<std::vector<ProtectedRoute>>();
    auto occupants = frame.at("occupants").get<std::vector<TrafficOccupant>>();
    const auto own = std::ranges::find(held, wanted.robot, &ProtectedRoute::robot);
    const auto peer = std::ranges::find(held, "amr-02", &ProtectedRoute::robot);
    REQUIRE(own != held.end());
    REQUIRE(peer != held.end());
    const auto path = std::span(wanted.nodes).subspan(own->edges.size());
    const auto edges = std::span(wanted.edges).subspan(own->edges.size());
    REQUIRE(graph.nodes[path.front()].id == "n050");
    REQUIRE(graph.nodes[path.back()].id == "n057");

    // У №11 подтверждена base до n029. После неё учитываем и более короткий
    // путь, который №11 могла бы выбрать при следующем продлении.
    const auto& sample = saved.at("motion");
    REQUIRE(sample.at("sequence") == peer->reached * 2);
    constexpr auto state_interval = DetourTiming::state_interval;
    auto motion = planner.forecast.progress_at(graph, peer->edges, peer->reached,
        {state_interval - sample.at("age_ms").get<Time>(), sample.at("x").get<double>(),
         sample.at("y").get<double>(), sample.at("theta").get<double>()}, 0.5);
    REQUIRE(motion);
    motion->confirmed_edges = sample.at("confirmed_edges").get<std::size_t>();
    const auto issued = std::span(peer->edges).subspan(peer->reached);
    const auto arrival = window.confirmed_approach_time(issued, *motion, state_interval);
    REQUIRE(arrival);
    std::array peers{GrantWindow::PeerApproach{peer->nodes.back(),
        *arrival - static_cast<Time>(issued.size() + 1)}};

    GrantWindow::PassageEdges shared;
    for (std::size_t i = 0; i + 1 < path.size(); ++i) {
        const auto key = std::to_string(path[i + 1]);
        if (frame.at("can_wait").contains(key)) shared.set(i, !frame.at("can_wait").at(key).get<bool>());
    }
    const auto exit = window.shared_exit(path, edges.size(), shared, [&](auto i) {
        return graph.nodes[path[i]].id == "n057";
    });
    REQUIRE(exit == 5);
    CHECK(window.junction_end(path.first(1), path, exit, true,
        [&](auto i) { return i == exit; }, shared) == exit);
    CHECK(FixedRouteGate{}.check(graph, occupants, held, wanted).granted);
    CHECK(window.clears_before_peers(path, edges, peers));

    SECTION("a rival already at the entry has no spare window") {
        peers[0] = {graph.find_node("n051").value(), 0};
        CHECK_FALSE(window.clears_before_peers(path, edges, peers));
    }
    SECTION("a third robot close to the route also prevents early passage") {
        const std::array three_way{peers[0], GrantWindow::PeerApproach{graph.find_node("n008").value(), 0}};
        CHECK_FALSE(window.clears_before_peers(path, edges, three_way));
    }
    SECTION("a parked robot at the exit still blocks the grant") {
        const auto parked = std::ranges::find(occupants, "amr-03", &TrafficOccupant::robot);
        REQUIRE(parked != occupants.end());
        parked->node = "n057";
        parked->pose.reset();
        CHECK_FALSE(FixedRouteGate{}.check(graph, occupants, held, wanted).granted);
    }
}

TEST_CASE("v10 cannot stage at a contested point even when the approach has no hard reservation",
          "[first-clear-passage][decision-replay]") {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_first_clear_passage.json";
    std::ifstream input(file);
    REQUIRE(input.is_open());
    const auto saved = json::parse(input);
    const auto graph = read_map(saved.at("map"));
    const GrantWindow window(graph, saved.at("map").at("speed").get<double>());
    const auto& frame = saved.at("staging");
    auto wanted = frame.at("wanted").get<ProtectedRoute>();
    const auto held = frame.at("held").get<std::vector<ProtectedRoute>>();
    const auto occupants = frame.at("occupants").get<std::vector<TrafficOccupant>>();
    const auto own = std::ranges::find(held, wanted.robot, &ProtectedRoute::robot);
    REQUIRE(own != held.end());
    wanted.nodes.resize(own->nodes.size() + 3);
    wanted.edges.resize(wanted.nodes.size() - 1);
    const auto path = std::span(wanted.nodes).last(4);
    REQUIRE(graph.nodes[path.front()].id == "n071");
    REQUIRE(graph.nodes[path.back()].id == "n083");
    CHECK(FixedRouteGate{}.check(graph, occupants, held, wanted).granted);
    CHECK(window.stage_before_group(path.first(1), path, 3, 3, [&](std::size_t i) {
        return frame.at("can_wait").at(std::to_string(path[i])).get<bool>();
    }) == 0);
}

TEST_CASE("v10 cannot end a departure from n061 in the opposing lane", "[queued-exit-before-base]") {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_opposing_exit.json";
    std::ifstream input(file);
    REQUIRE(input.is_open());
    const auto graph = read_map(json::parse(input).at("map"));
    const GrantWindow window(graph, 1.0);
    const auto node = [&](const char* id) { return graph.find_node(id).value(); };
    const auto edge = [&](const char* id) { return graph.edge_index.at(id); };
    const auto own = ProtectedRoute{"waiting", "waiting/s1", graph.map_id, graph.version,
                                    {node("n061")}, {}, 0};
    const auto peer = ProtectedRoute{"opposing", "opposing/s0", graph.map_id, graph.version,
                                     {node("n047")}, {}, 0};
    const std::array held{own, peer};
    const std::array fleet{TrafficOccupant{own.robot, graph.map_id, "n061", true, true},
                           TrafficOccupant{peer.robot, graph.map_id, "n047", true, true}};
    const std::array path{node("n061"), node("n049"), node("n046"), node("n072"), node("n047")};
    const std::array edges{edge("n061_n049"), edge("n049_n046"), edge("n046_n072"), edge("n072_n047")};

    auto short_base = own;
    short_base.nodes.insert(short_base.nodes.end(), path.begin() + 1, path.begin() + 3);
    short_base.edges.insert(short_base.edges.end(), edges.begin(), edges.begin() + 2);
    REQUIRE(FixedRouteGate{}.check(graph, fleet, held, short_base).granted);
    CHECK(window.single_access(path.front()) == path[1]);
    CHECK(window.inside_corridor(path[2]));

    // У встречного ещё нет base в n046, но там проходит его единственный
    // подход к n049. Остановка в n046 физически закроет это продолжение.
    TrafficPassages passages;
    passages.add(graph.map_id, "n046", peer.robot, TrafficPassages::Part::UnreleasedTail);
    CHECK(window.junction_end(own.nodes, path, 2, false, [&](auto index) {
        return passages.can_wait(graph.map_id, graph.nodes[path[index]].id, own.robot);
    }) == 0);
}

TEST_CASE("v10 can leave the shared point before a distant reservation clears", "[shared-point-clearance]") {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_shared_point_departure.json";
    std::ifstream input(file);
    REQUIRE(input.is_open());
    const auto saved = json::parse(input);
    const auto graph = read_map(saved.at("map"));
    const auto speed = saved.at("map").at("speed").get<double>();
    routing::Router router(graph, speed);
    const auto planned = saved.at("planned").get<ProtectedRoute>();
    auto occupants = saved.at("occupants").get<std::vector<TrafficOccupant>>();
    std::map<std::string, ProtectedRoute> held;
    for (auto base : saved.at("held").get<std::vector<ProtectedRoute>>()) {
        const auto robot = base.robot;
        held.emplace(robot, std::move(base));
    }

    const auto access = graph.find_node("n070");
    const GrantWindow window(graph, speed);
    const auto wait_at = graph.find_node("n069");
    REQUIRE(access);
    REQUIRE(wait_at);
    bool can_hold = true;
    bool expect_exit = true;
    SECTION("the distant reserve at n012 allows a stop beyond n070") {}
    SECTION("the only entrance is still protected by a different robot") {
        const auto owner = std::ranges::find(occupants, "amr-01", &TrafficOccupant::robot);
        REQUIRE(owner != occupants.end());
        owner->node = "n070";
        owner->pose.reset();
        auto& base = held.at("amr-01");
        base.nodes = {*access};
        base.edges.clear();
        base.reached = 0;
        expect_exit = false;
    }
    SECTION("another robot has a claim on the only usable stop") {
        can_hold = false;
        expect_exit = false;
    }
    // №3 тоже ждёт n058. Проверяем его путь к точке из конца выданной base.
    const std::array waiters{ParkingContinuation{held.at("amr-04").nodes.back(),
                                                 planned.nodes.front(), true, "amr-04"}};
    const ServiceDepartureLimits limits{window, {}, waiters, [&](auto node) { return can_hold && node == *wait_at; }};
    const auto exit = service_departure_route(graph, router, planned, access, occupants, held, true, &limits);
    REQUIRE(exit.has_value() == expect_exit);
    if (exit) {
        CHECK(exit->nodes == std::vector<std::uint32_t>{planned.nodes.front(), *access, *wait_at});

        // После прибытия обычная выдача следующего шага тоже находит n069.
        std::vector<ProtectedRoute> next_held;
        for (const auto& [robot, base] : held)
            if (robot != planned.robot) next_held.push_back(base);
        next_held.push_back({planned.robot, planned.key, graph.map_id, graph.version,
                             {planned.nodes.front()}, {}, 0});
        const auto grant = FixedRouteGate{}.plan_extension(graph, occupants, next_held, planned,
            limits.can_wait, nullptr, nullptr, false, &window, true, [](auto) { return false; });
        CHECK(grant.granted);
        CHECK(grant.released_nodes == exit->nodes.size());
    }
}

TEST_CASE("v10 replay compares a short wait with the recorded detour", "[short-detour-wait][short-detour-replay]") {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_short_detour_wait.json";
    std::ifstream input(file);
    REQUIRE(input.is_open());
    const auto saved = json::parse(input);
    const auto graph = read_map(saved.at("map"));
    const auto speed = saved.at("map").at("speed").get<double>();
    routing::Router router(graph, speed);
    const TimedDetourPlanner planner(graph, speed);
    REQUIRE(saved.at("cases").size() == 3);

    for (const auto& test : saved.at("cases")) {
        CAPTURE(test.at("mission"), test.at("line"));
        const auto& frame = test.at("frame");
        const auto outcome = replay_frame(graph, router, planner, frame, false);
        if (test.at("wait_ms").get<Time>() > 0) {
            // Состояние владельца уже подтверждало выезд. Движение ещё не выдаём.
            REQUIRE(outcome.wait);
            CHECK(outcome.wait->confirmed_exit);
            CHECK(outcome.wait->blocker == test.at("blocker").get<std::string>());
            CHECK(outcome.wait->until - Clock::time_point{} ==
                  std::chrono::milliseconds(test.at("wait_ms").get<Time>()));
            CHECK_FALSE(outcome.granted);
            CHECK_FALSE(outcome.detour);
        } else {
            // Просьба продлить base сама по себе не подтверждает выезд из n085.
            CHECK_FALSE(outcome.wait);
            REQUIRE(outcome.detour);
            CHECK(outcome.detour->nodes == frame.at("gate").at("detour").at("nodes").get<std::vector<std::uint32_t>>());
        }
    }
}

TEST_CASE("v10 waits for the confirmed exit when reversing would take much longer",
          "[expensive-detour-wait][decision-replay]") {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_expensive_detour_wait.json";
    std::ifstream input(file);
    REQUIRE(input.is_open());
    const auto saved = json::parse(input);
    const auto graph = read_map(saved.at("map"));
    const auto speed = saved.at("map").at("speed").get<double>();
    routing::Router router(graph, speed);
    const TimedDetourPlanner planner(graph, speed);
    auto frame = saved.at("at_n080");

    // У №10 подтверждён выезд из n081. Ожидание и прямой остаток
    // выгоднее разворота на 100,5 с. Сохраняем текущую границу base.
    const auto decision = replay_frame(graph, router, planner, frame, false);
    REQUIRE(decision.wait);
    CHECK(decision.wait->blocker == "amr-01");
    CHECK(decision.wait->until == Clock::time_point{} + std::chrono::seconds(30));
    CHECK_FALSE(decision.granted);
    CHECK_FALSE(decision.detour);

    SECTION("the next planning cycle consumes the same deadline") {
        const auto elapsed = std::chrono::seconds(5);
        frame["prior_wait"] = replay::wait_record(&*decision.wait, Clock::time_point{} + elapsed);
        auto& blocker = frame["observations"]["amr-01"];
        blocker["fresh"] = false;
        blocker["progress"] = nullptr;
        const auto next = replay_frame(graph, router, planner, frame, false);
        REQUIRE(next.wait);
        CHECK(next.wait->until == Clock::time_point{} + std::chrono::seconds(25));
    }

    SECTION("the blocker stops before clearing the released lane") {
        frame["prior_wait"] = replay::wait_record(&*decision.wait, Clock::time_point{} + std::chrono::seconds(1));
        frame["observations"]["amr-01"] = {{"fresh", false}, {"progress", nullptr}};
        const auto stopped = replay_frame(graph, router, planner, frame, false);
        CHECK_FALSE(stopped.wait);
        REQUIRE(stopped.detour);
    }

    SECTION("the deadline expires on the same boundary") {
        frame["prior_wait"] = replay::wait_record(&*decision.wait, decision.wait->until);
        const auto expired = replay_frame(graph, router, planner, frame, false);
        CHECK_FALSE(expired.wait);
        REQUIRE(expired.detour);
    }

    SECTION("the blocker has permission to stop at n081 but has not confirmed the exit") {
        auto& blocker = frame["observations"]["amr-01"];
        blocker["confirmed_exit_edges"] = 4;
        blocker["progress"]["confirmed_edges"] = 4;
        const auto unconfirmed = replay_frame(graph, router, planner, frame, false);
        CHECK_FALSE(unconfirmed.wait);
        REQUIRE(unconfirmed.detour);
    }

    SECTION("waiting at the boundary would obstruct the blocker's exit") {
        for (auto& robot : frame["occupants"]) {
            if (robot.at("robot") == "amr-02") robot["radius"] = 2.1;
        }
        const auto obstructed = replay_frame(graph, router, planner, frame, false);
        CHECK_FALSE(obstructed.wait);
    }

    SECTION("a ready opposing robot would still block the direct route") {
        const auto wanted = frame.at("wanted").get<ProtectedRoute>();
        const auto held = frame.at("held").get<std::vector<ProtectedRoute>>();
        const auto current = std::ranges::find(held, wanted.robot, &ProtectedRoute::robot);
        REQUIRE(current != held.end());
        frame["ready_opposing"] = json::array({
            {{"path", std::vector(wanted.nodes.begin() + current->edges.size(), wanted.nodes.end())}, {"queued", true}},
            {{"path", frame.at("gate").at("detour").at("nodes")}, {"queued", false}}
        });
        const auto opposing = replay_frame(graph, router, planner, frame, false);
        CHECK_FALSE(opposing.wait);
        REQUIRE(opposing.detour);
    }

    SECTION("the alternative at n017 is faster than waiting for its own blocker") {
        auto later = saved.at("at_n017");
        const auto detour = replay_frame(graph, router, planner, later, false);
        CHECK_FALSE(detour.wait);
        REQUIRE(detour.detour);
        CHECK(detour.detour->edges == later.at("gate").at("detour").at("edges").get<std::vector<std::uint32_t>>());

        // Даже при новом расчёте без старого дедлайна ожидание здесь проигрывает.
        later["prior_wait"] = nullptr;
        const auto fresh_decision = replay_frame(graph, router, planner, later, false);
        CHECK_FALSE(fresh_decision.wait);
        REQUIRE(fresh_decision.detour);
    }
}

TEST_CASE("v10 allows one confirmation window when the same blocker reaches its base end",
          "[detour-exit-continuation][decision-replay]") {
    const auto fixtures = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    std::ifstream map_input(fixtures / "v10_opposing_exit.json");
    std::ifstream input(fixtures / "v10_reverse_handoff.json");
    REQUIRE(map_input.good());
    REQUIRE(input.good());
    const auto map = json::parse(map_input).at("map");
    const auto graph = read_map(map);
    const auto speed = map.at("speed").get<double>();
    routing::Router router(graph, speed);
    const TimedDetourPlanner planner(graph, speed);
    const auto saved = json::parse(input);
    const auto plan = [&](const json& frame) {
        return replay_frame(graph, router, planner, frame, false);
    };
    const auto first = plan(saved.at("initial"));
    REQUIRE(first.wait);
    CHECK(first.blocking_robot == "amr-04");
    REQUIRE(first.wait->continuation_deadline);

    const auto set_wait = [](json& frame, const DetourWait& wait, Time age) {
        frame["prior_wait"] = replay::wait_record(&wait, Clock::time_point{} + std::chrono::milliseconds(age));
    };
    auto arrival = saved.at("boundary");
    const auto elapsed = arrival.at("at_ms").get<Time>() - saved.at("initial").at("at_ms").get<Time>();
    set_wait(arrival, *first.wait, elapsed);
    const auto review = plan(arrival);
    REQUIRE(review.wait);
    CHECK_FALSE(review.detour);
    CHECK_FALSE(review.granted);
    CHECK(review.blocking_robot == first.blocking_robot);
    REQUIRE(review.wait->review);
    CHECK(review.wait->review->awaiting_extension);
    CHECK(review.wait->review->until == Clock::time_point{} + std::chrono::seconds(1));
    CHECK(review.wait->until + std::chrono::milliseconds(elapsed) == *first.wait->continuation_deadline);

    SECTION("duplicate or missing State cannot extend the confirmation window") {
        set_wait(arrival, *review.wait, 200);
        const auto repeated = plan(arrival);
        REQUIRE(repeated.wait);
        REQUIRE(repeated.wait->review);
        CHECK(repeated.wait->review->until + std::chrono::milliseconds(200) == review.wait->review->until);
        set_wait(arrival, *review.wait, 1'000);
        const auto expired = plan(arrival);
        CHECK_FALSE(expired.wait);
        REQUIRE(expired.detour);
    }
    const auto motion_frame = [&] {
        auto motion = saved.at("motion");
        const auto since_arrival = motion.at("at_ms").get<Time>() - arrival.at("at_ms").get<Time>();
        set_wait(motion, *review.wait, since_arrival);
        return motion;
    };
    const auto clear_distant_detour = [](json& frame) {
        // Оставляем того, кто ждёт, и владельца выезда, открывая дальний объезд.
        for (auto field : {"held", "occupants"}) {
            std::erase_if(frame.at(field).get_ref<json::array_t&>(), [](const auto& peer) {
                return peer.at("robot") != "amr-04" && peer.at("robot") != "amr-06";
            });
        }
    };
    SECTION("the recorded extension leaves only the original approach and then opens the route") {
        const auto motion = motion_frame();
        const auto continuing = plan(motion);
        CHECK_FALSE(continuing.detour);
        REQUIRE(continuing.granted);
        CHECK(continuing.released_nodes == 5); // Подъезд до n081, без въезда в n082.

        auto cleared = saved.at("clear");
        set_wait(cleared, *review.wait, cleared.at("at_ms").get<Time>() - arrival.at("at_ms").get<Time>());
        const auto direct = plan(cleared);
        REQUIRE(direct.granted);
        CHECK_FALSE(direct.wait);
        CHECK_FALSE(direct.detour);
        CHECK(direct.released_nodes == cleared.at("wanted").at("nodes").size());
    }

    SECTION("a confirmed new base continues under the original limit when the detour stays open") {
        auto motion = motion_frame();
        clear_distant_detour(motion);
        const auto continuing = plan(motion);
        REQUIRE(continuing.wait);
        CHECK_FALSE(continuing.granted);
        CHECK(continuing.wait->blocker_order == DetourOrder{10, 2});
        const auto since_arrival = std::chrono::milliseconds(
            motion.at("at_ms").get<Time>() - arrival.at("at_ms").get<Time>());
        CHECK(continuing.wait->until + since_arrival == review.wait->until);

        motion["observations"]["amr-04"] = {{"fresh", false}, {"progress", nullptr}};
        set_wait(motion, *continuing.wait, 200);
        const auto stopped = plan(motion);
        CHECK_FALSE(stopped.wait);
        REQUIRE(stopped.detour);
    }
    SECTION("an arrival without the corresponding State does not start the window") {
        arrival["observations"]["amr-04"].erase("boundary_state_ms");
        const auto unconfirmed = plan(arrival);
        CHECK_FALSE(unconfirmed.wait);
        REQUIRE(unconfirmed.detour);
    }
    SECTION("a locally reserved extension still waits for the robot to confirm it") {
        arrival["held"] = saved.at("motion").at("held");
        clear_distant_detour(arrival);
        const auto reserved = plan(arrival);
        REQUIRE(reserved.wait);
        REQUIRE(reserved.wait->review);
        CHECK(reserved.wait->review->until == review.wait->review->until);
        CHECK_FALSE(reserved.granted);
    }
    SECTION("arrival on a different step does not extend the earlier wait") {
        for (auto& owner : arrival.at("held")) {
            if (owner.at("robot") == "amr-04") owner["key"] = "next-step";
        }
        const auto other_step = plan(arrival);
        CHECK_FALSE(other_step.wait);
        REQUIRE(other_step.detour);
    }
    SECTION("a new owner after the original deadline still selects the recorded detour") {
        const auto late = saved.at("expired_other_owner");
        const auto detour = plan(late);
        CHECK_FALSE(detour.wait);
        REQUIRE(detour.detour);
        CHECK(detour.detour->edges == late.at("gate").at("detour").at("edges").get<std::vector<std::uint32_t>>());
    }
}

TEST_CASE("Wait for the final State of a confirmed exit already at the target",
          "[detour-arrival-confirmation][decision-replay]") {
    const auto path = std::filesystem::path(__FILE__).parent_path() / "fixtures/confirmed_exit_last_state.json";
    std::ifstream input(path);
    REQUIRE(input.good());
    const auto saved = json::parse(input);
    const auto graph = read_map(saved.at("map"));
    const auto speed = saved.at("map").at("speed").get<double>();
    routing::Router router(graph, speed);
    const TimedDetourPlanner planner(graph, speed);
    const auto plan = [&](const json& frame) { return replay_frame(graph, router, planner, frame, false); };

    // State уже даёт позицию у K и driving=false, но последний подтверждённый
    // узел ещё J. Следующее сообщение только подтвердит прибытие к K.
    auto arrival = saved.at("arrival");
    const bool fork = GENERATE(false, true);
    CAPTURE(fork);
    if (fork) {
        // Пересмотр на развилке уже заменил проверку продления base.
        arrival["prior_wait"].erase("review");
        arrival["prior_wait"]["fork_exit"] = true;
    }
    const auto final_review = plan(arrival);
    REQUIRE(final_review.wait);
    CHECK(final_review.wait->fork_exit == fork);
    CHECK_FALSE(final_review.granted);
    CHECK_FALSE(final_review.detour);
    REQUIRE(final_review.wait->review);
    CHECK(final_review.wait->review->awaiting_arrival);
    CHECK(final_review.wait->review->until == Clock::time_point{} + std::chrono::seconds(1));
    CHECK(final_review.wait->until == Clock::time_point{} +
          std::chrono::milliseconds(arrival.at("prior_wait").at("left_ms").get<Time>()));

    // На GPU итоговый State с узлом K пришёл раньше снятия резерва J–K.
    // Прогноз движения и признак прибытия исчезли, список резервов ещё прежний.
    auto pending_release = arrival;
    pending_release["observations"]["amr-02"] = {{"fresh", false}, {"progress", nullptr}};
    const auto at = [&](json frame, Time elapsed) {
        frame["prior_wait"] = replay::wait_record(&*final_review.wait,
            Clock::time_point{} + std::chrono::milliseconds(elapsed));
        return plan(frame);
    };

    SECTION("the final State can arrive before the reservation is updated") {
        const auto pending = at(pending_release, 102);
        REQUIRE(pending.wait);
        REQUIRE(pending.wait->review);
        CHECK_FALSE(pending.granted);
        CHECK_FALSE(pending.detour);
        CHECK(pending.released_nodes == 1);
        CHECK(pending.wait->review->until + std::chrono::milliseconds(102) == final_review.wait->review->until);
        CHECK(pending.wait->until + std::chrono::milliseconds(102) == final_review.wait->until);

        const auto direct = at(saved.at("clear"), 110);
        REQUIRE(direct.granted);
        CHECK_FALSE(direct.wait);
        CHECK_FALSE(direct.detour);
        CHECK(direct.released_nodes == saved.at("clear").at("wanted").at("nodes").size());
    }

    SECTION("an unchanged reservation falls back to the detour at the original deadline") {
        const auto last_tick = at(pending_release, 999);
        REQUIRE(last_tick.wait);
        CHECK_FALSE(last_tick.detour);
        const auto expired = at(pending_release, 1'000);
        CHECK_FALSE(expired.wait);
        REQUIRE(expired.detour);
    }

    SECTION("a new route or order does not inherit the final arrival review") {
        SECTION("the blocking robot has another protected route") {
            for (auto& owner : pending_release["held"]) {
                if (owner["robot"] == "amr-02") owner["key"] = "departing-peer/0/s1";
            }
        }
        SECTION("the blocking robot reports another order revision") {
            auto report = arrival.at("observations").at("amr-02").at("arrival");
            report["order"]["revision"] = 3;
            pending_release["observations"]["amr-02"]["arrival"] = std::move(report);
        }
        const auto changed = at(pending_release, 102);
        CHECK_FALSE(changed.wait);
        REQUIRE(changed.detour);
    }

    SECTION("arrival at K releases the route through J") {
        auto cleared = saved.at("clear");
        cleared["prior_wait"] = replay::wait_record(&*final_review.wait,
            Clock::time_point{} + std::chrono::milliseconds(17));
        const auto direct = plan(cleared);
        REQUIRE(direct.granted);
        CHECK_FALSE(direct.wait);
        CHECK_FALSE(direct.detour);
        CHECK(direct.released_nodes == cleared.at("wanted").at("nodes").size());
    }

    SECTION("a later stopped State cannot restart the final arrival window") {
        const auto replay_at = [&](Time age) {
            arrival["prior_wait"] = replay::wait_record(&*final_review.wait,
                Clock::time_point{} + std::chrono::milliseconds(age));
            auto& report = arrival["observations"]["amr-02"]["arrival"];
            report["state_at_ms"] = saved.at("arrival").at("observations").at("amr-02")
                .at("arrival").at("state_at_ms").get<Time>() + age;
            return plan(arrival);
        };
        const auto repeated = replay_at(500);
        REQUIRE(repeated.wait);
        REQUIRE(repeated.wait->review);
        CHECK(repeated.wait->review->until + std::chrono::milliseconds(500) == final_review.wait->review->until);
        const auto expired = replay_at(1'000);
        CHECK_FALSE(expired.wait);
        REQUIRE(expired.detour);
    }

    SECTION("a report from a different revision still permits the detour") {
        arrival["observations"]["amr-02"]["arrival"]["order"]["revision"] = 3;
        const auto other_order = plan(arrival);
        CHECK_FALSE(other_order.wait);
        REQUIRE(other_order.detour);
    }
}

TEST_CASE("v10 starts the next trip from n059 using the available departure",
          "[work-point-handoff][decision-replay]") {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_local_mission_handoff.json";
    std::ifstream input(file);
    REQUIRE(input.good());
    const auto saved = json::parse(input);
    const auto graph = read_map(saved.at("map"));
    const auto speed = saved.at("map").at("speed").get<double>();
    routing::Router router(graph, speed);
    const GrantWindow window(graph, speed);
    const auto node = [&](const std::string& id) { return graph.find_node(id).value(); };
    auto occupants = saved.at("occupants").get<std::vector<TrafficOccupant>>();
    std::map<std::string, ProtectedRoute> held;
    for (auto base : saved.at("held").get<std::vector<ProtectedRoute>>()) {
        auto robot = base.robot;
        held.emplace(std::move(robot), std::move(base));
    }
    const auto goals = saved.at("goals").get<std::vector<std::string>>();
    std::vector<std::uint32_t> protected_goals;
    for (const auto& id : goals) protected_goals.push_back(node(id));
    std::vector<ParkingContinuation> continuations;
    for (const auto& entry : saved.at("continuations")) {
        continuations.push_back({node(entry[1].get_ref<const std::string&>()),
            node(entry[2].get_ref<const std::string&>()), false, entry[0].get_ref<const std::string&>()});
    }

    Mission mission;
    mission.id = "follow-up";
    mission.map_id = graph.map_id;
    mission.steps = {{"n059"}, {"n062"}};
    mission.created_at_ms = 1;
    const work_point::Visit previous{graph.map_id, "n059", 2};
    const auto route = [&] {
        return work_point::follow_up_route(mission, graph, router, window, node("n059"), "amr-01",
            {occupants, held, protected_goals, continuations});
    };

    SECTION("the known departure serves the next mission without a separate relocation") {
        // Короткое продолжение закрыто, но прежний служебный выезд ведёт дальше к цели.
        REQUIRE(work_point::already_served(mission, 0, &previous));
        const auto next = route();
        REQUIRE(next);
        const std::array expected{node("n059"), node("n040"), node("n008"), node("n070"), node("n058")};
        REQUIRE(next->nodes.size() >= expected.size());
        CHECK(std::ranges::equal(std::span(next->nodes).first(expected.size()), expected));
        CHECK(next->nodes.back() == node("n062"));
        CHECK(std::ranges::count(next->nodes, node("n040")) == 1);
    }

    SECTION("an occupied only exit prevents the handoff") {
        // Физическая занятость общего подъезда исключает местное назначение.
        occupants.push_back({"parked", graph.map_id, "n040", true, false, 0.3});
        CHECK_FALSE(route());
    }

    SECTION("a second visit with no onward movement is still a visit") {
        // Новая заявка в ту же точку должна дождаться обычной очереди.
        mission.steps.resize(1);
        CHECK_FALSE(route());
        mission.steps.push_back({"n059"});
        CHECK_FALSE(route());
    }

    SECTION("cargo and explicit robot selection keep their own rules") {
        // Совпадения координат мало, если шаг содержит действие или указан другой робот.
        mission.steps[1].actions.push_back({{"actionType", "pick"}});
        CHECK_FALSE(route());
        mission.steps[1].actions.clear();
        mission.requested_robot_id = "amr-02";
        CHECK_FALSE(route());
    }
}

TEST_CASE("v10 keeps a confirmed wait before the expensive reversal at n004",
          "[n004-reverse-wait][decision-replay]") {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_reverse_wait_n004.json";
    std::ifstream input(file);
    REQUIRE(input.good());
    const auto saved = json::parse(input);
    const auto graph = read_map(saved.at("map"));
    const auto speed = saved.at("map").at("speed").get<double>();
    routing::Router router(graph, speed);
    const TimedDetourPlanner planner(graph, speed);
    auto pending = saved.at("pending");
    const auto plan = [&](const json& frame) { return replay_frame(graph, router, planner, frame, false); };
    const auto expect_reverse = [&](const json& frame) {
        const auto choice = plan(frame);
        CHECK_FALSE(choice.wait);
        REQUIRE(choice.detour);
        REQUIRE(choice.detour->nodes.size() > 1);
        CHECK(graph.nodes[choice.detour->nodes[0]].id == "n004");
        CHECK(graph.nodes[choice.detour->nodes[1]].id == "n076");
    };

    SECTION("the same confirmed exit keeps the original deadline and then the path opens") {
        // Поза устарела, но последняя ревизия всё ещё подтверждает движение.
        // За 6,106 с текущего бюджета пересчёт целых рёбер уже не укладывался.
        const auto waiting = plan(pending);
        REQUIRE(waiting.wait);
        CHECK_FALSE(waiting.granted);
        CHECK_FALSE(waiting.detour);
        CHECK(waiting.wait->until == Clock::time_point{} + std::chrono::milliseconds(6'106));

        // В кадре через 2,24 с прежний проезд свободен. Собственный участок
        // восстановлен до исходной остановки, соседние резервы взяты из журнала.
        auto cleared = saved.at("clear");
        const auto age = cleared.at("at_ms").get<Time>() - pending.at("at_ms").get<Time>();
        REQUIRE(age == 2'240);
        cleared["prior_wait"] = replay::wait_record(&*waiting.wait,
            Clock::time_point{} + std::chrono::milliseconds(age));
        const auto direct = plan(cleared);
        REQUIRE(direct.granted);
        CHECK(direct.released_nodes == cleared.at("wanted").at("nodes").size());
        CHECK_FALSE(direct.wait);
        CHECK_FALSE(direct.detour);
    }

    SECTION("the original wait expires even if the same robot is still moving") {
        pending["prior_wait"]["left_ms"] = 0;
        expect_reverse(pending);
    }

    SECTION("a stopped robot no longer justifies the old wait") {
        pending["observations"]["amr-06"] = {{"fresh", false}, {"progress", nullptr}};
        expect_reverse(pending);
    }

    SECTION("another revision cannot inherit the old wait") {
        pending["observations"]["amr-06"]["moving_order"]["revision"] = 4;
        expect_reverse(pending);
    }

    SECTION("the robot must have confirmed the exit beyond the blocked node") {
        pending["observations"]["amr-06"]["confirmed_exit_edges"] = 0;
        expect_reverse(pending);
    }

    SECTION("fresh telemetry can rule out waiting within the remaining budget") {
        auto& motion = pending["observations"]["amr-06"];
        motion["fresh"] = true;
        motion["progress"] = {{"observed_at", DetourTiming::now}, {"remaining_fraction", 1.0},
            {"incoming_remaining", 279}, {"confirmed_edges", 2}};
        // Со свежим кадром планировщик также проверяет подход до n054.
        pending["can_wait"][std::to_string(graph.find_node("n054").value())] = true;
        expect_reverse(pending);
    }

    SECTION("a ready opposing robot can make the bypass preferable") {
        pending["ready_opposing"][0]["queued"] = true;
        pending["ready_opposing"].push_back({{"path", pending["gate"]["detour"]["nodes"]}, {"queued", false}});
        expect_reverse(pending);
    }
}

TEST_CASE("v10 waits for the recorded departure State before reversing at n024", "[detour-state-review][decision-replay]") {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_detour_state_review.json";
    std::ifstream input(file);
    REQUIRE(input.good());
    const auto saved = json::parse(input);
    const auto graph = read_map(saved.at("map"));
    const auto speed = saved.at("map").at("speed").get<double>();
    routing::Router router(graph, speed);
    const TimedDetourPlanner planner(graph, speed);
    auto frame = saved.at("frame");
    const auto old_choice = replay_frame(graph, router, planner, frame, false);
    REQUIRE(old_choice.detour);
    CHECK(graph.nodes[old_choice.detour->nodes[0]].id == "n024");
    CHECK(graph.nodes[old_choice.detour->nodes[1]].id == "n078");

    // В MQTT уже есть подтверждённая base, следующий State сообщает начало движения.
    auto& owner = frame["observations"].at(saved.at("blocker").get<std::string>());
    owner["departure_state_ms"] = saved.at("accepted_state_ms");
    const auto choice = replay_frame(graph, router, planner, frame, false);
    REQUIRE(choice.wait);
    REQUIRE(choice.wait->review);
    CHECK_FALSE(choice.granted);
    CHECK_FALSE(choice.detour);
    CHECK(choice.wait->review->until - Clock::time_point{} == std::chrono::milliseconds(982));

    const auto elapsed = std::chrono::milliseconds(saved.at("moving_elapsed_ms").get<Time>());
    frame["prior_wait"] = replay::wait_record(&*choice.wait, Clock::time_point{} + elapsed);
    owner.erase("departure_state_ms");
    owner["fresh"] = true;
    owner["moving_order"] = DetourOrder{graph.version, 1};
    owner["progress"] = ForecastProgress{DetourTiming::now, 1.0, 0, 2};
    // Этот робот начал движение, но выезд за 894 мс невозможен по выданному пути.
    const auto after = replay_frame(graph, router, planner, frame, false);
    CHECK_FALSE(after.wait);
    REQUIRE(after.detour);
    CHECK(after.detour->edges == old_choice.detour->edges);
}

TEST_CASE("v10 stalled fleet has a physically clear way out for mission 3", "[junction-stall]") {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_junction_stall.json";
    std::ifstream input(file);
    REQUIRE(input.good());
    const auto data = json::parse(input);
    const auto g = read_map(data.at("map"));
    const auto wanted = data.at("wanted").get<ProtectedRoute>();
    const auto held = data.at("held").get<std::vector<ProtectedRoute>>();
    auto occupants = data.at("occupants").get<std::vector<TrafficOccupant>>();
    const auto base = std::ranges::find(held, wanted.robot, &ProtectedRoute::robot);
    REQUIRE(base != held.end());
    // Время до общей точки и до выхода посчитано по рёбрам сохранённой карты.
    std::vector<PassageTiming> bids;
    const auto& group = data.at("group_timings");
    for (const auto& peer : group)
        bids.push_back({peer.at("entry_ms").get<Time>(), peer.at("crossing_ms").get<Time>(),
                        {}, peer.at("physically_clear").get<bool>()});
    const auto leader = first_passage(bids);
    REQUIRE(leader.has_value());
    CHECK(group[*leader].at("robot").get<std::string>() == wanted.robot);
    REQUIRE(held.size() == 6);
    const auto issued = std::span(base->nodes).subspan(base->reached);
    const auto path = std::span(wanted.nodes).subspan(base->nodes.size() - 1);
    REQUIRE(g.nodes[path.front()].id == "n044");
    const auto free = FixedRouteGate{}.check(g, occupants, held, wanted);
    REQUIRE(free.granted);
    REQUIRE(free.released_nodes == wanted.nodes.size());

    // Строим встречные заявки из маршрутов, реально полученных по MQTT.
    std::set<std::string> claims;
    std::set<std::pair<std::string, std::string>> reverse;
    for (const auto& peer : data.at("peer_paths")) {
        const auto nodes = peer.get<std::vector<std::string>>();
        claims.insert(nodes.begin(), nodes.end());
        for (std::size_t i = 1; i < nodes.size(); ++i) reverse.emplace(nodes[i], nodes[i - 1]);
    }
    GrantWindow::PassageEdges winner;
    for (std::size_t i = 1; i < path.size(); ++i)
        winner.set(i - 1, reverse.contains({g.nodes[path[i - 1]].id, g.nodes[path[i]].id}));
    const auto safe = [&](auto i) { return !claims.contains(g.nodes[path[i]].id); };
    const GrantWindow w(g, 1);
    const auto clear = free.released_nodes - base->nodes.size();
    REQUIRE(w.junction_end(issued, path, clear, true, safe) == 0);
    const auto end = w.junction_end(issued, path, clear, true, safe, winner);
    REQUIRE(end == 7);
    CHECK(g.nodes[path[*end]].id == "n058");

    occupants.push_back({"parked", g.map_id, "n058", true, false});
    CHECK_FALSE(FixedRouteGate{}.check(g, occupants, held, wanted).granted);
}

TEST_CASE("v10 keeps an already budgeted wait while a final State releases n006",
          "[confirmed-exit-follow-up][decision-replay]") {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_exit_follow_up.json";
    std::ifstream input(file);
    REQUIRE(input.good());
    const auto saved = json::parse(input);
    const auto graph = read_map(saved.at("map"));
    const auto speed = saved.at("map").at("speed").get<double>();
    routing::Router router(graph, speed);
    const TimedDetourPlanner planner(graph, speed);
    const auto plan = [&](const json& frame) { return replay_frame(graph, router, planner, frame, false); };
    auto frame = saved.at("pending");
    const auto deadline = Clock::time_point{} + std::chrono::milliseconds(1'209);

    SECTION("stop and arrival can be separate messages within the old deadline") {
        // В первом State сосед уже стоит, но его резерв ещё держит n006.
        const auto pending = plan(frame);
        REQUIRE(pending.wait);
        REQUIRE(pending.wait->review);
        CHECK_FALSE(pending.granted);
        CHECK(pending.wait->until == deadline);
        CHECK(pending.wait->review->until == Clock::time_point{} + std::chrono::seconds(1));

        // Через 215 мс сосед уже в n055. Свою base оставляем прежней.
        auto cleared = saved.at("clear");
        cleared["prior_wait"] = replay::wait_record(&*pending.wait, Clock::time_point{} + std::chrono::milliseconds(215));
        const auto direct = plan(cleared);
        CHECK(direct.granted);
        CHECK_FALSE(direct.detour);
        CHECK(direct.released_nodes == cleared["wanted"]["nodes"].size());
    }

    SECTION("the same State does not renew the review window") {
        const auto pending = plan(frame);
        REQUIRE(pending.wait);
        frame["prior_wait"] = replay::wait_record(&*pending.wait, Clock::time_point{} + std::chrono::seconds(1));
        const auto expired = plan(frame);
        CHECK_FALSE(expired.wait);
        REQUIRE(expired.detour);
    }


    SECTION("a short remainder of the old deadline is still usable") {
        frame["prior_wait"]["left_ms"] = 150;
        const auto pending = plan(frame);
        REQUIRE(pending.wait);
        REQUIRE(pending.wait->review);
        CHECK(pending.wait->review->until == Clock::time_point{} + std::chrono::milliseconds(150));
    }

    SECTION("a missing or unrelated arrival allows the original detour") {
        auto& report = frame["observations"]["amr-02"]["arrival"];
        report["order"]["revision"] = 42;
        CHECK(plan(frame).detour.has_value());
        frame["observations"]["amr-02"].erase("arrival");
        CHECK(plan(frame).detour.has_value());
    }
}

TEST_CASE("v10 can reconsider a provisional loop at the confirmed fork",
          "[confirmed-exit-follow-up][decision-replay]") {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_exit_follow_up.json";
    std::ifstream input(file);
    REQUIRE(input.good());
    const auto saved = json::parse(input);
    const auto graph = read_map(saved.at("map"));
    const auto speed = saved.at("map").at("speed").get<double>();
    routing::Router router(graph, speed);
    const TimedDetourPlanner planner(graph, speed);
    auto frame = saved.at("junction");
    const auto plan = [&] { return replay_frame(graph, router, planner, frame, false); };
    const auto node = [&](const char* id) { return graph.find_node(id).value(); };
    const auto previous = plan();
    CHECK(previous.granted);
    CHECK_FALSE(previous.detour);

    // Кадр у n070 сохраняет реальные резервы. Для новой ветки задаём
    // решение проверки остановки явно, так как в журнале её ещё не было.
    for (std::size_t n = 0; n < graph.nodes.size(); ++n)
        frame["can_wait"].emplace(std::to_string(n), false);
    frame["recheck_cyclic_approach"] = true;
    frame.erase("ready_opposing");
    frame["can_wait"][std::to_string(node("n069"))] = true;

    SECTION("only the clear approach is granted, not the blocked tail") {
        const auto choice = plan();
        REQUIRE(choice.detour);
        CHECK(choice.shorter_tail);
        CHECK(choice.detour->nodes[0] == node("n070"));
        CHECK(choice.detour->nodes[1] == node("n069"));
        CHECK(choice.detour->nodes.back() == node("n064"));
        CHECK(choice.released_nodes == frame["wanted"]["reached"].get<std::size_t>() + 2);
        CHECK(std::ranges::count(choice.detour->nodes, node("n049")) == 0);
    }

    SECTION("a blocked or unsuitable approach keeps the previously checked route") {
        SECTION("the stop is unsuitable") {
            frame["can_wait"][std::to_string(node("n069"))] = false;
        }
        SECTION("the stop is physically occupied") {
            frame["occupants"].push_back(TrafficOccupant{"parked", graph.map_id, "n069", true, false, 0.55});
        }
        const auto choice = plan();
        CHECK_FALSE(choice.detour);
        CHECK(choice.released_nodes == previous.released_nodes);
    }
}

TEST_CASE("v10 gives the nearby robot the merge before the distant base reaches n006",
          "[approach-before-shared-passage][decision-replay]") {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_n055_following_merge.json";
    std::ifstream input(file);
    REQUIRE(input.good());
    const auto saved = json::parse(input);
    const auto graph = read_map(saved.at("map"));
    const GrantWindow window(graph, saved.at("map").at("speed").get<double>());
    const auto node = [&](const char* id) { return graph.find_node(id).value(); };
    auto held = saved.at("held").get<std::vector<ProtectedRoute>>();
    auto occupants = saved.at("occupants").get<std::vector<TrafficOccupant>>();
    const auto far = saved.at("far").get<ProtectedRoute>();
    const auto near = saved.at("near").get<ProtectedRoute>();
    auto& far_base = *std::ranges::find(held, far.robot, &ProtectedRoute::robot);
    const auto& near_base = *std::ranges::find(held, near.robot, &ProtectedRoute::robot);
    const auto from_far = far_base.reached;
    const auto from_near = near_base.reached;
    REQUIRE(far.nodes[from_far] == node("n042"));
    REQUIRE(near.nodes[from_near] == node("n055"));
    REQUIRE(far_base.nodes.back() == node("n059"));
    const IntersectionApproach approaching{std::span(far.nodes).subspan(from_far),
        std::span(far.edges).subspan(from_far), 0};
    const IntersectionApproach waiting{std::span(near.nodes).subspan(from_near),
        std::span(near.edges).subspan(from_near), 0};
    const auto clear = [&](std::size_t end) {
        // В проверку входит ребро выхода после остановки. Оно не попадёт в base.
        auto checked = near;
        checked.nodes.resize(from_near + end + 2);
        checked.edges.resize(checked.nodes.size() - 1);
        return FixedRouteGate{}.check(graph, occupants, held, checked).granted;
    };

    SECTION("an already issued grant keeps its whole prefix") {
        // Сохранённая заявка №4 действительно заняла n006 раньше.
        CHECK_FALSE(window.intersection_order(approaching, waiting, clear, true));
    }

    // Вариант того же кадра до длинной выдачи. Позиции роботов и все
    // чужие резервы, включая уже выбранный объезд №2, остаются прежними.
    far_base.nodes.resize(from_far + 1);
    far_base.edges.resize(from_far);
    far_base.terminal_parking = false;

    SECTION("a free exit admits n055 first and leaves the other base before the merge") {
        const auto first = window.intersection_order(approaching, waiting, clear, true);
        REQUIRE(first);
        CHECK(approaching.nodes[first->junction_index] == node("n006"));
        CHECK(waiting.nodes[first->stop_index] == node("n018"));
        CHECK(first->clearance < first->arrival);

        // Резерв ближнего уже установлен. Обрезанный подход проверяем на
        // обновлённом снимке, а прежняя длинная выдача с ним конфликтует.
        auto updated = held;
        auto& winner = *std::ranges::find(updated, near.robot, &ProtectedRoute::robot);
        winner.nodes.assign(near.nodes.begin(), near.nodes.begin() + from_near + first->stop_index + 1);
        winner.edges.assign(near.edges.begin(), near.edges.begin() + winner.nodes.size() - 1);
        auto full = far;
        full.reached = far_base.reached;
        CHECK_FALSE(FixedRouteGate{}.check(graph, occupants, updated, full).granted);
        const auto staged = window.stage_before_group(std::span(far_base.nodes).last(1),
            approaching.nodes, first->junction_index - 1, first->junction_index - 1,
            [&](auto at) {
                auto proposal = far;
                proposal.reached = far_base.reached;
                proposal.nodes.resize(from_far + at + 1);
                proposal.edges.resize(proposal.nodes.size() - 1);
                return FixedRouteGate{}.check(graph, occupants, updated, proposal).granted;
            });
        REQUIRE(staged > 0);
        CHECK(approaching.nodes[staged] == node("n043"));
        CHECK(staged < first->junction_index);
    }

    SECTION("a stopped robot at n007 closes the exit beyond n018") {
        occupants.push_back({"parked", graph.map_id, "n007", true, false, 0.55});
        auto to_n018 = near;
        to_n018.nodes.resize(from_near + 3);
        to_n018.edges.resize(to_n018.nodes.size() - 1);
        REQUIRE(FixedRouteGate{}.check(graph, occupants, held, to_n018).granted);
        CHECK_FALSE(window.intersection_order(approaching, waiting, clear, true));
    }

    SECTION("the extra check leaves the ordinary intersection rule unchanged") {
        CHECK_FALSE(window.intersection_order(approaching, waiting, clear));
    }
}

TEST_CASE("a ready exit opens the original route before a long detour",
          "[clear-before-detour][decision-replay]") {
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    std::ifstream map_file(dir / "v10_n055_side_exit.json");
    std::ifstream pair_file(dir / "v10_clear_before_detour.json");
    const auto map = json::parse(map_file).at("map");
    const auto graph = read_map(map);
    routing::Router router(graph, map.at("speed").get<double>());
    const TimedDetourPlanner planner(graph, map.at("speed").get<double>());
    const auto frames = json::parse(pair_file);
    const auto& a = frames.at("A");
    const auto& b = frames.at("B");
    REQUIRE(a.at("at_ms") == b.at("at_ms"));
    REQUIRE(a.at("held") == b.at("held"));
    REQUIRE(a.at("occupants") == b.at("occupants"));
    auto held = a.at("held").get<std::vector<ProtectedRoute>>();
    auto fleet = a.at("occupants").get<std::vector<TrafficOccupant>>();
    const auto direct = a.at("wanted").get<ProtectedRoute>();
    auto exit = b.at("wanted").get<ProtectedRoute>();
    auto choice = replay_frame(graph, router, planner, a);
    REQUIRE(choice.detour);
    REQUIRE(replay_frame(graph, router, planner, b).granted);
    REQUIRE(b.at("group_stop").at("first").get<bool>());

    // Объезд сравнивается до цели, резервируется только проверенная часть.
    auto turn = direct;
    turn.nodes.resize(direct.reached + 1);
    turn.edges.resize(direct.reached);
    const auto count = a.at("window_edges").get<std::size_t>();
    const auto& path = *choice.detour;
    turn.nodes.insert(turn.nodes.end(), path.nodes.begin() + 1, path.nodes.begin() + count + 1);
    turn.edges.insert(turn.edges.end(), path.edges.begin(), path.edges.begin() + count);
    REQUIRE(exit.reached + b.at("window_edges").get<std::size_t>() == exit.edges.size());
    const auto bid = [&](const ProtectedRoute& r, const json& event) {
        return junction_bid(planner.grant_window, graph.map_id,
            {std::span(r.nodes).subspan(r.reached), std::span(r.edges).subspan(r.reached), 0},
            {event.at("rank").get<std::uint64_t>(), event.at("wait_ms").get<std::uint64_t>()}, true);
    };
    std::vector bids{bid(turn, a), bid(exit, b)};
    REQUIRE(junction_order(bids).front() == 0); // Старая очередь выбрала объезд.
    const auto order = [&](std::size_t turning = 0) {
        return junction_order(bids, [&](auto first, auto second) {
            return first == turning && clear_before_detour(graph, router, fleet, held,
                direct, *choice.detour, exit, bids[first], bids[second]);
        });
    };
    const FixedRouteGate gate;
    SECTION("same first reservation in both input orders") {
        const auto reverse = GENERATE(false, true);
        if (reverse) std::ranges::reverse(bids);
        const auto result = order(reverse ? 1 : 0);
        REQUIRE(result.front() == (reverse ? 0 : 1));
        auto& owner = *std::ranges::find(held, exit.robot, &ProtectedRoute::robot);
        CHECK(owner.nodes.back() == graph.find_node("n085").value());
        // Как в control, вносим каждую принятую выдачу до проверки следующей.
        std::vector<std::string> reserved;
        for (auto index : result) {
            const auto& route = index == (reverse ? 1 : 0) ? turn : exit;
            if (!gate.check(graph, fleet, held, route).granted) continue;
            *std::ranges::find(held, route.robot, &ProtectedRoute::robot) = route;
            reserved.push_back(route.robot);
        }
        REQUIRE(reserved == std::vector{exit.robot});
        CHECK_FALSE(gate.check(graph, fleet, held, direct).granted);
        auto& robot = *std::ranges::find(fleet, exit.robot, &TrafficOccupant::robot);
        for (auto node : {"n019", "n065"}) {
            const auto& p = graph.nodes.at(exit.nodes.at(owner.reached + 1));
            REQUIRE(p.id == node);
            robot.node = node;
            robot.pose->x = p.x;
            robot.pose->y = p.y;
            robot.pose->sequence = 2 * (owner.reached + 1);
            // Один State ещё не изменил резерв в control.
            CHECK_FALSE(gate.check(graph, fleet, held, direct).granted);
            ++owner.reached;
            CHECK(gate.check(graph, fleet, held, direct).granted == (p.id == "n065"));
        }
    }
    SECTION("a parked robot blocks the exit") {
        auto& parked = *std::ranges::find(fleet, "amr-05", &TrafficOccupant::robot);
        parked.node = "n065";
        parked.pose.reset();
        CHECK_FALSE(gate.check(graph, fleet, held, exit).granted);
        CHECK(gate.check(graph, fleet, held, turn).granted);
        CHECK(order().front() == 0);
    }
    SECTION("another blocker remains on the direct route") {
        auto& parked = *std::ranges::find(fleet, "amr-05", &TrafficOccupant::robot);
        parked.node = "n084";
        parked.pose.reset();
        REQUIRE(gate.check(graph, fleet, held, exit).granted);
        CHECK(order().front() == 0);
    }
    SECTION("no gain after waiting") {
        choice.detour->seconds = router.path_seconds(std::span(direct.edges).subspan(direct.reached)) + 1;
        CHECK(order().front() == 0);
    }
    SECTION("do not count an issued exit again") {
        *std::ranges::find(held, exit.robot, &ProtectedRoute::robot) = exit;
        CHECK(order().front() == 0);
        CHECK_FALSE(gate.check(graph, fleet, held, turn).granted);
    }
    SECTION("the exit would take too long") {
        bids[1].stop_at = DetourTiming::max_exit_wait;
        CHECK(order().front() == 0);
    }
    SECTION("keep priority, readiness and larger groups") {
        bids[0].rank.score++;
        CHECK(order().front() == 0);
        bids[0].rank.score--;
        bids[1].can_go_first = false;
        CHECK(order().front() == 0);
        bids[1].can_go_first = true;
        bids.push_back(bids[1]);
        CHECK(order() == junction_order(bids));
    }
}

TEST_CASE("keep a chosen exit until its own State", "[exit-confirmation][decision-replay]") {
    using namespace std::chrono_literals;
    using Result = ExitConfirmation::Result;
    namespace fm = fms::v1;
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    std::ifstream map_file(dir / "v10_n055_side_exit.json"), file(dir / "v10_clear_before_detour.json");
    const auto map = json::parse(map_file).at("map");
    const auto graph = read_map(map);
    routing::Router router(graph, map.at("speed").get<double>());
    const TimedDetourPlanner planner(graph, map.at("speed").get<double>());
    const auto frames = json::parse(file);
    const auto& a = frames.at("A");
    const auto& b = frames.at("B");
    auto fleet = a.at("occupants").get<std::vector<TrafficOccupant>>();
    auto held = a.at("held").get<std::vector<ProtectedRoute>>();
    const auto direct = a.at("wanted").get<ProtectedRoute>();
    const auto& base = *std::ranges::find(held, direct.robot, &ProtectedRoute::robot);
    const auto exit = b.at("wanted").get<ProtectedRoute>();
    auto& peer = *std::ranges::find(held, exit.robot, &ProtectedRoute::robot);

    // №2 ещё на n085. В control уже есть резерв до n065, а в dispatch пока ревизия 5.
    fm::MoveProgress p;
    p.set_last_node_index(peer.reached);
    p.set_last_node_id("n085");
    p.set_revision(5);
    p.set_confirmed_revision(5);
    p.set_released_nodes(peer.nodes.size());
    p.set_total_nodes(exit.nodes.size());
    fms::dispatch::v1::ExtendMissionRequest req;
    req.set_mission_id(b.at("mission").get<std::string>());
    req.set_move_node_id("s1");
    req.set_revision(6);
    req.set_released_nodes(exit.nodes.size());
    ExtensionCommand command(req, p);
    peer = exit;
    fm::RobotStatus state;
    state.set_robot_id(peer.robot);
    state.set_mission_id(req.mission_id());
    state.set_connection(fm::CONNECTION_STATE_ONLINE);
    state.set_operating_mode(fm::OPERATING_MODE_AUTOMATIC);
    state.mutable_safety()->set_emergency_stop(fm::EMERGENCY_STOP_NONE);
    state.set_last_node_id("n085");
    auto* observed = state.mutable_observed_order();
    observed->set_order_id(req.mission_id() + "-s1");
    observed->set_update_id(5);
    observed->set_node_sequence(2 * peer.reached);

    const Clock::time_point start{};
    const ExitConfirmation saved{base.key, peer.key, req.mission_id(), peer.robot,
        1, 6, 1, graph.version, 1, peer.nodes.size(), 42, start + 10s};
    auto check = [&](auto elapsed) {
        return saved.check(start + elapsed, base, 1, 42, peer, 1, p, &command, state);
    };
    const FixedRouteGate gate;
    const auto plan = [&](auto elapsed, const DetourWait* wait, DetourObservation obs = {}) {
        DetourTiming timing{planner, [&](const auto&) { return obs; }, start + elapsed, wait};
        return gate.plan_extension(graph, fleet, held, direct, [](auto) { return true; },
            &router, &timing, false, &planner.grant_window);
    };
    SECTION("a shorter earlier deadline cannot be restarted") {
        DetourWait prior{};
        prior.until = start + 9500ms;
        const auto limit = ExitConfirmation::deadline(start, 10000, 9111, &prior);
        REQUIRE(limit);
        CHECK(*limit == prior.until);
        CHECK_FALSE(ExitConfirmation::deadline(start + 500ms, 10000, 9111, &prior));
    }
    SECTION("the old calculation would reverse before the first State") {
        const auto old = plan(200ms, nullptr);
        REQUIRE(old.detour);
        CHECK(graph.nodes.at(old.detour->nodes.at(1)).id == "n001");
        CHECK(old.detour->seconds > 67);
        CHECK(check(200ms) == Result::Pending);
        CHECK(clear_after_exit(graph, fleet, held, direct, peer));
        CHECK_FALSE(gate.check(graph, fleet, held, direct).granted);
    }
    SECTION("ACK and duplicate reports never renew the budget") {
        p.set_revision(6);
        p.set_released_nodes(req.released_nodes());
        command.observe(p);
        REQUIRE(command.state() == ExtensionCommand::State::RobotPending);
        CHECK(check(400ms) == Result::Pending);
        command.observe(p);
        CHECK(check(9999ms) == Result::Pending);
        REQUIRE(check(10s) == Result::Expired);
        const auto expired = saved.handoff(peer, Result::Expired);
        CHECK_FALSE(expired.blocker_order);
        CHECK(plan(10s, &expired).detour.has_value());
        CHECK_FALSE(gate.check(graph, fleet, held, direct).granted);
    }
    SECTION("dispatch replied before both streams caught up") {
        // Очередь команд очищена после RPC. Резерв и старая ревизия всё ещё на месте.
        CHECK(saved.check(start, base, 1, 42, peer, 1, p, nullptr, state) == Result::Pending);
        CHECK(saved.check(saved.until, base, 1, 42, peer, 1, p, nullptr, state) == Result::Expired);
    }
    SECTION("robot and mission streams can arrive in either order") {
        const auto robot_first = GENERATE(false, true);
        p.set_revision(6);
        p.set_released_nodes(req.released_nodes());
        if (robot_first) observed->set_update_id(6);
        else p.set_confirmed_revision(6);
        command.observe(p);
        CHECK(check(200ms) == Result::Pending);
        observed->set_update_id(6);
        p.set_confirmed_revision(6);
        command.observe(p);
        REQUIRE(check(600ms) == Result::Confirmed);
        const auto inherited = saved.handoff(peer, Result::Confirmed);
        CHECK(inherited.blocker_order == DetourOrder{graph.version, 6});
        const auto next = plan(600ms, &inherited, {.confirmed_exit_edges = 2, .departure_state_ms = 1});
        REQUIRE(next.wait);
        CHECK(next.wait->until == start + 10s);
        CHECK_FALSE(next.detour);
        const auto moving = plan(900ms, &*next.wait, {.fresh = true,
            .moving_order = DetourOrder{graph.version, 6}, .confirmed_exit_edges = 2});
        REQUIRE(moving.wait);
        CHECK(moving.wait->until == saved.until);
        CHECK_FALSE(moving.detour);
        CHECK_FALSE(gate.check(graph, fleet, held, direct).granted);

        // v10. После n019 у №2 осталось ребро до n065.
        // №1 ещё нельзя выдавать путь, но и разворачиваться рано.
        auto& robot = *std::ranges::find(fleet, peer.robot, &TrafficOccupant::robot);
        const auto& junction = graph.nodes.at(peer.nodes.at(++peer.reached));
        REQUIRE(junction.id == "n019");
        robot.node = junction.id;
        REQUIRE(robot.pose);
        robot.pose->sequence = 2 * peer.reached;
        robot.pose->x = junction.x;
        robot.pose->y = junction.y;
        const auto entering = plan(5s, &*moving.wait, {.fresh = true,
            .moving_order = DetourOrder{graph.version, 6}, .confirmed_exit_edges = 1});
        REQUIRE(entering.wait);
        const auto crossing = plan(9350ms, &*entering.wait, {
            .moving_order = DetourOrder{graph.version, 6}, .confirmed_exit_edges = 1});
        REQUIRE(crossing.wait);
        CHECK(crossing.wait->until == saved.until);
        CHECK_FALSE(crossing.granted);
        CHECK_FALSE(crossing.detour);
    }
    SECTION("failure or a different command forces replanning") {
        CHECK(saved.check(start, base, 1, 43, peer, 1, p, &command, state) == Result::Replan);
        CHECK(saved.check(start, base, 1, 42, peer, 2, p, &command, state) == Result::Replan);
        CHECK(saved.check(start, base, 2, 42, peer, 1, p, &command, state) == Result::Replan);
        peer.key += "/other";
        CHECK(check(1ms) == Result::Replan);
        peer.key = exit.key;
        state.set_paused(true);
        CHECK(check(2ms) == Result::Replan);
        state.set_paused(false);
        observed->set_update_id(7);
        CHECK(check(3ms) == Result::Replan);
        observed->set_update_id(5);
        p.set_update_rejected("orderValidation");
        CHECK(check(4ms) == Result::Replan);
        p.clear_update_rejected();
        state.set_robot_id("other");
        CHECK(check(5ms) == Result::Replan);
        state.set_robot_id(peer.robot);
        command.block("rejected");
        CHECK(check(6ms) == Result::Replan);
    }
    SECTION("a new obstruction invalidates the expected clearance") {
        auto& parked = *std::ranges::find(fleet, "amr-05", &TrafficOccupant::robot);
        parked.node = "n084";
        parked.pose.reset();
        CHECK_FALSE(clear_after_exit(graph, fleet, held, direct, peer));
    }
}

TEST_CASE("A confirmed exit survives a gap between node States",
          "[exit-progress][exit-confirmation][decision-replay]") {
    using namespace std::chrono_literals;
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    std::ifstream file(dir / "confirmed_exit_progress.json");
    REQUIRE(file.good());
    const auto data = json::parse(file);
    const auto graph = read_map(data.at("map"));
    routing::Router router(graph, 1);
    const TimedDetourPlanner planner(graph, 1);
    const auto direct = data.at("wanted").get<ProtectedRoute>();
    auto held = data.at("held").get<std::vector<ProtectedRoute>>();
    auto fleet = data.at("occupants").get<std::vector<TrafficOccupant>>();
    auto& peer = held.at(1);
    const auto delayed = GENERATE(false, true);
    const Clock::time_point start{};
    const ExitConfirmation exit{direct.key, peer.key, "clearing-two", peer.robot,
        1, 1, 1, graph.version, 0, peer.nodes.size(), 42, start + 10s};
    auto wait = exit.handoff(peer, ExitConfirmation::Result::Confirmed);
    const DetourOrder order{graph.version, 1};
    const auto plan = [&](auto elapsed, DetourObservation state) {
        const DetourTiming timing{planner, [&](const auto&) { return state; }, start + elapsed, &wait};
        return FixedRouteGate{}.plan_extension(graph, fleet, held, direct,
            [](auto) { return true; }, &router, &timing, false, &planner.grant_window);
    };
    const auto hold = [&](const GateResult& result) {
        INFO(result.reason);
        REQUIRE_FALSE(result.granted);
        REQUIRE_FALSE(result.detour);
        REQUIRE(result.wait);
        wait = *result.wait;
        CHECK(wait.blocker_order == order);
        CHECK(wait.until == exit.until);
    };

    // Два заезда WSL. B принял выезд B → J → E и начал движение.
    hold(plan(delayed ? 1593ms : 61ms, {.confirmed_exit_edges = 2, .departure_state_ms = 42}));
    hold(plan(delayed ? 1594ms : 259ms, {.fresh = true, .moving_order = order, .confirmed_exit_edges = 2}));
    peer.reached = 1;
    fleet.at(1) = data.at("at_j").get<TrafficOccupant>();
    hold(plan(3300ms + 500us, {.fresh = true, .moving_order = order, .confirmed_exit_edges = 1}));

    // До E нет новой позы. Оценка целого ребра 3051 мс больше остатка срока.
    const auto elapsed = delayed ? 7050ms : 7123ms;
    DetourObservation moving{.moving_order = order, .confirmed_exit_edges = 1};
    SECTION("same exit, then arrival and reservation update") {
        const bool separate_stop = GENERATE(false, true);
        hold(plan(elapsed, moving));
        hold(plan(7500ms, moving));
        const DetourObservation arrival{.confirmed_exit_edges = 1, .arrival = DetourObservation::Arrival{43, order}};
        if (separate_stop) hold(plan(7650ms, arrival));
        // Робот уже сообщил E. Пока резерв J–E на месте, проезд закрыт.
        fleet.at(1) = data.at("at_e").get<TrafficOccupant>();
        hold(plan(7800ms, separate_stop ? DetourObservation{} : arrival));
        peer.reached = 2;
        const auto open = plan(7900ms, {});
        REQUIRE(open.granted);
        CHECK_FALSE(open.detour);
        CHECK(open.released_nodes == direct.nodes.size());
    }
    SECTION("a repeated report never renews the deadline") {
        hold(plan(9999ms, moving));
        CHECK(plan(10s, moving).detour);
    }
    SECTION("fresh progress still takes precedence over the old estimate") {
        moving.fresh = true;
        moving.progress = ForecastProgress{DetourTiming::now, 1.0, 0, 1};
        CHECK(plan(elapsed, moving).detour);
    }
    SECTION("a stop, different order or changed route ends the old wait") {
        CHECK(plan(elapsed, {}).detour);
        moving.moving_order->revision++;
        CHECK(plan(elapsed, moving).detour);
        moving.moving_order = order;
        peer.key += "/other";
        CHECK(plan(elapsed, moving).detour);
    }
}

TEST_CASE("A joint exit gets one cycle and no stale permission", "[joint-passage]") {
    JointBoundary seen, at{"a/1/s0", 8, 2};
    CHECK(seen.defer_once(at));
    CHECK_FALSE(seen.defer_once(at)); // Нет State — больше не ждём.
    JointApproach hint{at, 4, "b", "b/1/s1", 1, {}};
    ProtectedRoute exit{"other", hint.key, "map", 8};
    CHECK(hint.matches(at, 4, exit, 1));
    CHECK_FALSE(hint.matches(at, 4, exit, 0));
    CHECK_FALSE(hint.matches(at, 5, exit, 1));
    CHECK_FALSE(hint.matches({at.key, 9, 2}, 4, exit, 1));
    CHECK_FALSE(hint.matches({at.key, 8, 3}, 4, exit, 1));
    exit.key = "b/1/s2";
    CHECK_FALSE(hint.matches(at, 4, exit, 1));
    CHECK(seen.defer_once({"a/1/s1", 8, 0}));
}

// Архивный формат передаёт резервы списком. Восстанавливаем тот же снимок для двух проверок.
static std::optional<JointPassage> replay_joint_passage(
    const Graph& graph, routing::Router& router, const GrantWindow& window,
    std::span<const TrafficOccupant> fleet, std::span<const ProtectedRoute> held,
    const TrafficPassages& claims, const ProtectedRoute& far, const routing::Route& path,
    std::size_t count, const ProtectedRoute& near, std::span<const std::string> planned) {
    std::map<std::string, ProtectedRoute> bases;
    for (const auto& base : held) REQUIRE(bases.emplace(base.robot, base).second);
    const ProposalCheck check{graph, router, fleet, bases, {1, 0}};
    return joint_passage(graph, router, window, claims, far, path, count, near, planned,
        [&](auto routes) {
            std::vector<BaseProposal> offers;
            for (const auto& route : routes) offers.push_back({route, check.version});
            return !check.inspect(offers, {}, {});
        });
}

TEST_CASE("A side exit lets the other robot approach without locking the junction",
          "[joint-passage][decision-replay]") {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_joint_passage.json";
    const auto f = json::parse(std::ifstream(file));
    const auto g = read_map(f.at("graph"));
    const double speed = f.at("graph").at("speed");
    routing::Router router(g, speed);
    TimedDetourPlanner planner(g, speed);
    const auto before = replay_frame(g, router, planner, f.at("before"));
    REQUIRE(before.detour);
    const auto& path = *before.detour;
    auto held = f.at("ready").at("held").get<std::vector<ProtectedRoute>>();
    auto people = f.at("ready").at("occupants").get<std::vector<TrafficOccupant>>();
    const auto original = f.at("before").at("held").get<std::vector<ProtectedRoute>>();
    const auto wanted = f.at("ready").at("wanted").get<ProtectedRoute>();
    std::vector<std::string> edges;
    for (auto e : wanted.edges) edges.push_back(g.edges[e].id);
    const auto base = [](auto& rows, const auto& id) -> auto& {
        const auto it = std::ranges::find(rows, id, &ProtectedRoute::robot);
        REQUIRE(it != rows.end());
        return *it;
    };
    const auto far = base(original, "amr-03");
    const auto near = base(original, "amr-04");
    TrafficPassages claims;
    for (const auto& robot : original) {
        const auto& nodes = f.at("paths").at(robot.robot);
        for (auto i = robot.reached; i < nodes.size(); ++i)
            claims.add(g.map_id, nodes[i].get_ref<const std::string&>(), robot.robot,
                i < robot.nodes.size() ? TrafficPassages::Part::Retained : TrafficPassages::Part::UnreleasedTail);
    }
    const auto choose = [&] {
        return replay_joint_passage(g, router, planner.grant_window, people, held, claims, far, path, 5, near, edges);
    };
    // Проверяем возможность выезда ещё до подтверждения. Это только расчёт.
    const auto first = f.at("before").at("occupants").get<std::vector<TrafficOccupant>>();
    REQUIRE(replay_joint_passage(g, router, planner.grant_window, first, original, claims, far, path, 5, near, edges));
    // После длинной выдачи менять её уже поздно.
    CHECK_FALSE(choose());
    base(held, far.robot) = far; // До команды №7. №12 сохранила n049.
    const auto pair = choose();
    REQUIRE(pair);
    CHECK(pair->approach == 2);
    CHECK(g.nodes[path.nodes[pair->approach]].id == "n044");
    CHECK(g.nodes[pair->side.nodes[1]].id == "n081");
    CHECK(g.nodes[pair->side.nodes[2]].id == "n082");
    CHECK(pair->side.nodes.back() == wanted.nodes.back());
    CHECK(pair->side.seconds < router.path_seconds(wanted.edges) + 1);
    SECTION("third request") {
        claims.add(g.map_id, "n081", "other", TrafficPassages::Part::UnreleasedTail);
        CHECK_FALSE(choose());
    }
    SECTION("occupied side stop") {
        people.push_back({"parked", g.map_id, "n082", true, false, 0.55});
        CHECK_FALSE(choose());
    }
    SECTION("the next edge stays protected until confirmed progress") {
        auto& side = base(held, near.robot);
        side.nodes.assign(pair->side.nodes.begin(), pair->side.nodes.begin() + 3);
        side.edges.assign(pair->side.edges.begin(), pair->side.edges.begin() + 2);
        const FixedRouteGate gate;
        const auto clear = [&](auto n) {
            return gate.detour_approach_clear(g, people, held, far, path, n, [](auto) { return true; });
        };
        CHECK(clear(2));
        CHECK_FALSE(clear(5));
        const auto found = std::ranges::find(people, near.robot, &TrafficOccupant::robot);
        REQUIRE(found != people.end());
        auto& robot = *found;
        REQUIRE(robot.pose);
        for (auto i : {1u, 2u}) {
            const auto& node = g.nodes[side.nodes[i]];
            side.reached = i;
            robot.node = node.id;
            robot.pose = ObservedTrafficPose{node.x, node.y, robot.pose->order, i * 2};
            CHECK(clear(5) == (i == 2));
        }
        const auto& route = pair->side;
        routing::Route rest{{route.nodes.begin() + 2, route.nodes.end()},
                            {route.edges.begin() + 2, route.edges.end()}};
        REQUIRE(g.nodes[rest.nodes.at(1)].id == "n049");
        CHECK_FALSE(gate.detour_approach_clear(g, people, held, side, rest, 1, [](auto) { return true; }));
    }
}

TEST_CASE("Joint passage depends on travel time and connectivity, not IDs", "[joint-passage]") {
    // A → Y → B → X → Z, встречный идёт I → X → B → Y → T.
    // Боковая ветка X → P → T оставляет B свободной для ожидания.
    Graph g{"other-map", 42};
    for (const auto* id : {"A", "Y", "B", "X", "Z", "I", "P", "T"}) {
        g.node_index.emplace(id, g.nodes.size());
        g.nodes.push_back({id});
    }
    const auto link = [&](unsigned a, unsigned b, double length) {
        const auto id = g.nodes[a].id + g.nodes[b].id;
        g.edge_index.emplace(id, g.edges.size());
        g.edges.push_back({id, a, b, length});
    };
    link(0, 1, 10); link(1, 2, 1); link(2, 3, 1); link(3, 4, 1);
    link(5, 3, 1); link(3, 2, 1); link(2, 1, 1); link(1, 7, 1);
    link(3, 6, 1); link(6, 7, 2);
    const ProtectedRoute far{"west", "out", g.map_id, 42, {0}};
    const ProtectedRoute near{"east", "in", g.map_id, 42, {5}};
    std::array held{far, near};
    std::vector people{TrafficOccupant{"west", g.map_id, "A", true, true},
                      TrafficOccupant{"east", g.map_id, "I", true, true}};
    const routing::Route main{{0, 1, 2, 3, 4}, {0, 1, 2, 3}};
    const std::vector<std::string> planned{"IX", "XB", "BY", "YT"};
    const auto solve = [&] {
        routing::Router router(g, 1);
        return replay_joint_passage(g, router, GrantWindow(g, 1), people, held, {}, far, main, 4, near, planned);
    };
    REQUIRE(solve());
    std::ranges::reverse(held);
    std::ranges::reverse(people);
    REQUIRE(solve());
    CHECK(solve()->approach == 2);
    SECTION("unrelated parked vehicles are not in the queue") {
        for (int i = 0; i < 98; ++i) {
            const auto id = std::to_string(i);
            g.node_index.emplace(id, g.nodes.size());
            g.nodes.push_back({id, 100.0 + i, 50.0});
            people.push_back({id, g.map_id, id, true, false});
        }
        REQUIRE(solve());
        return;
    }
    SECTION("too close") { g.edges[0].length = 1; }
    SECTION("too expensive") { g.edges.back().cost = 40; }
    SECTION("no onward path") { g.edges.pop_back(); }
    CHECK_FALSE(solve());
}

TEST_CASE("A repeated State cannot restart the trip estimate before a costly reversal",
          "[reverse-age][decision-replay]") {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_reverse_age.json";
    const auto data = json::parse(std::ifstream(file));
    const auto g = read_map(data.at("graph"));
    const double speed = data.at("graph").at("speed");
    routing::Router router(g, speed);
    TimedDetourPlanner planner(g, speed);

    const auto& sample = data.at("cases").at(GENERATE(0, 1));
    auto f = sample.at("frame");
    CAPTURE(f.at("mission"), sample.at("line"));
    const auto prior = f.at("prior_wait");
    const auto left = std::chrono::milliseconds(prior.at("left_ms").get<Time>());
    auto& state = f.at("observations").at(prior.at("blocker").get<std::string>());
    const auto plan = [&] { return replay_frame(g, router, planner, f, false); };
    const auto reverse = [&] {
        const auto result = plan();
        REQUIRE(result.detour);
        CHECK_FALSE(result.wait);
        CHECK(result.detour->edges == f.at("gate").at("detour").at("edges").get<std::vector<std::uint32_t>>());
    };

    // В журнале обе миссии развернулись. Теперь остаёмся на месте
    // до прежнего срока, не получая разрешения на занятый участок.
    const auto held = plan();
    REQUIRE(held.wait);
    CHECK_FALSE(held.granted);
    CHECK_FALSE(held.detour);
    CHECK(held.wait->until == Clock::time_point{} + left);
    CHECK(held.wait->blocker_order == prior.at("blocker_order").get<DetourOrder>());

    SECTION("another tick spends the original time budget") {
        const auto dt = std::chrono::milliseconds(50);
        f["prior_wait"] = replay::wait_record(&*held.wait, Clock::time_point{} + dt);
        auto& at = state["progress"]["observed_at"];
        at = at.get<Time>() - dt.count();
        const auto next = plan();
        REQUIRE(next.wait);
        CHECK_FALSE(next.granted);
        CHECK(next.wait->until == held.wait->until - dt);
    }
    SECTION("a new State still at the start of the edge invalidates the estimate") {
        state["progress"]["observed_at"] = DetourTiming::now;
        reverse();
    }
    SECTION("even the corrected estimate cannot fit in a very short wait") {
        f["prior_wait"]["left_ms"] = 100;
        reverse();
    }
    SECTION("no confirmed motion") {
        state = {{"fresh", false}, {"progress", nullptr}};
        reverse();
    }
    SECTION("the exit was not confirmed") {
        state["confirmed_exit_edges"] = 0;
        reverse();
    }
    SECTION("another order revision") {
        state["moving_order"]["revision"] = 99;
        reverse();
    }
    SECTION("time alone cannot release the passage") {
        f["prior_wait"]["left_ms"] = 0;
        reverse();
    }
    SECTION("a ready opponent changes the comparison") {
        f["ready_opposing"][0]["queued"] = true;
        f["ready_opposing"].push_back({{"path", f.at("gate").at("detour").at("nodes")}, {"queued", false}});
        reverse();
    }
    SECTION("the direct route is clear after the other robot leaves") {
        // Моделируем сохранение своей позиции. Остальные роботы из более позднего кадра.
        const auto& later = sample.at("later");
        const auto dt = std::chrono::milliseconds(later.at("at_ms").get<Time>() - f.at("at_ms").get<Time>());
        f["prior_wait"] = replay::wait_record(&*held.wait, Clock::time_point{} + dt);
        f["held"] = later.at("held");
        f["occupants"] = later.at("occupants");
        const auto result = plan();
        REQUIRE(result.granted);
        CHECK_FALSE(result.detour);
        CHECK_FALSE(result.wait);
        CHECK(result.released_nodes == f.at("wanted").at("nodes").size());
    }
}

TEST_CASE("A moving robot can approach a later opposing junction without entering it",
          "[rolling-approach][rolling-junction][decision-replay]") {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_rolling_approach.json";
    const auto data = json::parse(std::ifstream(file));
    const auto g = read_map(data.at("graph"));
    const double speed = data.at("graph").at("speed");
    routing::Router router(g, speed);
    const TimedDetourPlanner planner(g, speed);

    // №1 у n069. За n070 уже занята n008. Оставляем старую base.
    const auto& blocked = data.at("blocked");
    CHECK(blocked.at("window_edges") == 0);
    CHECK(replay_frame(g, router, planner, blocked).blocking_robot == "amr-05");

    // Кадр 2327. Старая версия проверила n080, но не пробовала
    // остановку в n045. Восстанавливаем недостающие проверки из планов соседей.
    auto f = data.at("moving");
    const auto route = f.at("wanted").get<ProtectedRoute>();
    TrafficPassages claims;
    std::vector<ParkingContinuation> exits;
    for (const auto& peer : data.at("other")) {
        const auto& robot = peer.at("robot").get_ref<const std::string&>();
        const auto nodes = peer.at("nodes").get<std::vector<std::uint32_t>>();
        for (auto node : nodes)
            claims.add(g.map_id, g.nodes[node].id, robot, TrafficPassages::Part::Retained);
        exits.push_back({peer.at("end").get<std::uint32_t>(), nodes.back()});
    }
    std::vector<std::uint32_t> parked;
    for (const auto& o : f.at("occupants").get<std::vector<TrafficOccupant>>())
        if (!o.has_mission && o.stationary) parked.push_back(g.find_node(o.node).value());
    for (const auto& r : f.at("held").get<std::vector<ProtectedRoute>>())
        if (r.terminal_parking) parked.push_back(r.nodes.back());

    const auto stop = g.find_node("n045").value();
    for (auto node : {g.find_node("n044").value(), stop}) {
        const bool free = claims.can_wait(g.map_id, g.nodes[node].id, route.robot);
        REQUIRE(free);
        f["can_wait"][std::to_string(node)] = free;
    }
    const bool safe = !parking_blocks_exit(router, stop, parked, exits);
    REQUIRE(safe);
    f["parking"]["1"] = safe;

    // На ходу добавляется только n044 → n045. Узел n081 остаётся в horizon.
    SECTION("clear approach") { f["window_edges"] = 1; }
    SECTION("another robot needs the stop") {
        f["can_wait"][std::to_string(stop)] = false;
    }
    SECTION("waiting would close an exit") { f["parking"]["1"] = false; }
    SECTION("opposing traffic starts earlier") {
        f["opposing"].push_back({{"edge_index", GENERATE(0, 1)}});
    }
    replay_frame(g, router, planner, f);
}

TEST_CASE("A free approach does not authorize the opposing lane", "[rolling-approach]") {
    // Другая карта. Робот едет A → P. Дальше две развилки X и Y.
    Graph g;
    g.nodes = {{"A"}, {"P"}, {"X"}, {"Y"}, {"Q"}, {"B"}, {"C"}};
    g.edges = {{"AP",0,1,1}, {"PX",1,2,1}, {"XY",2,3,1}, {"YQ",3,4,1},
               {"BA",5,0,1}, {"CA",6,0,1}, {"BX",5,2,1}, {"YC",3,6,1}, {"QY",4,3,1}};
    const GrantWindow w(g, 1);
    constexpr std::array issued{0U, 1U};
    constexpr std::array path{1U, 2U, 3U, 4U};
    const auto grant = [&](std::size_t clear, bool opposing, bool free_p) {
        return w.rolling_junction_end(issued, path, clear,
            [&](auto i) { return !opposing || i == 1; },
            [&](auto i) { return i != 0 || free_p; },
            [&](auto i) { return opposing && i == 2; });
    };
    CHECK(grant(3, false, true) == 3); // Весь проезд свободен, едем до Q.
    CHECK(grant(3, true, true) == 1);  // Встречный Q → Y, едем до X.
    CHECK(grant(2, true, true) == 0);  // Выход за Y занят физически.
    CHECK(grant(3, true, false) == 0); // На подход уже есть заявка.
}

TEST_CASE("Choose the exit before committing past the last fork", "[last-fork][decision-replay]") {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_last_fork.json";
    const auto data = json::parse(std::ifstream(file));
    auto g = read_map(data.at("graph"));
    const double speed = data.at("graph").at("speed");
    auto f = data.at("frame");
    const auto held = f.at("held").get<std::vector<ProtectedRoute>>();
    REQUIRE(held.size() == 2);
    const auto& self = held.front();
    const auto& peer = held.back();
    const auto stop = g.find_node("n030").value();
    const auto fork = g.find_node("n023").value();
    const auto start = self.nodes.back();

    // Кадр 2572. Старое решение выдало две дуги и прошло развилку прямо.
    const auto wanted = f.at("wanted").get<ProtectedRoute>();
    REQUIRE(f.at("window_edges") == 2);
    REQUIRE(g.nodes[wanted.nodes.at(self.reached + 2)].id == "n080");
    REQUIRE(g.nodes[peer.nodes.at(peer.reached)].id == "n040");
    // В журнале нет запроса can_wait для новой ветки. У единственного
    // соседа с миссией весь остаток до конечной точки уже в base.
    REQUIRE(peer.terminal_parking);
    TrafficPassages claims;
    for (auto v : std::span(peer.nodes).subspan(peer.reached))
        claims.add(g.map_id, g.nodes[v].id, peer.robot, TrafficPassages::Part::Retained);
    const auto can_wait = [&](auto v) { return claims.can_wait(g.map_id, g.nodes[v].id, self.robot); };
    REQUIRE(can_wait(stop));
    f["can_wait"][std::to_string(stop)] = can_wait(stop);

    SECTION("turn now but never release the occupied merge") {
        routing::Router router(g, speed);
        const TimedDetourPlanner planner(g, speed);
        const auto result = replay_frame(g, router, planner, f, false);
        REQUIRE(result.granted);
        REQUIRE(result.detour);
        const auto& path = *result.detour;
        const auto count = result.released_nodes - self.nodes.size();
        REQUIRE(count == 2);
        REQUIRE(path.nodes.size() == path.edges.size() + 1);
        REQUIRE(path.nodes.size() > count + 1);
        CHECK(path.nodes[0] == start);
        CHECK(path.nodes[1] == fork);
        CHECK(path.nodes[2] == stop);
        CHECK(path.nodes.back() == wanted.nodes.back());
        CHECK(path.nodes[path.nodes.size() - 2] == peer.nodes[peer.reached]);
        CHECK_FALSE(std::ranges::contains(path.nodes, g.find_node("n080").value()));
        for (std::size_t i = 0; i < path.edges.size(); ++i) {
            CHECK(g.edges.at(path.edges[i]).from == path.nodes[i]);
            CHECK(g.edges.at(path.edges[i]).to == path.nodes[i + 1]);
        }
        const auto occupants = f.at("occupants").get<std::vector<TrafficOccupant>>();
        std::vector<std::uint32_t> parked{peer.nodes.back()};
        for (const auto& o : occupants)
            if (!o.has_mission && o.stationary) parked.push_back(g.find_node(o.node).value());
        REQUIRE(parking_exit_available(router, {stop, path.nodes.back()}, parked));
        const FixedRouteGate gate;
        CHECK(gate.detour_approach_clear(g, occupants, held, self, path, count, can_wait));
        // Даже если место ожидания разрешено, чужая base остаётся закрытой.
        CHECK_FALSE(gate.detour_approach_clear(g, occupants, held, self, path,
                                              path.edges.size() - 1, [](auto) { return true; }));
    }

    SECTION("keep the original approach") {
        SECTION("no confirmed motion") { f["observations"][peer.robot].erase("moving_order"); }
        SECTION("exit not confirmed") { f["observations"][peer.robot]["confirmed_exit_edges"] = 7; }
        SECTION("wrong map") { f["observations"][peer.robot]["moving_order"]["map_version"] = g.version + 1; }
        SECTION("exit soon") {
            for (auto edge : std::span(peer.edges).subspan(peer.reached)) g.edges[edge].max_speed = 10.0;
        }
        SECTION("detour too expensive") { g.edges.at(g.edge_index.at("n023_n030")).cost += 60; }
        SECTION("occupied branch") {
            f["occupants"].push_back(TrafficOccupant{"parked", g.map_id, "n030", true, false, 0.55});
        }
        SECTION("no waiting space after the turn") {
            for (auto node : {"n030", "n077", "n029"})
                f["can_wait"][std::to_string(g.find_node(node).value())] = false;
        }
        SECTION("opposing queue on the new exit") {
            f["ready_opposing"] = json::array({{{"path", {start, fork, stop}}, {"queued", true}}});
        }
        // Сравниваем и решение, и размер фактической выдачи со старым кадром.
        routing::Router router(g, speed);
        CHECK_FALSE(replay_frame(g, router, TimedDetourPlanner(g, speed), f).detour);
    }
}

TEST_CASE("Only the last fork before a confirmed opposing passage is decisive", "[last-fork]") {
    // A → X → Y → B → M → G. Встречный едет M → B → T.
    // Объезд X → D → M. Временная остановка в D, а не в M.
    Graph g;
    g.map_id = "fork";
    g.version = 1;
    g.nodes = {{"P"}, {"A"}, {"X"}, {"Y"}, {"B"}, {"M"}, {"G"}, {"D"}, {"T"}};
    g.edges = {{"PA",0,1,1}, {"AX",1,2,1}, {"XY",2,3,1}, {"YB",3,4,1}, {"BM",4,5,1},
               {"MG",5,6,1}, {"XD",2,7,2}, {"DM",7,5,2}, {"MB",5,4,1}, {"BT",4,8,10}};
    const ProtectedRoute self{"r", "r/s", "fork", 1, {0,1}, {0}, 1};
    const ProtectedRoute peer{"p", "p/s", "fork", 1, {5,4,8}, {8,9}, 0};
    const ProtectedRoute wanted{"r", "r/s", "fork", 1, {0,1,2,3,4,5,6}, {0,1,2,3,4,5}, 1};
    const std::array occupants{TrafficOccupant{"r","fork","A"}, TrafficOccupant{"p","fork","M"}};
    bool turn = true;
    SECTION("one fork before the conflict") {}
    SECTION("another fork ahead") {
        g.edges.push_back({"YT",3,8,1});
        turn = false;
    }
    const TimedDetourPlanner planner(g, 1);
    routing::Router router(g, 1);
    const DetourTiming timing{planner, [](const auto&) {
        return DetourObservation{.moving_order = DetourOrder{1,1}, .confirmed_exit_edges = 2};
    }, {}};
    const auto choice = FixedRouteGate{}.plan_extension(g, occupants, std::array{self, peer}, wanted,
        [](auto) { return true; }, &router, &timing, false, &planner.grant_window);
    REQUIRE(choice.granted);
    REQUIRE(choice.detour.has_value() == turn);
    if (turn) {
        CHECK(choice.detour->nodes == std::vector<std::uint32_t>{1,2,7,5,6});
        CHECK(choice.released_nodes == self.nodes.size() + 2);
    }
}

TEST_CASE("A detour can approach while a nearer robot clears their merge",
          "[merge-approach][decision-replay]") {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_merge_approach.json";
    const auto saved = json::parse(std::ifstream(file));
    auto g = read_map(saved.at("graph"));
    const double speed = saved.at("graph").at("speed");
    routing::Router router(g, speed);
    const TimedDetourPlanner planner(g, speed);
    const auto& window = planner.grant_window;

    // Решение до выдачи №11 и два запроса из того же такта, 96.977 с.
    const auto& f = saved.at("frame");
    const auto choice = replay_frame(g, router, planner, f);
    REQUIRE(choice.detour);
    const auto& path = *choice.detour;
    auto held = f.at("held").get<std::vector<ProtectedRoute>>();
    auto occupants = f.at("occupants").get<std::vector<TrafficOccupant>>();
    const auto base = [&](const std::string& robot) -> ProtectedRoute& {
        auto it = std::ranges::find(held, robot, &ProtectedRoute::robot);
        REQUIRE(it != held.end());
        return *it;
    };
    const auto& far = base(f.at("wanted").at("robot"));
    const auto near = saved.at("near").get<ProtectedRoute>();
    const auto other = saved.at("opposing").get<ProtectedRoute>();
    const auto& counter = base(other.robot);
    const auto grant = f.at("window_edges").get<std::size_t>();
    REQUIRE(grant == 7);
    REQUIRE(g.nodes[path.nodes.at(grant)].id == "n083");
    const IntersectionApproach a{std::span(path.nodes).first(grant + 1), std::span(path.edges).first(grant), 0};
    const IntersectionApproach b{std::span(near.nodes).subspan(near.reached),
                                 std::span(near.edges).subspan(near.reached), 0};
    std::vector<std::string> ids;
    for (auto v : std::span(other.nodes).subspan(counter.edges.size())) ids.push_back(g.nodes[v].id);
    const auto tail = std::span<const std::string>(ids);
    TrafficPassages claims;
    for (const auto& id : tail) claims.add(g.map_id, id, other.robot, TrafficPassages::Part::UnreleasedTail);
    const FixedRouteGate gate;
    const auto names = [&](auto nodes) {
        std::vector<std::string> result;
        for (auto v : nodes) result.push_back(g.nodes[v].id);
        return result;
    };
    const auto outside = std::span(other.nodes).subspan(counter.edges.size(), GrantWindow::intersection_lookahead + 1);
    std::vector<StoppedPassage> group{
        {a.nodes, {1, f.at("wait_ms")}, opposing_passage_edges(names(a.nodes), tail), true},
        {b.nodes, {1, 202}, opposing_passage_edges(names(b.nodes), tail), true},
        {outside, {1, 0}, opposing_passage_edges(tail, names(a.nodes)), false}};
    const auto safe = [&](std::size_t i, std::size_t end) {
        if (i == 0) return end == grant;
        return i == 1 && end == b.edges.size() && gate.check(g, occupants, held, near).granted;
    };
    // Обычная очередь сначала выбирает дальнего по накопленному ожиданию.
    const auto winner = plan_opposing_passage(window, {}, group, safe);
    REQUIRE(winner);
    REQUIRE(winner->member == 0);
    REQUIRE(winner->edges == grant);
    const auto choose = [&]() -> std::optional<MergeApproach> {
        const auto peers = merge_peers(group, *winner);
        if (!peers || peers->lead != 1 || peers->opposing != 2) return {};
        const auto end = window.shared_exit(b.nodes, b.edges.size(), group[1].shared,
            [&](auto at) { return safe(1, at); });
        if (!end) return {};
        return merge_approach(g, window, claims, occupants, far, near.robot, a, b, counter, "opposing", tail);
    };

    SECTION("other lanes do not interfere, a competing entrance does") {
        const std::array remote{g.find_node("n057").value(), g.find_node("n051").value()};
        group.push_back({remote, {2, 0}, {}, true});
        CHECK(choose());
        group.push_back(group[1]);
        CHECK_FALSE(choose());
    }
    SECTION("preserve confirmed progress and priority") {
        group[1].ready = false;
        CHECK_FALSE(choose());
        group[1].ready = true;
        ++group[0].rank.score;
        CHECK_FALSE(choose());
    }
    SECTION("the leader would still overlap the exit when parked") {
        auto& stop = g.nodes[b.nodes.back()];
        stop.x = g.nodes[a.nodes.back()].x;
        stop.y = g.nodes[a.nodes.back()].y;
        CHECK_FALSE(merge_approach(g, window, claims, occupants, far, near.robot, a, b, counter, "opposing", tail));
    }
    SECTION("a parked robot blocks the exit") {
        occupants.push_back({"parked", g.map_id, "n061", true, false, 0.55});
        CHECK_FALSE(choose());
    }
    SECTION("only two disjoint bases, even if the leader never moves") {
        REQUIRE(gate.check(g, occupants, held, near).granted);
        REQUIRE(g.nodes[b.nodes.back()].id == "n061");
        REQUIRE_FALSE(claims.can_wait(g.map_id, "n044", far.robot));
        const auto move = choose();
        REQUIRE(move);
        REQUIRE(move->edges == 2);
        CHECK(g.nodes[a.nodes[move->edges]].id == "n044");
        CHECK(g.nodes[a.nodes[4]].id == "n081");
        // Ставим реальный резерв, reached оставляем на n080.
        base(near.robot) = near;
        const auto permitted = [&](auto v) {
            return move->guard.permits(claims, far, counter, tail, g.nodes[v].id);
        };
        CHECK(gate.detour_approach_clear(g, occupants, held, far, path, move->edges, permitted));
        CHECK_FALSE(gate.detour_approach_clear(g, occupants, held, far, path, 4, [](auto) { return true; }));
        // Теперь моделируем подтверждённое прибытие ближнего, без таймера.
        auto& lead = base(near.robot);
        lead.reached = lead.edges.size();
        auto sample = std::ranges::find(occupants, near.robot, &TrafficOccupant::robot);
        REQUIRE(sample != occupants.end());
        REQUIRE(sample->pose);
        const auto& stop = g.nodes[lead.nodes.back()];
        sample->node = stop.id;
        sample->pose->x = stop.x;
        sample->pose->y = stop.y;
        sample->pose->sequence = static_cast<std::uint32_t>(2 * lead.reached);
        CHECK(gate.detour_approach_clear(g, occupants, held, far, path, grant, [](auto) { return true; }));
    }
    SECTION("hard reservations before and after the recorded tick win") {
        auto& blocker = base(saved.at("blocked").at("robot"));
        const auto cleared = blocker;
        blocker = saved.at("blocked").get<ProtectedRoute>();
        CHECK_FALSE(choose());
        CHECK_FALSE(gate.check(g, occupants, held, near).granted);
        blocker = cleared;
        base(far.robot) = saved.at("before").get<ProtectedRoute>();
        CHECK_FALSE(choose());
        CHECK_FALSE(gate.check(g, occupants, held, near).granted);
    }
    SECTION("a close opponent, a new attempt or another owner invalidates the approach") {
        const auto move = choose();
        REQUIRE(move);
        auto advanced = counter;
        const auto close = tail.subspan(4);
        advanced.nodes.assign(other.nodes.begin(), other.nodes.begin() + counter.nodes.size() + 4);
        advanced.edges.assign(other.edges.begin(), other.edges.begin() + counter.edges.size() + 4);
        CHECK_FALSE(merge_approach(g, window, claims, occupants, far, near.robot, a, b, advanced, "opposing", close));
        CHECK_FALSE(move->guard.permits(claims, far, advanced, close, "n044"));
        auto diverted = ids;
        diverted[6] = "elsewhere";
        CHECK_FALSE(move->guard.permits(claims, far, counter, diverted, "n044"));
        auto changed = counter;
        changed.key += "-retry";
        CHECK_FALSE(move->guard.permits(claims, far, changed, tail, "n044"));
        claims.add(g.map_id, "n044", "extra", TrafficPassages::Part::UnreleasedTail);
        CHECK_FALSE(choose());
        CHECK_FALSE(move->guard.permits(claims, far, counter, tail, "n044"));
    }
    SECTION("no time margin, no simultaneous approach") {
        // Тот же граф, но на длинном ребре дальний едет быстрее.
        g.edges[a.edges[2]].max_speed = 5.0;
        const GrantWindow fast(g, speed);
        CHECK_FALSE(fast.clears_before_arrival(b.edges, fast.remaining_time(a.edges.first(4), {0, 1.0})));
        CHECK_FALSE(merge_approach(g, fast, claims, occupants, far, near.robot, a, b, counter, "opposing", tail));
    }
    SECTION("a retained claim is never a horizon") {
        claims.add(g.map_id, "n044", counter.robot, TrafficPassages::Part::Retained);
        CHECK_FALSE(choose());
    }
}

TEST_CASE("A robot at the merge keeps its approach until the lane clears",
          "[merge-hold][merge-approach][decision-replay]") {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/merge_hold.json";
    const auto saved = json::parse(std::ifstream(file));
    auto g = read_map(saved.at("graph"));
    const double speed = saved.at("graph").at("speed");
    auto frame = saved.at("pause");
    const auto id = [&](const char* name) { return g.node_index.at(name); };
    const auto decide = [&] {
        routing::Router router(g, speed);
        const TimedDetourPlanner planner(g, speed);
        // Старый выбор P-K-A пропускал проверку B. У №9 здесь встречный J-B-X.
        TrafficPassages claims;
        claims.add(g.map_id, "B", "amr-03", TrafficPassages::Part::UnreleasedTail, {"J", "X"});
        frame["following_stops"][std::format("{}/{}/{}", id("X"), id("B"), id("J"))] =
            claims.can_wait_following(g.map_id, "B", "amr-01", {"X", "J"});
        return replay_frame(g, router, planner, frame, false);
    };

    SECTION("the leader paused at X or is still leaving J") {
        frame = saved.at(GENERATE("pause", "departing"));
        REQUIRE(frame.at("gate").at("detour").at("nodes").at(1) == id("K"));
        const auto choice = decide();
        CHECK_FALSE(choice.granted);
        CHECK_FALSE(choice.detour);
        CHECK(choice.released_nodes == frame.at("wanted").at("reached").get<std::size_t>() + 1);
        CHECK(choice.blocking_robot == "amr-02");
    }

    SECTION("State confirms the exit to N, the original tail is now free") {
        auto& lead = frame["held"][1];
        REQUIRE(lead.at("robot") == "amr-02");
        lead["reached"] = lead.at("edges").size();
        auto& robot = frame["occupants"][1];
        REQUIRE(robot.at("robot") == lead.at("robot"));
        robot["node"] = "N";
        robot["pose"]["x"] = g.nodes[id("N")].x;
        robot["pose"]["y"] = g.nodes[id("N")].y;
        robot["pose"]["sequence"] = 2 * lead.at("edges").size();
        const auto choice = decide();
        CHECK(choice.granted);
        CHECK_FALSE(choice.detour);
        CHECK(choice.released_nodes == frame.at("wanted").at("nodes").size());
    }

    SECTION("an exit in the horizon alone cannot freeze the alternative") {
        // Выход J-N не выдан. Дальше J ведущий может не поехать.
        auto& lead = frame["held"][1];
        lead["nodes"].erase(lead["nodes"].end() - 1);
        lead["edges"].erase(lead["edges"].end() - 1);
        lead["terminal_parking"] = false;
        const auto choice = decide();
        REQUIRE(choice.detour);
        CHECK(choice.detour->nodes[1] == id("K"));
    }

    SECTION("an oncoming base does not count as a leader clearing the merge") {
        // Вместо X-B-J-N робот едет X-Y-Y1 навстречу. Можно уступить дорогу.
        frame["held"][1]["nodes"] = {id("T"), id("H"), id("X"), id("Y"), id("Y1")};
        frame["held"][1]["edges"] = {g.edge_index.at("T_H"), g.edge_index.at("H_X"),
                                      g.edge_index.at("X_Y"), g.edge_index.at("Y_Y1")};
        const auto choice = decide();
        REQUIRE(choice.detour);
        CHECK(choice.detour->nodes[1] == id("K"));
    }

    SECTION("a genuinely free bypass can still start with a U-turn") {
        // Q освободилась и появился выезд в G в обход занятого J.
        auto& robots = frame["occupants"];
        REQUIRE(robots.at(3).at("node") == "Q");
        robots.erase(robots.begin() + 3);
        g.edges.push_back({"Q_G", id("Q"), id("G"), 18.5});
        for (const auto& base : frame.at("held"))
            frame["observations"][base.at("robot").get<std::string>()] = {{"fresh", false}, {"progress", nullptr}};
        const auto choice = decide();
        REQUIRE(choice.detour);
        CHECK(choice.detour->nodes == std::vector{id("P"), id("K"), id("A"), id("Q"), id("G")});
        CHECK(choice.released_nodes == frame.at("held").at(0).at("nodes").size() + choice.detour->edges.size());
    }
}

TEST_CASE("A shared approach can clear the first junction without choosing the fork",
          "[common-approach][decision-replay]") {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_common_approach.json";
    const auto data = json::parse(std::ifstream(file));
    auto graph = read_map(data.at("graph"));
    const double speed = data.at("graph").at("speed");
    routing::Router router(graph, speed);
    const TimedDetourPlanner planner(graph, speed);
    auto f = data.at("frame");
    const auto wanted = f.at("wanted").get<ProtectedRoute>();
    const auto held = f.at("held").get<std::vector<ProtectedRoute>>();
    const auto base = std::ranges::find(held, wanted.robot, &ProtectedRoute::robot);
    REQUIRE(base != held.end());
    REQUIRE(graph.nodes.at(base->nodes.back()).id == "n082");

    // Кадр 1821. Раньше объезд был найден, но выдача осталась нулевой.
    REQUIRE(f.at("window_edges") == 0);
    REQUIRE(replay_frame(graph, router, planner, f).detour);

    // Заявки восстанавливаем из реальных base и horizon на момент решения.
    TrafficPassages claims;
    std::map<std::string, std::vector<std::string>> paths = data.at("tails");
    for (const auto& peer : held) {
        auto& path = paths[peer.robot];
        std::vector<std::string> issued;
        for (auto v : peer.nodes) issued.push_back(graph.nodes[v].id);
        path.insert(path.begin(), issued.begin(), issued.end());
        claims.add_active_step(graph.map_id, peer.robot, std::span(&path, 1),
                               {0, peer.reached, peer.nodes.size(), true});
    }
    REQUIRE_FALSE(claims.can_wait(graph.map_id, "n080", wanted.robot));
    const auto follows = [&] {
        return claims.can_wait_following(graph.map_id, "n080", wanted.robot, {"n081", "n023"});
    };
    REQUIRE(follows());
    // В соседнем кадре 1817 при тех же чужих резервах проверен выход из n080.
    f["parking"] = data.at("priorParking");
    f["check_common_approach"] = true;
    const auto key = std::format("{}/{}/{}", graph.node_index.at("n081"),
                                 graph.node_index.at("n080"), graph.node_index.at("n023"));
    f["following_stops"][key] = follows();

    SECTION("only two more edges, original horizon and no tail replacement") {
        f["window_edges"] = 2;
        const auto choice = replay_frame(graph, router, planner, f);
        REQUIRE_FALSE(choice.detour);
        REQUIRE(choice.released_nodes == base->nodes.size() + 2);
        CHECK(graph.nodes.at(wanted.nodes.at(choice.released_nodes - 1)).id == "n080");
        CHECK(graph.nodes.at(wanted.nodes.at(choice.released_nodes)).id == "n023");
    }
    SECTION("a third robot needs the opposite direction") {
        claims.add(graph.map_id, "n080", "other", TrafficPassages::Part::UnreleasedTail, {"n023", "n081"});
        f["following_stops"][key] = follows();
        REQUIRE_FALSE(follows());
        replay_frame(graph, router, planner, f);
    }
    SECTION("the stop would close a protected departure") {
        f["parking"]["2"] = false;
        replay_frame(graph, router, planner, f);
    }
    SECTION("the entry or the next edge is contested") {
        f["opposing"].push_back({{"edge_index", GENERATE(0, 1, 2)}});
        replay_frame(graph, router, planner, f);
    }
}
TEST_CASE("A common approach stops before the fork and keeps both choices", "[common-approach]") {
    // A → X → P → F → B/D → G. В X есть ещё въезд, у P два ребра к F.
    Graph g;
    g.map_id = "test";
    g.version = 1;
    g.nodes = {{"A"}, {"X"}, {"P"}, {"F"}, {"B"}, {"D"}, {"G"}, {"Y"}};
    g.edges = {{"AX",0,1,1}, {"XP",1,2,1}, {"PF",2,3,1}, {"FB",3,4,1}, {"BG",4,6,1},
               {"FD",3,5,2}, {"DG",5,6,2}, {"YX",7,1,1}, {"PF2",2,3,3}};
    g = read_map(replay::map_record(g, 1));
    const GrantWindow window(g, 1);
    routing::Router router(g, 1);
    const FixedRouteGate gate;
    ProtectedRoute base{"r", "m/s0", "test", 1, {0}, {}, 0};
    ProtectedRoute wanted{"r", "m/s0", "test", 1, {0,1,2,3,4,6}, {0,1,2,3,4}, 0};
    std::vector<TrafficOccupant> fleet{{"r","test","A",true,true}, {"other","test","B",true,false}};
    const auto plan = [&] {
        return gate.plan_extension(g, fleet, std::span(&base, 1), wanted,
            [](auto node) { return node != 2; }, &router, nullptr, false, &window);
    };
    auto choice = plan();
    REQUIRE(choice.detour);
    REQUIRE(choice.detour->edges.at(2) == 2);
    const auto approach = [&] {
        return gate.common_approach(window, base, wanted, choice,
            [](auto) { return false; }, [](auto i) { return i == 2; });
    };
    SECTION("same endpoints but another exit edge") {
        choice.detour->edges[2] = 8;
        CHECK_FALSE(approach());
    }
    SECTION("exit not checked beyond P") {
        choice.released_nodes = 3;
        CHECK_FALSE(approach());
    }
    SECTION("at P decide again using current occupancy") {
        const auto grant = approach();
        REQUIRE(grant);
        REQUIRE(grant->released_nodes == 3);
        REQUIRE_FALSE(grant->detour);
        base.nodes = {0,1,2};
        base.edges = {0,1};
        CHECK(gate.check(g, fleet, std::span(&base, 1), base).granted);
        // Только после State у P рассчитываем следующую выдачу.
        base.reached = wanted.reached = 2;
        fleet[0].node = "P";
        const bool released = GENERATE(false, true);
        if (released) fleet.pop_back();
        const auto next = plan();
        REQUIRE(next.granted);
        if (released) CHECK_FALSE(next.detour);
        else {
            REQUIRE(next.detour);
            CHECK(next.detour->nodes == std::vector<std::uint32_t>{2,3,5,6});
        }
    }
}

TEST_CASE("A temporary exit can be skipped before the turn is granted", "[departure-loop][decision-replay]") {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_departure_loop.json";
    const auto data = json::parse(std::ifstream(file));
    auto graph = read_map(data.at("map"));
    const double speed = data.at("map").at("speed");
    routing::Router router(graph, speed);
    const TimedDetourPlanner planner(graph, speed);
    auto f = data.at("before");

    // Кадр 1811. На ходу обычное продление уже захватывало поворот в карман.
    REQUIRE(f.at("window_edges") == 2);
    REQUIRE(replay_frame(graph, router, planner, f).granted);
    // В старом кадре проверяли только n044. Моделируем разрешённые
    // остановки перед развилкой и на выходе короткой ветки.
    f["check_departure_loop"] = true;
    f["parking"]["0"] = f["parking"]["8"] = true;
    f["can_wait"][std::to_string(graph.node_index.at("n055"))] = true;
    f["window_edges"] = 0;
    const auto held = replay_frame(graph, router, planner, f);
    CHECK_FALSE(held.detour);

    // Запрет ожидания перед X или на выходе сохраняет обычное продление.
    for (auto index : {"0", "8"}) {
        auto denied = f;
        denied["parking"][index] = false;
        denied["window_edges"] = 2;
        replay_frame(graph, router, planner, denied);
    }
    // Свободная по габаритам точка может уже понадобиться встречному.
    f["can_wait"][std::to_string(graph.node_index.at("n055"))] = false;
    f["window_edges"] = 2;
    replay_frame(graph, router, planner, f);
    // Кадр 1487 — путь до цели занят. Кадр 1900 — поворот в n044 уже выдан.
    for (auto key : {"start", "after"}) {
        auto unchanged = data.at(key);
        unchanged["check_departure_loop"] = true;
        replay_frame(graph, router, planner, unchanged);
    }
}

TEST_CASE("A pocket cannot override the next stop or traffic", "[departure-loop][decision-replay]") {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_departure_loop.json";
    const auto data = json::parse(std::ifstream(file));
    auto graph = read_map(data.at("map"));
    const double speed = data.at("map").at("speed");
    routing::Router router(graph, speed);
    const TimedDetourPlanner planner(graph, speed);
    const auto& window = planner.grant_window;
    auto f = data.at("before");
    auto wanted = f.at("wanted").get<ProtectedRoute>();
    auto held = f.at("held").get<std::vector<ProtectedRoute>>();
    auto fleet = f.at("occupants").get<std::vector<TrafficOccupant>>();
    const auto owner = std::ranges::find(held, wanted.robot, &ProtectedRoute::robot);
    REQUIRE(owner != held.end());
    auto base = *owner;
    const auto id = [&](const char* key) { return graph.node_index.at(key); };
    const auto yes = [](auto) { return true; };
    const auto review = [&] {
        const auto choice = FixedRouteGate{}.plan_extension(graph, fleet, held, wanted, yes);
        return FixedRouteGate::review_departure_loop(window, base, wanted, choice, 2, yes);
    };
    REQUIRE(review());

    SECTION("the shortcut has become occupied") {
        fleet.push_back({"parked", graph.map_id, "n055", true, false, 0.55});
        CHECK_FALSE(review());
    }
    SECTION("a required visit ends this step, even if the next step comes back") {
        // n073 — цель самого шага. Последующее движение к n064 в него не входит.
        const auto end = std::ranges::find(wanted.nodes, id("n073"));
        REQUIRE(end != wanted.nodes.end());
        wanted.nodes.erase(end + 1, wanted.nodes.end());
        wanted.edges.resize(wanted.nodes.size() - 1);
        CHECK_FALSE(review());
    }
    SECTION("a free route with no loop keeps moving") {
        // Оставляем прямую ветку X → Q без заезда в карман.
        const auto fork = std::ranges::find(wanted.nodes, id("n006"));
        REQUIRE(fork != wanted.nodes.end());
        const auto back = std::find(fork + 1, wanted.nodes.end(), *fork);
        REQUIRE(back != wanted.nodes.end());
        wanted.edges.erase(wanted.edges.begin() + (fork - wanted.nodes.begin()),
                           wanted.edges.begin() + (back - wanted.nodes.begin()));
        wanted.nodes.erase(fork + 1, back + 1);
        CHECK_FALSE(review());
    }
    SECTION("confirmed stop uses a new snapshot") {
        // Кадр 1872. У соседей уже другие резервы. У №9 моделируем остановку
        // без прежнего продления, которое мы удержали в кадре 1811.
        const auto& arrival = data.at("arrival");
        held = arrival.at("held").get<std::vector<ProtectedRoute>>();
        fleet = arrival.at("occupants").get<std::vector<TrafficOccupant>>();
        const auto self = std::ranges::find(fleet, wanted.robot, &TrafficOccupant::robot);
        REQUIRE(self != fleet.end());
        REQUIRE(self->node == "n018");
        self->stationary = true;
        base.reached = wanted.reached = base.nodes.size() - 1;
        held.push_back(base);
        const auto replan = [&] {
            return FixedRouteGate{}.plan_extension(graph, fleet, held, wanted, yes, &router,
                nullptr, false, &window, false, {}, true, false, true);
        };
        const auto next = replan();
        REQUIRE(next.shorter_tail);
        REQUIRE(next.detour);
        CHECK(next.detour->nodes == std::vector<std::uint32_t>{
            id("n018"), id("n006"), id("n055"), id("n005"), id("n004"),
            id("n076"), id("n056"), id("n001"), id("n064")});

        // Выйти в n055 не разрешаем по старому решению, если за время
        // подъезда место занял ещё один робот.
        fleet.push_back({"parked", graph.map_id, "n055", true, false, 0.55});
        const auto changed = replan();
        if (changed.granted) {
            const auto path = changed.detour ? std::span(changed.detour->nodes) :
                std::span<const std::uint32_t>(wanted.nodes).subspan(base.nodes.size() - 1);
            const auto count = changed.released_nodes - base.nodes.size() + 1;
            REQUIRE(count <= path.size());
            CHECK_FALSE(std::ranges::contains(path.first(count), id("n055")));
        }
    }
}

TEST_CASE("v10 distinguishes a nearby exit from an occupied access", "[near-point-exit][decision-replay]") {
    std::ifstream in(std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_near_exit.json");
    REQUIRE(in.is_open());
    const auto data = json::parse(in);
    const auto graph = read_map(data.at("map"));
    const auto speed = data.at("map").at("speed").get<double>();
    routing::Router router(graph, speed);
    const GrantWindow window(graph, speed);
    REQUIRE(data.at("cases").size() == 7);

    for (const auto& frame : data.at("cases")) {
        const auto line = frame.at("i").get<int>();
        CAPTURE(line);
        const auto robot = frame.at("robot").get<std::string>();
        const auto from = frame.at("from").get<std::uint32_t>();
        const auto fleet = frame.at("occupants").get<std::vector<TrafficOccupant>>();
        const auto goals = frame.at("goals").get<std::vector<std::uint32_t>>();
        const auto held = frame.at("held").get<std::vector<ProtectedRoute>>();
        std::map<std::string, ProtectedRoute> bases;
        std::vector<ProtectedRoute> others;
        std::vector<TransitPassage> passages;
        std::vector<ParkingContinuation> exits;
        for (const auto& h : held) {
            bases.emplace(h.robot, h);
            if (h.robot == robot) continue;
            others.push_back(h);
            const auto edges = frame.at("tails").at(h.robot).get<std::vector<std::uint32_t>>();
            for (auto e : edges) passages.push_back({h.robot, e});
            if (!edges.empty() && graph.edges.at(edges.back()).to != h.nodes.back())
                exits.push_back({h.nodes.back(), graph.edges.at(edges.back()).to, false, h.robot});
        }
        if (frame.at("n") == 4) {
            // №9 идёт к той же точке. Её путь нельзя использовать для стоянки №4.
            const ServiceDepartureLimits limits{window, {}, exits, [&](auto node) {
                return !std::ranges::contains(goals, node) && std::ranges::none_of(passages, [&](auto p) {
                    const auto& edge = graph.edges.at(p.edge);
                    return edge.from == node || edge.to == node;
                });
            }};
            const auto planned = data.at("next").get<ProtectedRoute>();
            const auto exit = service_departure_route(graph, router, planned, window.single_access(from),
                                                      fleet, bases, true, &limits);
            if (line == 2276) {
                CHECK_FALSE(exit); // №1 ещё держит n001.
                continue;
            }
            REQUIRE(exit);
            CHECK(graph.nodes[exit->nodes.back()].id == (line == 2449 ? "n086" : "n059"));
            if (line == 2449) {
                CHECK(exit->nodes == std::vector<std::uint32_t>{from, graph.node_index.at("n001"),
                                                                graph.node_index.at("n086")});
                CHECK_FALSE(service_departure_route(graph, router, planned, window.single_access(from),
                                                     fleet, bases, false, &limits));
                auto busy = limits;
                busy.can_wait = [](auto) { return false; };
                CHECK_FALSE(service_departure_route(graph, router, planned, window.single_access(from),
                                                     fleet, bases, true, &busy));
                // №9 не может поехать вслед за прогнозом. Её n005 ещё держит №1.
                auto nine = bases.at("amr-04");
                nine.nodes.push_back(graph.node_index.at("n005"));
                nine.edges.push_back(graph.edge_index.at("n055_n005"));
                CHECK_FALSE(FixedRouteGate{}.check(graph, fleet, held, nine).granted);
            }
            continue;
        }
        // №3 и №12. Дальний карман стал доступен только после State от №6.
        const auto far = work_point::departure_with_traffic(graph, router, window, from, robot,
                                                            {fleet, bases, goals, exits});
        CHECK(far.has_value() == (line >= 1295));
        const auto near = near_point_departure(graph, router, window, {fleet, others, goals, exits, passages},
                                               robot, from);
        REQUIRE(near);
        CHECK(graph.nodes[near->nodes.back()].id == (frame.at("n") == 3 ? "n050" : "n017"));
        if (far) CHECK(near->seconds < far->seconds);
    }
}

TEST_CASE("A blocked detour can wait for the other branch to open", "[blocked-detour][decision-replay]") {
    const auto run = GENERATE("prev", "gpu");
    CAPTURE(run);
    std::ifstream input(std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_blocked_detour.json");
    const auto saved = json::parse(input);
    const auto& sample = saved.at(run);
    const auto& frame = sample.at("frame");
    const auto graph = read_map(saved.at("map"));
    const auto speed = saved.at("map").at("speed").get<double>();
    const TimedDetourPlanner planner(graph, speed);
    routing::Router router(graph, speed);
    // Воспроизводим старый выбор и фактическую длину первой выдачи.
    const auto chosen = replay_frame(graph, router, planner, frame);
    REQUIRE(chosen.detour);
    const auto& via = *chosen.detour;
    const auto grant = frame.at("window_edges").get<std::size_t>();
    const auto wanted = frame.at("wanted").get<ProtectedRoute>();
    auto held = frame.at("held").get<std::vector<ProtectedRoute>>();
    const auto fleet = frame.at("occupants").get<std::vector<TrafficOccupant>>();
    const auto own = std::ranges::find(held, wanted.robot, &ProtectedRoute::robot);
    REQUIRE(own != held.end());
    const auto here = *own;
    if (sample.contains("winner")) {
        // №11 получила участок между расчётом объезда №9 и его выдачей.
        const auto winner = sample.at("winner").get<ProtectedRoute>();
        const auto lead = std::ranges::find(held, winner.robot, &ProtectedRoute::robot);
        REQUIRE(lead != held.end());
        *lead = winner;
    }
    const auto open = [](auto) { return true; };
    REQUIRE(FixedRouteGate{}.detour_approach_clear(graph, fleet, held, here, via, grant, open));
    // В старом кадре gate не запрашивал наблюдение. Восстанавливаем его из MQTT State.
    const auto& s = sample.at("observed");
    const auto found = std::ranges::find(held, s.at("robot").get<std::string>(), &ProtectedRoute::robot);
    REQUIRE(found != held.end());
    const auto& peer = *found;
    REQUIRE(graph.nodes[peer.nodes[peer.reached]].id == s.at("node").get<std::string>());
    DetourObservation motion{.fresh = true, .moving_order = DetourOrder{graph.version, s.at("revision")},
                             .confirmed_exit_edges = s.at("confirmed")};
    motion.progress = planner.forecast.progress_at(graph, std::span(peer.edges).first(peer.reached + 1),
        peer.reached, {DetourTiming::now - s.at("age").get<Time>(), s.at("x"), s.at("y"), s.at("theta")}, 0.5);
    REQUIRE(motion.progress);
    motion.progress->confirmed_edges = motion.confirmed_exit_edges;
    DetourObservation ahead;
    DetourTiming timing{planner, [&](const auto& r) {
        return r.robot == peer.robot ? motion : ahead;
    }, {}};
    std::optional<DetourReview> review;
    TrafficPassages claims;
    std::vector<ParkingContinuation> exits;
    for (const auto& move : sample.at("moves")) {
        const auto& id = move.at("robot").get_ref<const std::string&>();
        const auto other = std::ranges::find(held, id, &ProtectedRoute::robot);
        REQUIRE(other != held.end());
        const auto goal = graph.node_index.at(move.at("tail").back().get<std::string>());
        if (other->nodes.back() != goal) exits.push_back({other->nodes.back(), goal});
        for (const auto& node : move.at("tail"))
            claims.add(here.map, node.get_ref<const std::string&>(), id, TrafficPassages::Part::UnreleasedTail);
    }
    const auto safe = [&](auto node) {
        return claims.can_wait(here.map, graph.nodes[node].id, here.robot) &&
               !parking_blocks_exit(router, node, {}, exits);
    };
    const auto pause = [&] {
        return FixedRouteGate::wait_before_detour(here, wanted, via, grant, held, timing, review, safe);
    };
    // Проверяем отказы до первого ожидания и возвращаем исходный State.
    {
        const auto initial = motion;
        motion.fresh = false;
        CHECK_FALSE(pause());
        motion.fresh = true;
        ++motion.moving_order->map_version;
        CHECK_FALSE(pause());
        --motion.moving_order->map_version;
        motion.confirmed_exit_edges = 0;
        CHECK_FALSE(pause());
        motion = initial;
    }
    REQUIRE(pause() == &peer);
    REQUIRE(review);
    const auto deadline = review->until;
    SECTION("Repeated states cannot renew the deadline") {
        timing.tick += std::chrono::milliseconds(200);
        REQUIRE(pause());
        CHECK(review->until == deadline);
        timing.tick = deadline;
        CHECK_FALSE(pause());
    }
    SECTION("A new claim or a stopped peer cancels the wait") {
        motion.moving_order.reset();
        CHECK_FALSE(pause());
        motion.moving_order = DetourOrder{graph.version, s.at("revision")};
        claims.add(here.map, graph.nodes[here.nodes.back()].id, "third", TrafficPassages::Part::UnreleasedTail);
        CHECK_FALSE(pause());
    }
    SECTION("A free or quickly clearing detour remains available") {
        const std::array only{here, peer};
        CHECK_FALSE(FixedRouteGate::wait_before_detour(here, wanted, via, grant, only, timing, review, open));
        // Сосед уходит с ветки до нашего подъезда. Одного резерва для ожидания мало.
        REQUIRE(via.edges.size() > 4);
        ProtectedRoute other{"other", "other/s0", here.map, here.version,
                             {via.nodes[4], via.nodes[5]}, {via.edges[4]}};
        const std::array busy{here, peer, other};
        REQUIRE(FixedRouteGate::wait_before_detour(here, wanted, via, grant, busy, timing, review, open));
        ahead = {.fresh = true, .moving_order = DetourOrder{graph.version, 1}, .confirmed_exit_edges = 1};
        CHECK_FALSE(FixedRouteGate::wait_before_detour(here, wanted, via, grant, busy, timing, review, open));
    }
    SECTION("Do not delay a useful approach or an already released movement") {
        auto moving = here;
        --moving.reached;
        CHECK_FALSE(FixedRouteGate::wait_before_detour(moving, wanted, via, grant, held, timing, review, open));
        CHECK_FALSE(FixedRouteGate::wait_before_detour(here, wanted, via, via.edges.size(), held, timing, review, open));
        auto common = here;
        common.nodes.insert(common.nodes.end(), via.nodes.begin() + 1, via.nodes.end());
        common.edges.insert(common.edges.end(), via.edges.begin(), via.edges.end());
        CHECK_FALSE(FixedRouteGate::wait_before_detour(here, common, via, grant, held, timing, review, open));
    }
    SECTION("Keep the reservation until the peer actually clears the branch") {
        // Меняем только положение №9. Все чужие резервы берём из реальных кадров.
        for (const auto* key : {"before", "after"}) {
            const auto& snapshot = sample.at(key);
            auto routes = snapshot.at("held").get<std::vector<ProtectedRoute>>();
            auto robots = snapshot.at("occupants").get<std::vector<TrafficOccupant>>();
            const auto replace = [&](auto& list, const auto& value) {
                const auto it = std::ranges::find(list, here.robot, [](const auto& r) { return r.robot; });
                REQUIRE(it != list.end());
                *it = value;
            };
            const auto position = std::ranges::find(fleet, here.robot, &TrafficOccupant::robot);
            REQUIRE(position != fleet.end());
            replace(routes, here);
            replace(robots, *position);
            auto first = here;
            first.nodes.push_back(wanted.nodes[here.nodes.size()]);
            first.edges.push_back(wanted.edges[here.edges.size()]);
            const bool after = std::string_view(key) == "after";
            CHECK(FixedRouteGate{}.check(graph, robots, routes, first).granted == after);
            timing.tick = Clock::time_point{} + std::chrono::milliseconds(snapshot.at("ms").get<Time>());
            motion.fresh = false;
            motion.progress.reset();
            const auto* pending = FixedRouteGate::wait_before_detour(here, wanted, via, grant, routes, timing, review, open);
            CHECK((pending == nullptr) == after);
            if (!after) continue;
            CHECK(timing.tick < deadline);
            const auto next = FixedRouteGate{}.plan_extension(graph, robots, routes, wanted, open, &router,
                &timing, false, &planner.grant_window, false, {}, true, false, true);
            REQUIRE(next.granted);
            REQUIRE(next.detour);
            CHECK(next.detour->nodes[1] == first.nodes.back());
        }
    }
}

TEST_CASE("A new reservation closes the detour beyond a shared fork", "[fork-review][decision-replay]") {
    std::ifstream input(std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_detour_fork.json");
    const auto saved = json::parse(input);
    const auto graph = read_map(saved.at("map"));
    const auto speed = saved.at("map").at("speed").get<double>();
    TimedDetourPlanner planner(graph, speed);
    routing::Router router(graph, speed);
    const auto& window = planner.grant_window;
    const auto& frame = saved.at("fork");
    const auto& winner = saved.at("winner");
    const auto& ahead = saved.at("ahead");
    const auto& states = saved.at("states");
    REQUIRE(frame.at("at_ms") == winner.at("at_ms"));
    REQUIRE(frame.at("at_ms") == ahead.at("at_ms"));
    // Те же три решения до выдачи. №4 ждёт №1, а №10 пока видит свободный объезд.
    auto waiting = replay_frame(graph, router, planner, ahead);
    REQUIRE(waiting.wait);
    REQUIRE(waiting.wait->confirmed_exit);
    REQUIRE(replay_frame(graph, router, planner, winner).granted);
    const auto choice = replay_frame(graph, router, planner, frame);
    REQUIRE(choice.detour);
    const auto& via = *choice.detour;
    const auto grant = frame.at("window_edges").get<std::size_t>();
    const auto wanted = frame.at("wanted").get<ProtectedRoute>();
    auto held = frame.at("held").get<std::vector<ProtectedRoute>>();
    auto fleet = frame.at("occupants").get<std::vector<TrafficOccupant>>();
    const auto find = [&](const auto& id) -> ProtectedRoute& {
        const auto it = std::ranges::find(held, id, &ProtectedRoute::robot);
        REQUIRE(it != held.end());
        return *it;
    };
    const auto base = find(wanted.robot);
    const auto path = std::span(wanted.nodes).subspan(base.reached);
    REQUIRE(graph.nodes[path[0]].id == "n054");
    REQUIRE(graph.nodes[path[1]].id == "n005");
    REQUIRE(graph.nodes[path[2]].id == "n055");
    REQUIRE(graph.nodes[via.nodes.at(grant)].id == "n029");

    // В резерв попадает только выданная часть пути победителя, без horizon.
    const auto issue = [&](const json& f) {
        auto route = f.at("wanted").get<ProtectedRoute>();
        auto& current = find(route.robot);
        const auto old = current.nodes.size();
        route.nodes.resize(old + f.at("window_edges").get<std::size_t>());
        route.edges.resize(route.nodes.size() - 1);
        current = std::move(route);
        return ForkReview::Growth{&current, old, f.at("revision").get<std::uint32_t>()};
    };
    auto growth = issue(winner);
    REQUIRE(graph.nodes[growth.route->nodes.back()].id == "n080");
    const auto& peer = find(ahead.at("wanted").at("robot").get<std::string>());
    REQUIRE(graph.nodes[peer.nodes[peer.reached]].id == states[0].at("lastNodeId").get<std::string>());
    REQUIRE_FALSE(states[0].at("driving").get<bool>());
    const auto open = [](auto) { return true; };
    REQUIRE(FixedRouteGate{}.detour_approach_clear(graph, fleet, held, base, via, grant, open));
    // Проверяем стоянку по реальным продолжениям обоих соседей.
    TrafficPassages claims;
    std::vector<ParkingContinuation> exits;
    const std::array tails{ahead.at("wanted").get<ProtectedRoute>(), winner.at("wanted").get<ProtectedRoute>()};
    const auto refresh = [&] {
        claims = {};
        exits.clear();
        for (const auto& r : tails) {
            const auto& current = find(r.robot);
            exits.push_back({current.nodes.back(), r.nodes.back()});
            for (auto n : std::span(r.nodes).subspan(current.reached))
                claims.add(r.map, graph.nodes[n].id, r.robot, TrafficPassages::Part::UnreleasedTail);
        }
    };
    refresh();
    bool permit = true, stopped = true;
    const auto safe = [&](auto n) {
        return permit && claims.can_wait(base.map, graph.nodes[n].id, base.robot) &&
            !parking_blocks_exit(router, n, {}, exits);
    };
    REQUIRE(safe(base.nodes.back()));
    std::optional<ForkReview> review;
    const auto pause = [&](const routing::Route& route, Time ms, bool updated) {
        const auto added = updated ? std::span(&growth, 1) : std::span<ForkReview::Growth>{};
        return wait_at_fork(window, base, wanted, route, grant, held, added,
            Clock::time_point{} + std::chrono::milliseconds(ms), ms, review,
            [&](const auto& p) {
                REQUIRE(p.key == peer.key);
                return ForkReview::Peer{stopped, waiting.wait ? &*waiting.wait : nullptr};
            }, safe);
    };
    CHECK_FALSE(pause(via, 0, false)); // Никакой новой выдачи.
    permit = false;
    CHECK_FALSE(pause(via, 0, true));
    permit = true;
    stopped = false;
    CHECK_FALSE(pause(via, 0, true));
    stopped = true;
    waiting.wait->confirmed_exit = false;
    CHECK_FALSE(pause(via, 0, true));
    waiting.wait->confirmed_exit = true;
    ++growth.revision;
    CHECK_FALSE(pause(via, 0, true)); // Выезд относится к другой ревизии.
    --growth.revision;
    const auto first = growth.first;
    growth.first = growth.route->nodes.size();
    CHECK_FALSE(pause(via, 0, true));
    growth.first = first;
    REQUIRE_FALSE(review);
    REQUIRE(pause(via, 0, true) == &peer);
    REQUIRE(review);
    const auto deadline = review->until;
    CHECK(deadline == waiting.wait->until);
    const auto budget = std::chrono::duration_cast<std::chrono::milliseconds>(deadline.time_since_epoch()).count();
    REQUIRE(budget == 6764);

    // Пересчёт предлагает ещё более дорогой путь. Срок на этой развилке один.
    DetourObservation motion;
    DetourTiming timing{planner, [&](const auto& r) {
        return r.robot == peer.robot ? motion : DetourObservation{};
    }, {}};
    const auto recalculate = [&] {
        return FixedRouteGate{}.plan_extension(graph, fleet, held, wanted, safe, &router,
            &timing, false, &window, false, {}, true);
    };
    const auto other = recalculate();
    REQUIRE(other.detour);
    REQUIRE(graph.nodes[other.detour->nodes.at(2)].id == "n004");
    CHECK(other.detour->seconds > via.seconds);
    waiting.wait->until += std::chrono::seconds(5);
    REQUIRE(pause(*other.detour, 200, false));
    CHECK(review->until == deadline);
    CHECK_FALSE(pause(via, budget, true));
    CHECK_FALSE(pause(via, budget + 1, true));

    // В реальном заезде №10 к этому моменту уже ушла к n029. В альтернативе
    // оставляем только её в n054, остальные позиции и base берём из журнала.
    const auto& release = saved.at("release");
    REQUIRE(replay_frame(graph, router, planner, release).granted);
    REQUIRE(replay_frame(graph, router, planner, saved.at("far")).blocking_robot == growth.route->robot);
    const auto position = std::ranges::find(fleet, base.robot, &TrafficOccupant::robot);
    REQUIRE(position != fleet.end());
    const auto original = *position;
    const auto restore = [&](const json& f) {
        const auto snapshot = f.at("held").get<std::vector<ProtectedRoute>>();
        for (const auto& r : snapshot) if (r.robot != base.robot) find(r.robot) = r;
        fleet = f.at("occupants").get<std::vector<TrafficOccupant>>();
        const auto here = std::ranges::find(fleet, base.robot, &TrafficOccupant::robot);
        REQUIRE(here != fleet.end());
        *here = original;
        refresh();
    };
    restore(release);
    // Оставив №10 на месте, не перекрываем №4 попутную остановку
    // за перекрёстком и последующий выезд из общей конечной точки.
    const auto& advance = tails.front();
    const auto ahead_path = std::span(advance.nodes).subspan(advance.reached);
    TrafficPassages behind;
    std::array<std::vector<std::string>, 1> steps;
    for (auto node : wanted.nodes) steps[0].push_back(graph.nodes[node].id);
    behind.add_active_step(base.map, base.robot, steps, {0, base.reached, base.nodes.size(), true});
    const auto follow = [&](auto i) {
        return behind.can_wait_following(base.map, graph.nodes[ahead_path[i]].id, peer.robot,
            {graph.nodes[ahead_path[i - 1]].id, graph.nodes[ahead_path[i + 1]].id});
    };
    REQUIRE(FixedRouteGate{}.check(graph, fleet, held, advance).granted);
    const auto exit = window.junction_end(ahead_path.first(1), ahead_path, ahead_path.size() - 1, true, follow);
    REQUIRE(exit);
    REQUIRE(*exit == release.at("window_edges").get<std::size_t>());
    std::map<std::string, ProtectedRoute> protected_routes;
    for (const auto& r : held) protected_routes.emplace(r.robot, r);
    const std::array goals{wanted.nodes.back(), graph.node_index.at("n062"), tails.back().nodes.back()};
    const std::array continuations{ParkingContinuation{base.nodes.back(), goals[0], false, base.robot},
        ParkingContinuation{find(tails.back().robot).nodes.back(), goals[2], false, tails.back().robot}};
    REQUIRE(work_point::departure_with_traffic(graph, router, window, goals[0], peer.robot,
        {fleet, protected_routes, goals, continuations}, ProjectedStop{base.robot, base.nodes.back()}));
    issue(release);
    refresh();
    waiting.wait.reset();
    const auto offset = [&](const json& f) { return f.at("ms").get<Time>() - frame.at("at_ms").get<Time>(); };
    REQUIRE(pause(*other.detour, offset(states[1]), false));
    const auto until = review->until;
    CHECK(until <= deadline);
    REQUIRE(pause(*other.detour, offset(states[1]) + 100, false));
    CHECK(review->until == until);

    // Только подтверждённая смена узла открывает выезд за X.
    auto direct = base;
    direct.nodes.insert(direct.nodes.end(), path.begin() + 1, path.begin() + 3);
    direct.edges.insert(direct.edges.end(), wanted.edges.begin() + base.reached,
                        wanted.edges.begin() + base.reached + 2);
    const auto check = [&] { return FixedRouteGate{}.check(graph, fleet, held, direct).granted; };
    for (auto i : {2, 3}) {
        if (i == 3) restore(saved.at("after"));
        const auto& state = states.at(i);
        const auto& pose = state.at("pose");
        REQUIRE(graph.nodes[peer.nodes[peer.reached]].id == state.at("lastNodeId").get<std::string>());
        REQUIRE(state.at("driving").get<bool>());
        motion.fresh = true;
        motion.moving_order = DetourOrder{graph.version, state.at("orderUpdateId")};
        motion.confirmed_exit_edges = peer.edges.size() - peer.reached;
        motion.progress = planner.forecast.progress_at(graph, std::span(peer.edges).first(peer.reached + 1),
            peer.reached, {DetourTiming::now, pose.at("x"), pose.at("y"), pose.at("theta")}, 0.5);
        REQUIRE(motion.progress);
        motion.progress->confirmed_edges = motion.confirmed_exit_edges;
        timing.tick = Clock::time_point{} + std::chrono::milliseconds(offset(state));
        // В движении до подтверждения узла свободен только X. Останавливаться
        // посреди него нельзя. После n006 открывается весь выход через n055.
        const auto verify = [&] {
            const auto next = recalculate();
            CAPTURE(next.reason, next.released_nodes, next.free_nodes, i);
            REQUIRE_FALSE(next.detour);
            REQUIRE(next.granted);
            const auto clear = std::max(next.free_nodes, next.released_nodes) - base.nodes.size();
            const auto end = window.junction_end(std::span(base.nodes).last(1), path, clear, true,
                [&](auto pos) { return safe(path[pos]); });
            REQUIRE(end);
            CHECK(*end == (i == 3 ? 2 : 0));
            CHECK(check() == (i == 3));
        };
        verify();
        if (i == 2) {
            // Следующий State ещё не пришёл, координаты для прогноза уже устарели.
            motion.fresh = false;
            motion.progress.reset();
            timing.tick += std::chrono::milliseconds(DetourTiming::limits.max_sample_age + 1);
            verify();
        }
    }
}

TEST_CASE("Only a new reservation on the separate branch can postpone the turn", "[fork-review]") {
    using namespace std::chrono;
    // 0 → 1 → 2 → 5 или 0 → 1 → 3 → 4 → 5. Лидер выезжает из 6 к 4.
    Graph graph;
    graph.nodes.resize(7);
    graph.edges = {{"01",0,1,1}, {"12",1,2,1}, {"25",2,5,1}, {"13",1,3,1},
                   {"34",3,4,4}, {"45",4,5,1}, {"64",6,4,1}, {"26",2,6,1}};
    const GrantWindow window(graph, 1);
    const ProtectedRoute base{"A", "a", "map", 1, {0}, {}};
    const ProtectedRoute direct{"A", "a", "map", 1, {0,1,2,5}, {0,1,2}};
    const routing::Route via{{0,1,3,4,5}, {0,3,4,5}, 7};
    std::array held{base, ProtectedRoute{"B", "b", "map", 1, {2}, {}},
                    ProtectedRoute{"C", "c", "map", 1, {6,4}, {6}}};
    const std::array added{ForkReview::Growth{&held[2], 1, 3}};
    const auto t = Clock::time_point{};
    DetourWait wait{"b", "C", "c", 0, t + seconds(9), "", DetourOrder{1, 3}};
    wait.confirmed_exit = true;
    std::optional<ForkReview> review;
    const auto hold = [&](std::size_t count, Time waited) {
        return wait_at_fork(window, base, direct, via, count, held, added, t, waited, review,
            [&](const auto&) { return ForkReview::Peer{true, &wait}; }, [](auto n) { return n == 0; });
    };
    CHECK_FALSE(hold(1, 0)); // Общая часть без поворота.
    CHECK_FALSE(hold(3, 0)); // Конфликт уже внутри выдачи проверяет обычный допуск.
    held[2].version = 2;
    CHECK_FALSE(hold(2, 0));
    held[2].version = 1;
    held[2].nodes.back() = 5;
    CHECK_FALSE(hold(2, 0)); // Совпала только общая цель.
    held[2].nodes.back() = 4;
    CHECK_FALSE(hold(2, 3500)); // Ожидание уже съело весь выигрыш.
    REQUIRE_FALSE(review);
    REQUIRE(hold(2, 1000));
    // Объезд длиннее на 4 с. Вычитаем 1 с ожидания и запас 0,5 с.
    CHECK(review->until == t + milliseconds(2500));
    held[1].key = "next";
    CHECK_FALSE(hold(2, 1000));
}

TEST_CASE("A rolling extension preserves the wait at the fork", "[leader-extension][fork-review][decision-replay]") {
    using namespace std::chrono_literals;
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto map = json::parse(std::ifstream(dir / "v10_detour_fork.json")).at("map");
    const auto frames = json::parse(std::ifstream(dir / "v10_leader_extension.json"));
    const auto graph = read_map(map);
    TimedDetourPlanner planner(graph, map.at("speed").get<double>());
    routing::Router router(graph, map.at("speed").get<double>());
    const auto replay = [&](const json& f) { return replay_frame(graph, router, planner, f, false); };
    const auto& before = frames.at("before");
    const auto& confirmed = frames.at("confirmed");
    const auto& turn = frames.at("turn");
    const auto held = confirmed.at("held").get<std::vector<ProtectedRoute>>();
    const auto& main = held.at(0);
    const auto& ahead = held.at(1);
    const auto& leader = held.at(2);
    const auto old = before.at("held").at(2).get<ProtectedRoute>();
    auto prior = replay(before).wait;
    REQUIRE(prior);
    REQUIRE(prior->blocker_order == DetourOrder{10, 1});
    const auto limit = prior->until;
    const auto start = Clock::time_point{};

    // Реальные кадры малого стенда. Лидер продолжает выезд, n006 всё ещё занят.
    const auto fleet = confirmed.at("occupants").get<std::vector<TrafficOccupant>>();
    const auto path = confirmed.at("wanted").get<ProtectedRoute>();
    CHECK_FALSE(FixedRouteGate{}.check(graph, fleet, held, path).granted);
    CHECK(clear_after_exit(graph, fleet, held, path, leader));
    const auto bypass = replay(turn);
    REQUIRE(bypass.detour);
    REQUIRE(graph.nodes[bypass.detour->nodes[2]].id == "n004");
    const auto keep = [&](const DetourWait& wait, auto elapsed) {
        const auto wanted = turn.at("wanted").get<ProtectedRoute>();
        std::optional<ForkReview> review{{main.key, ahead.key, leader.key, main.reached, start + 6570ms}};
        const auto* peer = wait_at_fork(planner.grant_window, main, wanted, *bypass.detour, 2,
            held, {}, start + elapsed, elapsed.count(), review, [&](const auto&) { return ForkReview::Peer{true, &wait}; },
            [](auto) { return true; });
        CHECK(peer == &ahead);
        CHECK(review->until == start + 6570ms);
    };
    // Воспроизводим ту же команду, что выдал control. До её подтверждения
    // в резерве уже восемь узлов, а робот знает только про первые пять.
    using Result = ExitConfirmation::Result;
    namespace fm = fms::v1;
    fm::MoveProgress p;
    p.set_last_node_index(old.reached);
    p.set_last_node_id(graph.nodes[old.nodes[old.reached]].id);
    p.set_revision(1);
    p.set_confirmed_revision(1);
    p.set_released_nodes(old.nodes.size());
    p.set_total_nodes(10);
    fms::dispatch::v1::ExtendMissionRequest req;
    req.set_mission_id("lead");
    req.set_move_node_id("s0");
    req.set_revision(2);
    req.set_released_nodes(leader.nodes.size());
    const ExtensionCommand cmd(req, p);
    fm::RobotStatus state;
    state.set_robot_id(leader.robot);
    state.set_mission_id("lead");
    state.set_connection(fm::CONNECTION_STATE_ONLINE);
    state.set_operating_mode(fm::OPERATING_MODE_AUTOMATIC);
    state.mutable_safety()->set_emergency_stop(fm::EMERGENCY_STOP_NONE);
    state.set_last_node_id(p.last_node_id());
    state.set_driving(true);
    auto* seen = state.mutable_observed_order();
    seen->set_order_id("lead-s0");
    seen->set_node_sequence(2 * old.reached);
    seen->set_update_id(1);

    const auto follow = [&] { return ExitConfirmation::follow(start, *prior, 1, old, leader, cmd, 0, 1, 42); };
    const auto saved = follow();
    REQUIRE(saved);
    const auto check = [&](auto elapsed) {
        return saved->check(start + elapsed, ahead, 1, 42, leader, 1, p, &cmd, state);
    };
    SECTION("the confirmation is in transit") {
        // Пока ACK в пути, сосед остаётся на месте и сохраняет старую ревизию.
        const auto& pending = frames.at("pending");
        REQUIRE(clear_after_exit(graph, pending.at("occupants").get<std::vector<TrafficOccupant>>(),
            pending.at("held").get<std::vector<ProtectedRoute>>(), path, leader));
        for (auto elapsed : {203ms, 999ms}) {
            REQUIRE(saved->continue_wait(*prior, check(elapsed)) == Result::Pending);
            CHECK(prior->blocker_order == DetourOrder{10, 1});
            CHECK(prior->until == limit);
            keep(*prior, elapsed);
        }
        CHECK(saved->continue_wait(*prior, check(1s)) == Result::Expired);
        CHECK_FALSE(prior->blocker_order);
    }
    SECTION("both streams can confirm the extra nodes in either order") {
        const auto robot_first = GENERATE(true, false);
        p.set_revision(2);
        p.set_released_nodes(leader.nodes.size());
        if (robot_first) seen->set_update_id(2);
        else p.set_confirmed_revision(2);
        REQUIRE(saved->continue_wait(*prior, check(40ms)) == Result::Pending);
        seen->set_update_id(2);
        p.set_confirmed_revision(2);
        REQUIRE(saved->continue_wait(*prior, check(59ms)) == Result::Confirmed);
        REQUIRE(prior->until == limit);
        // Передаём реальному планировщику обновлённое ожидание, как в MissionRunner.
        auto next = confirmed;
        next["prior_wait"] = replay::wait_record(&*prior, start + 59ms);
        auto result = replay(next);
        REQUIRE(result.wait);
        CHECK_FALSE(result.detour);
        CHECK(result.wait->blocker_order == DetourOrder{10, 2});
        result.wait->until += 59ms; // replay_frame отсчитывает остаток от нуля.
        CHECK(result.wait->until == limit);
        keep(*result.wait, 59ms);
    }
    SECTION("a shorter budget wins") {
        prior->until = start + 120ms;
        const auto short_wait = follow();
        REQUIRE(short_wait);
        CHECK(short_wait->until == prior->until);
        CHECK_FALSE(ExitConfirmation::follow(prior->until, *prior, 1, old, leader, cmd, 0, 1, 42));
    }
    SECTION("no handoff on a different exit, a pause, or a stale report") {
        auto changed = leader;
        changed.edges[old.reached] = 0;
        CHECK_FALSE(ExitConfirmation::follow(start, *prior, 1, old, changed, cmd, 0, 1, 42));
        auto replace = req;
        replace.mutable_replace_tail()->set_from_index(old.nodes.size() - 1);
        for (auto i = old.nodes.size(); i < leader.nodes.size(); ++i) {
            replace.mutable_replace_tail()->add_nodes();
            replace.mutable_replace_tail()->add_edges();
        }
        auto stopped = p;
        stopped.set_waiting_for_release(true);
        stopped.set_last_node_index(old.nodes.size() - 1);
        CHECK_FALSE(ExitConfirmation::follow(start, *prior, 1, old, leader,
                                            ExtensionCommand(replace, stopped), 0, 1, 42));
        CHECK(saved->check(start, ahead, 1, 42, leader, 2, p, &cmd, state) == Result::Replan);
        CHECK(saved->check(start, ahead, 1, 43, leader, 1, p, &cmd, state) == Result::Replan);
        auto other = *prior;
        other.blocker_key = "lead/1/s0";
        CHECK(saved->continue_wait(other, Result::Confirmed) == Result::Replan);
        CHECK(other.blocker_order == prior->blocker_order);
        state.set_paused(true);
        CHECK(check(50ms) == Result::Replan);
        state.set_paused(false);
        state.set_driving(false);
        CHECK(check(50ms) == Result::Replan);
        state.set_driving(true);
        seen->set_update_id(3);
        CHECK(check(50ms) == Result::Replan);
        CHECK(saved->continue_wait(*prior, check(50ms)) == Result::Replan);
        CHECK_FALSE(prior->blocker_order);
    }
}

TEST_CASE("Rank the opposing queue up to its checked exit on v10", "[group-base][decision-replay]") {
    // Два снимка из control.log и MQTT. В первом №1 конкурирует с №7,
    // №8 и №9 ещё подъезжают. Во втором №4 и №2 стоят у встречных входов.
    const auto sample = GENERATE(0, 1);
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto map = json::parse(std::ifstream(dir / "v10_detour_fork.json")).at("map");
    const auto frame = json::parse(std::ifstream(dir / "v10_group_base.json")).at(sample);
    const auto graph = read_map(map);
    const GrantWindow window(graph, map.at("speed").get<double>());
    routing::Router router(graph, map.at("speed").get<double>());
    const auto held = frame.at("held").get<std::vector<ProtectedRoute>>();
    auto fleet = frame.at("occupants").get<std::vector<TrafficOccupant>>();
    const auto claims = frame.at("claims").get<std::vector<std::vector<std::string>>>();
    const auto& group = frame.at("members");
    REQUIRE(group.size() == (sample ? 2 : 4));
    const std::size_t older = sample ? 1 : 0;
    const auto exit = sample ? "n050" : "n044";
    const auto node = graph.node_index.at(exit);
    CAPTURE(sample, exit);

    // Кроме двух встречных учитываем занятость всех шести роботов и их horizon.
    TrafficPassages passages;
    std::vector<std::uint32_t> parked;
    for (std::size_t i = 0; i < held.size(); ++i) {
        const auto& base = held[i];
        if (base.terminal_parking) parked.push_back(base.nodes.back());
        for (auto v : std::span(base.nodes).subspan(base.reached))
            passages.add(base.map, graph.nodes[v].id, base.robot, TrafficPassages::Part::Retained);
        for (const auto& id : std::span(claims[i]).subspan(1))
            passages.add(base.map, id, base.robot, TrafficPassages::Part::UnreleasedTail);
    }
    std::vector<ProtectedRoute> routes;
    for (const auto& m : group) routes.push_back(m.at("route").get<ProtectedRoute>());
    const auto index = [&](std::size_t i) { return group.at(i).at("index").get<std::size_t>(); };
    const auto start = [&](std::size_t i) { return held.at(index(i)).edges.size(); };
    const auto prefix = [&](auto i, auto count) {
        auto path = routes[i];
        path.edges.resize(start(i) + count);
        path.nodes.resize(path.edges.size() + 1);
        return path;
    };
    const FixedRouteGate gate;
    const auto can_stop = [&](std::size_t i, std::size_t end) {
        const auto path = prefix(i, end);
        const auto at = path.nodes.back();
        if (!passages.can_wait(graph.map_id, graph.nodes[at].id, path.robot) ||
            !gate.check(graph, fleet, held, path).granted) return false;
        std::vector<ParkingContinuation> exits;
        for (std::size_t j = 0; j < held.size(); ++j)
            if (held[j].robot != path.robot && claims[j].size() > 1)
                exits.push_back({held[j].nodes.back(), graph.node_index.at(claims[j].back())});
        return !parking_blocks_exit(router, at, parked, exits);
    };
    const auto choose = [&] {
        std::vector<StoppedPassage> stopped;
        std::vector<PassageTiming> timing;
        for (std::size_t i = 0; i < group.size(); ++i) {
            const auto& m = group[i];
            const auto& path = claims.at(index(i));
            const auto nodes = std::span(routes[i].nodes).subspan(start(i));
            const auto edges = std::span(routes[i].edges).subspan(start(i));
            GrantWindow::PassageEdges mask;
            auto common = nodes.size();
            for (std::size_t j = 0; j < group.size(); ++j) {
                if (i == j) continue;
                mask |= opposing_passage_edges(path, claims.at(index(j)));
                const auto peer = std::span(routes[j].nodes).subspan(start(j));
                const auto first = std::ranges::find_first_of(nodes, peer);
                common = std::min(common, static_cast<std::size_t>(first - nodes.begin()));
            }
            REQUIRE(common < edges.size());
            const GrantRank rank{m.at("rank").get<unsigned>(), m.at("wait_ms").get<unsigned>()};
            const bool terminal = nodes.size() == path.size();
            stopped.push_back({nodes, rank, mask, m.at("ready").get<bool>(), false, edges, common, terminal});
            timing.push_back({m.at("approach_ms").get<Time>() + window.remaining_time(edges.first(common), {0, 1}),
                window.remaining_time(edges.subspan(common), {0, 1}), rank, terminal && can_stop(i, edges.size())});
        }
        return plan_opposing_passage(window, timing, stopped, can_stop);
    };

    SECTION("the waiting robot clears the whole lane and leaves its tail unreleased") {
        REQUIRE(group[older].at("previous_edges") == 0);
        REQUIRE(group[1 - older].at("previous_edges") == 8);
        REQUIRE(can_stop(older, 8));
        const auto pick = choose();
        REQUIRE(pick);
        REQUIRE(pick->member == older);
        CHECK(pick->edges == 8);
        CHECK(pick->shared.to_ulong() == 0b1111110);
        const auto grant = prefix(older, pick->edges);
        CHECK(grant.nodes.back() == node);
        CHECK(claims[index(older)].size() - 1 - pick->edges == (sample ? 3 : 5));
        // Повторная проверка перед отправкой оставляет ту же границу.
        const auto& base = held.at(index(older));
        const auto issued = std::span(base.nodes).subspan(base.reached);
        const auto tail = std::span(grant.nodes).subspan(base.edges.size());
        CHECK(window.junction_end(issued, tail, pick->edges, false,
            [&](auto at) { return at == pick->edges; }, pick->shared) == pick->edges);
        // После выдачи встречный по-прежнему закрыт до подтверждения выезда.
        auto updated = held;
        updated.at(index(older)) = grant;
        CHECK_FALSE(gate.check(graph, fleet, updated, routes[1 - older]).granted);
    }
    SECTION("a parked robot blocks the exit, never split the oncoming lane") {
        fleet.push_back({"parked", graph.map_id, exit, true, false, 0.55});
        REQUIRE_FALSE(can_stop(older, 8));
        const auto pick = choose();
        REQUIRE(pick);
        CHECK(pick->member == 1 - older);
        CHECK(pick->edges == 8);
    }
}

TEST_CASE("A forward extension changes the cost of a detour beyond the first junction",
          "[exit-before-detour][decision-replay]") {
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto map = json::parse(std::ifstream(dir / "v10_detour_fork.json")).at("map");
    const auto frame = json::parse(std::ifstream(dir / "v10_exit_before_detour.json"));
    const auto& a = frame.at("turn");
    const auto& b = frame.at("exit");
    REQUIRE(a.at("at_ms") == b.at("at_ms"));
    REQUIRE(a.at("held") == b.at("held"));
    REQUIRE(a.at("occupants") == b.at("occupants"));
    const auto graph = read_map(map);
    TimedDetourPlanner planner(graph, map.at("speed").get<double>());
    routing::Router router(graph, map.at("speed").get<double>());
    const auto& window = planner.grant_window;
    auto held = a.at("held").get<std::vector<ProtectedRoute>>();
    const auto fleet = a.at("occupants").get<std::vector<TrafficOccupant>>();
    const auto direct = a.at("wanted").get<ProtectedRoute>();
    auto exit = b.at("wanted").get<ProtectedRoute>();
    // Две строки одного прохода control, включая исходные решения и границы base.
    const auto turn = replay_frame(graph, router, planner, a);
    REQUIRE(turn.detour);
    REQUIRE(turn.bypassed_node);
    const auto at = *turn.bypassed_node;
    REQUIRE(graph.nodes.at(direct.nodes.at(at)).id == "n048");
    const auto& via = *turn.detour;
    const auto grant = a.at("window_edges").get<std::size_t>();
    REQUIRE(graph.nodes.at(via.nodes.at(grant)).id == "n046");
    REQUIRE(replay_frame(graph, router, planner, b).granted);
    REQUIRE(exit.reached + b.at("window_edges").get<std::size_t>() == exit.edges.size());
    const auto review = [&] {
        return recheck_after_extension(router, direct, at, via, grant, exit);
    };
    REQUIRE(review());

    SECTION("same decision regardless of the order of the two bids") {
        const auto reverse = GENERATE(false, true);
        const auto accepted = GENERATE(false, true);
        std::vector bids{
            junction_bid(window, graph.map_id,
                {std::span(via.nodes).first(grant + 1), std::span(via.edges).first(grant), 0},
                {a.at("rank"), a.at("wait_ms")}, true),
            junction_bid(window, graph.map_id,
                {std::span(exit.nodes).subspan(exit.reached), std::span(exit.edges).subspan(exit.reached), 0},
                {b.at("rank"), b.at("wait_ms")}, true)};
        REQUIRE(junction_order(bids).front() == 0);
        if (reverse) std::ranges::reverse(bids);
        const std::size_t leader = reverse ? 0 : 1;
        std::optional<std::size_t> after;
        const auto order = junction_order(bids, {}, [&](std::size_t i) -> std::optional<std::size_t> {
            if (i == leader || !review()) return {};
            return after = leader;
        });
        REQUIRE(after == leader);
        REQUIRE(order == std::vector<std::size_t>{leader, 1 - leader});

        // Пока продление не прошло допуск, его нельзя подставлять в резервы.
        const FixedRouteGate gate;
        const auto leader_base = std::ranges::find(held, exit.robot, &ProtectedRoute::robot);
        REQUIRE(leader_base != held.end());
        auto& owner = *leader_base;
        REQUIRE(owner.reached == owner.edges.size());
        REQUIRE(gate.check(graph, fleet, held, exit).granted);
        if (accepted) {
            owner = exit;
            owner.terminal_parking = true;
        }
        // Воспроизводим следующий расчёт без нового State и без снятия старых резервов.
        TrafficPassages claims;
        const auto paths = frame.at("claims").get<std::vector<std::vector<std::string>>>();
        REQUIRE(paths.size() == held.size());
        for (std::size_t i = 0; i < held.size(); ++i)
            claims.add_active_step(graph.map_id, held[i].robot, std::span(paths).subspan(i, 1),
                {0, 0, held[i].nodes.size() - held[i].reached, true});
        const auto can_wait = [&](auto n) { return claims.can_wait(graph.map_id, graph.nodes[n].id, direct.robot); };
        REQUIRE(can_wait(direct.nodes[direct.reached]));
        // Как в MissionRunner, включаем проверку выхода за перекрёстком.
        // Наблюдения соседей остаются прежними, меняется только резерв.
        auto updated = a;
        updated["held"] = held;
        for (auto node : direct.nodes) updated["can_wait"][std::to_string(node)] = can_wait(node);
        const auto next = replay_frame(graph, router, planner, updated, false);
        if (!accepted) {
            REQUIRE(next.detour);
            CHECK(next.detour->edges == via.edges);
            return;
        }
        REQUIRE(next.granted);
        CHECK_FALSE(next.detour);
        REQUIRE(next.released_nodes == at);
        CHECK(graph.nodes[direct.nodes[at - 1]].id == "n083");
        REQUIRE(can_wait(direct.nodes[at - 1]));
        // Даже после такого подъезда первому надо выехать с общей цели.
        std::map<std::string, ProtectedRoute> bases;
        std::vector<ParkingContinuation> exits;
        std::vector<std::uint32_t> goals;
        for (const auto& id : frame.at("remaining_goals"))
            goals.push_back(graph.node_index.at(id.get<std::string>()));
        for (std::size_t i = 0; i < held.size(); ++i) {
            const auto& base = held[i];
            bases.emplace(base.robot, base);
            const auto goal = graph.node_index.at(paths[i].back());
            if (base.robot != exit.robot && base.nodes.back() != goal)
                exits.push_back({base.nodes.back(), goal, false, base.robot});
        }
        for (auto node : {direct.nodes.front(), direct.nodes[at - 1]}) {
            CAPTURE(node);
            CHECK(work_point::departure_with_traffic(graph, router, window, exit.nodes.back(), exit.robot,
                {fleet, bases, goals, exits}, ProjectedStop{direct.robot, node}));
        }
        auto approach = direct;
        approach.nodes.resize(at);
        approach.edges.resize(at - 1);
        CHECK(gate.check(graph, fleet, held, approach).granted);
        // Ни занятый n048, ни общая цель n060 не стали свободными.
        approach.nodes.push_back(direct.nodes[at]);
        approach.edges.push_back(direct.edges[at - 1]);
        CHECK_FALSE(gate.check(graph, fleet, held, approach).granted);
        CHECK_FALSE(gate.check(graph, fleet, held, direct).granted);
    }

    SECTION("a horizon, a different map or the common approach alone changes nothing") {
        CHECK_FALSE(recheck_after_extension(router, direct, at, via, 1, exit));
        ++exit.version;
        CHECK_FALSE(review());
        --exit.version;
        exit.nodes.resize(exit.reached + 1);
        exit.edges.resize(exit.reached);
        CHECK_FALSE(review());
    }
}

TEST_CASE("Only an inexpensive forward departure changes the detour decision", "[exit-before-detour]") {
    // Другая карта. Оба пути выходят к M, затем ведут к разным целям.
    Graph graph;
    graph.nodes = {{"A"}, {"B"}, {"X"}, {"M"}, {"G"}, {"D"}};
    graph.edges = {{"AB",0,1,1}, {"BX",1,2,1}, {"XM",2,3,1}, {"MG",3,4,1},
                   {"AD",0,5,4}, {"DM",5,3,5}, {"BA",1,0,1}};
    const ProtectedRoute direct{"back", "a", "site", 8, {0,1,2,3,4}, {0,1,2,3}};
    const routing::Route via{{0,5,3,4}, {4,5,3}};
    const ProtectedRoute ahead{"front", "b", "site", 8, {1,2,3}, {1,2}};
    const routing::Router router(graph, 1.0);
    CHECK(recheck_after_extension(router, direct, 1, via, 1, ahead));
    // До M пока только horizon, либо сосед едет в другую сторону.
    CHECK_FALSE(recheck_after_extension(router, direct, 1, via, 1, {"front", "b", "site", 8, {1,2}, {1}}));
    CHECK_FALSE(recheck_after_extension(router, direct, 1, via, 1, {"front", "b", "site", 8, {1,0}, {6}}));
    // Цена ребра из карты делает выигрыш меньше времени выезда с запасом.
    graph.edges[0].cost = 5;
    CHECK_FALSE(recheck_after_extension(routing::Router(graph, 1.0), direct, 1, via, 1, ahead));
}

TEST_CASE("A detour review leaves contested crossings in their own queue", "[exit-before-detour]") {
    // Два независимых объезда зависят от одной выдачи. У третьего есть конкурент.
    std::vector<JunctionBid> bids{
        {"map", {{1, 200}}, 900, {1,0}, true}, {"map", {{2, 200}}, 900, {1,0}, true},
        {"map", {{3, 200}}, 900, {1,0}, true}, {"map", {{2, 300}}, 900, {1,0}, true},
        {"map", {{4, 200}}, 900, {1,0}, true}};
    auto expected = junction_order(bids);
    std::erase(expected, 0);
    std::erase(expected, 2);
    expected.insert(expected.end(), {0, 2});
    const auto order = junction_order(bids, {}, [](auto i) -> std::optional<std::size_t> {
        CHECK(i != 1);
        CHECK(i != 3);
        if (i == 4) return {};
        return 4;
    });
    CHECK(order == expected);
}

TEST_CASE("A shorter estimate must not reset an expensive reversal to ten seconds",
          "[reverse-deadline][decision-replay]") {
    using namespace std::chrono_literals;
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto map = json::parse(std::ifstream(dir / "v10_detour_fork.json")).at("map");
    const auto data = json::parse(std::ifstream(dir / "v10_reverse_deadline.json"));
    const auto graph = read_map(map);
    const auto speed = map.at("speed").get<double>();
    TimedDetourPlanner planner(graph, speed);
    routing::Router router(graph, speed);

    // Передаём решение нового кода со сдвигом времени между реальными кадрами.
    // Старый prior_wait уже содержит ошибочно сокращённый срок.
    std::optional<DetourWait> wait;
    Time last = 0;
    const auto step = [&](json frame) {
        const auto now = frame.at("at_ms").get<Time>();
        REQUIRE(now >= last);
        frame["prior_wait"] = replay::wait_record(wait ? &*wait : nullptr,
            Clock::time_point{} + std::chrono::milliseconds(now - last));
        auto result = replay_frame(graph, router, planner, frame, false);
        wait = result.wait;
        last = now;
        return result;
    };
    const auto hold = [&](const json& frame) {
        CAPTURE(frame.at("line"), frame.at("at_ms"));
        const auto result = step(frame);
        REQUIRE_FALSE(result.granted);
        REQUIRE_FALSE(result.detour);
        REQUIRE(wait);
        REQUIRE(wait->blocker == "amr-03");
    };
    const auto& turn = data.at("turn");
    const auto stop = std::to_string(graph.node_index.at("n048"));
    SECTION("same exit, shorter forecast, no new time") {
        hold(turn.at(0));
        CHECK(wait->until == Clock::time_point{} + 20125ms);
        hold(turn.at(1));
        CHECK(wait->until == Clock::time_point{} + 17496ms);
        hold(turn.at(2));
        hold(turn.at(3));

        // Через 90 мс в журнале выдали разворот. Нового State ещё не было.
        auto tick = turn.at(3);
        tick["at_ms"] = data.at("turnTime");
        hold(tick);
        CHECK(wait->until == Clock::time_point{} + 7494ms);

        SECTION("the original deadline is final") {
            tick["at_ms"] = last + 7494;
            tick["can_wait"][stop] = true;
            REQUIRE(step(tick).detour);
            CHECK_FALSE(wait);
        }
        SECTION("number 2 stays put until number 10 leaves") {
            // Сохраняем прежнюю base №2. Для №10 берём реальный снимок после выезда.
            const auto& arrival = data.at("arrival");
            tick["at_ms"] = arrival.at("at_ms");
            for (auto& base : tick["held"])
                if (base.at("robot") == wait->blocker) base = arrival.at("base");
            for (auto& robot : tick["occupants"])
                if (robot.at("robot") == wait->blocker) robot = arrival.at("robot");
            tick["observations"].clear();
            const auto open = step(tick);
            REQUIRE(open.granted);
            CHECK_FALSE(open.detour);
            CHECK_FALSE(wait);
        }
    }
    SECTION("a different revision cannot inherit the long wait") {
        hold(turn.at(0));
        auto changed = turn.at(1);
        changed["observations"]["amr-03"]["moving_order"]["revision"] = 99;
        hold(changed);
        CHECK(wait->until == Clock::time_point{} + 10s);
    }
    SECTION("the robot stops without confirming arrival") {
        hold(turn.at(0));
        hold(turn.at(1));
        auto stopped = turn.at(2);
        stopped["observations"]["amr-03"] = {{"fresh", false}, {"progress", nullptr}};
        stopped["can_wait"][stop] = true;
        REQUIRE(step(stopped).detour);
        CHECK_FALSE(wait);
    }
    SECTION("a ready opponent can make the bypass preferable") {
        hold(turn.at(0));
        auto queued = turn.at(1);
        queued["ready_opposing"][0]["queued"] = true;
        queued["ready_opposing"].push_back({{"path", data.at("bypass")}, {"queued", false}});
        queued["can_wait"][stop] = true;
        REQUIRE(step(queued).detour);
        CHECK_FALSE(wait);
    }
    SECTION("the repeat run waits for both arrival and release") {
        const auto& frames = data.at("direct");
        for (std::size_t i = 0; i + 1 < frames.size(); ++i) hold(frames.at(i));
        REQUIRE(wait->review);
        CHECK(wait->review->awaiting_arrival);
        const auto open = step(frames.back());
        REQUIRE(open.granted);
        CHECK_FALSE(open.detour);
        CHECK_FALSE(wait);
    }
}

TEST_CASE("A return along the last base edge needs a reason", "[stable-turn][decision-replay]") {
    using namespace std::chrono_literals;
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto map = json::parse(std::ifstream(dir / "v10_detour_fork.json")).at("map");
    const auto data = json::parse(std::ifstream(dir / "v10_stable_turn.json"));
    const auto index = GENERATE(0, 1, 2);
    auto f = data.at("turns").at(index);
    CAPTURE(f.at("mission"), f.at("line"));
    auto graph = read_map(map);
    const auto speed = map.at("speed").get<double>();
    const auto wanted = f.at("wanted").get<ProtectedRoute>();
    const auto path = std::span(wanted.nodes).subspan(wanted.reached);
    const auto back = f.at("previous").get<std::vector<std::uint32_t>>();
    REQUIRE(back.at(1) == wanted.nodes.at(wanted.reached - 1));
    const auto plan = [&] {
        routing::Router router(graph, speed);
        TimedDetourPlanner planner(graph, speed);
        return replay_frame(graph, router, planner, f, false);
    };
    const auto expect_return = [&] {
        const auto choice = plan();
        REQUIRE(choice.detour);
        CHECK(choice.detour->nodes == back);
        CHECK_FALSE(choice.wait);
    };

    // Если только обратный путь обходит готовую встречную заявку, он полезен.
    SECTION("ready opposing traffic on the original path only") {
        f["ready_opposing"] = {{{"path", std::vector(path.begin(), path.end())}, {"queued", true}},
                               {{"path", back}, {"queued", false}}};
        expect_return();
        return;
    }
    SECTION("compare the available routes") {
        const auto choice = plan();
        REQUIRE_FALSE(choice.detour);
        if (index == 2) {
            // n030. Выигрыш 1,64 с меньше цены первого обратного ребра.
            REQUIRE(choice.granted);
            CHECK_FALSE(choice.wait);
            CHECK(choice.released_nodes == wanted.nodes.size());
            // При существенной экономии возврат по тому же ребру допустим.
            graph.edges.at(wanted.edges.at(wanted.reached)).cost += 12.0;
            expect_return();
            return;
        }

        // n004 и n086. Позиция уже устарела, но робот подтвердил выезд.
        REQUIRE_FALSE(choice.granted);
        REQUIRE(choice.wait);
        const auto& wait = *choice.wait;
        const auto deadline = wait.until;
        CHECK(deadline > Clock::time_point{} + 10s);
        CHECK(deadline <= Clock::time_point{} + 30s);
        auto& state = f.at("observations").at(wait.blocker);
        REQUIRE_FALSE(state.at("fresh").get<bool>());
        CHECK(wait.blocker_order == state.at("moving_order").get<DetourOrder>());
        SECTION("same State spends the original budget") {
            f["prior_wait"] = replay::wait_record(&wait, Clock::time_point{} + 100ms);
            const auto retry = plan();
            REQUIRE(retry.wait);
            CHECK(retry.wait->until == deadline - 100ms);
            CHECK_FALSE(retry.granted);
        }
        SECTION("expiry cannot grant a blocked road") {
            f["prior_wait"] = replay::wait_record(&wait, deadline);
            expect_return();
        }
        SECTION("stationary robot") {
            state.erase("moving_order");
            expect_return();
        }
        SECTION("permission ends at the contested node") {
            auto& count = state.at("confirmed_exit_edges");
            count = count.get<std::size_t>() - 1;
            expect_return();
        }
        if (index == 0) {
            SECTION("the leader advances and then actually clears the passage") {
                // Удерживаем №4 у n004. Меняем только данные №8 из последующих кадров.
                const auto advance = [&](const json& sample, const DetourWait& prior, Time from) {
                    const auto elapsed = std::chrono::milliseconds(sample.at("at_ms").get<Time>() - from);
                    f["prior_wait"] = replay::wait_record(&prior, Clock::time_point{} + elapsed);
                    for (auto& base : f["held"])
                        if (base.at("robot") == wait.blocker) base = sample.at("base");
                    for (auto& robot : f["occupants"])
                        if (robot.at("robot") == wait.blocker) robot = sample.at("robot");
                    state = sample.value("observation", json::object());
                    return plan();
                };
                const auto& progress = data.at("progress");
                const auto next = advance(progress, wait, f.at("at_ms").get<Time>());
                REQUIRE(next.wait);
                CHECK_FALSE(next.granted);
                CHECK(next.wait->until == deadline - 210ms);
                const auto open = advance(data.at("clear"), *next.wait, progress.at("at_ms").get<Time>());
                CHECK(open.granted);
                CHECK_FALSE(open.detour);
                CHECK_FALSE(open.wait);
            }
        }
    }
}

TEST_CASE("A detour must pay for delaying the opposing queue", "[group-detour][decision-replay]") {
    using namespace std::chrono_literals;
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto map = json::parse(std::ifstream(dir / "v10_detour_fork.json")).at("map");
    const auto data = json::parse(std::ifstream(dir / "v10_group_detour.json"));
    const auto& f = data.at("frame");
    const auto graph = read_map(map);
    const auto speed = map.at("speed").get<double>();
    TimedDetourPlanner planner(graph, speed);
    routing::Router router(graph, speed);
    // Воспроизводим выбор маршрута до сравнения всей группы.
    const auto choice = replay_frame(graph, router, planner, f, false);
    REQUIRE(choice.detour);
    const auto request = [](const json& row) {
        return ReadyPassage{row.at("wanted").get<ProtectedRoute>(),
            {row.at("rank").get<std::uint64_t>(), row.at("wait_ms").get<std::uint64_t>()}};
    };
    auto self = request(f);
    std::vector<ReadyPassage> peers;
    for (const auto& peer : data.at("peers")) peers.push_back(request(peer));
    auto bases = f.at("held").get<std::vector<ProtectedRoute>>();
    auto& leader = bases.at(2);
    REQUIRE(leader.robot == "amr-03");
    const auto& state = f.at("observations").at(leader.robot);
    DetourObservation motion{true, {}, state.at("moving_order").get<DetourOrder>(),
                             state.at("confirmed_exit_edges").get<std::size_t>()};
    const auto now = Clock::time_point{};
    auto via = *choice.detour;
    TrafficPassages claims;
    // Учитываем подходы всех шести роботов. Позицию выхода выбирает алгоритм.
    for (const auto& row : data.at("approaches"))
        for (auto node : row.at("nodes").get<std::vector<std::uint32_t>>())
            claims.add(graph.map_id, graph.nodes.at(node).id, row.at("robot").get_ref<const std::string&>(),
                       TrafficPassages::Part::UnreleasedTail);
    const auto safe = [&](auto node) { return claims.can_wait(graph.map_id, graph.nodes[node].id, self.path.robot); };
    const auto choose = [&] {
        return group_detour(planner.grant_window, self, via, f.at("window_edges").get<std::size_t>(),
            leader, motion, peers, now, safe);
    };
    // №7 едет. №6 ещё не получила въезд. №5 ждёт на пути объезда.
    const auto turn = choose();
    REQUIRE(turn);
    CHECK(turn->until == now + 30s);
    CHECK(turn->leave == 7);
    CHECK(graph.nodes[turn->route.nodes.back()].id == "n055");
    CHECK(std::ranges::contains(turn->yielding, peers.front().path.key));
    REQUIRE(choice.bypassed_node);
    CHECK(self.path.nodes.at(*choice.bypassed_node) == leader.nodes.at(turn->leave - 1));
    CHECK(turn->direct.finish < turn->detour.finish);
    CHECK(turn->direct.finish < turn->peers_first.finish);
    CHECK_FALSE(turn->peer);
    CHECK(turn->first().key == self.path.key);
    CHECK(turn->direct.finish == 63'572); // Время рёбер округляется вверх до мс.
    CHECK(turn->detour.finish == 82'551);
    CHECK(turn->peers_first.finish == 66'719);
    CHECK(turn->direct.wait > turn->detour.wait);
    const auto path = std::span(turn->route.nodes);
    CHECK(planner.grant_window.junction_end(path.first(1), path, path.size() - 1, false,
        [&](auto i) { return i + 1 == path.size(); }, turn->shared) == path.size() - 1);
    auto inventory = f.at("occupants").get<std::vector<TrafficOccupant>>();
    const auto review = [&](auto elapsed) {
        return turn->review(graph, inventory, bases, motion, now + elapsed);
    };
    using Next = GroupTurn::Next;
    SECTION("a direct winner can also wait for a terminal leader exit") {
        // Лидер заканчивает поездку сразу за конфликтом. Первым выбран основной путь.
        leader.nodes.resize(turn->leave + 1);
        leader.edges.resize(turn->leave);
        leader.terminal_parking = true;
        motion.confirmed_exit_edges = turn->leave - leader.reached;
        const auto terminal = choose();
        REQUIRE(terminal);
        CHECK_FALSE(terminal->peer);
        CHECK(terminal->terminal_exit);
    }
    SECTION("only an accepted exit and a fresh reservation check allow the original base") {
        CHECK(review(0s) == Next::Hold);
        CHECK(review(13s) == Next::Hold); // Прогноз уже истёк, робот всё ещё в полосе.
        CHECK(leader.reached == 4);
        CHECK_FALSE(FixedRouteGate{}.check(graph, inventory, bases, turn->route).granted);
        // Новый State опережает обновление резервов. Освобождения по одной позе нет.
        auto& robot = inventory.at(2);
        REQUIRE(robot.robot == leader.robot);
        const auto& exit = graph.nodes[turn->exit_node];
        robot.node = exit.id;
        robot.pose->sequence = 2 * turn->leave;
        robot.pose->x = exit.x;
        robot.pose->y = exit.y;
        // На один такт старый резерв ещё расходится с новым индексом.
        motion.confirmed_exit_edges = 0;
        CHECK(review(14s) == Next::Hold);
        leader.reached = turn->leave;
        CHECK(review(15s) == Next::Grant);
        CHECK(bases.at(4).nodes.size() == 1); // Даже выбор пути не выдаёт команду.
        inventory.push_back({"parked", graph.map_id, "n055", true, false});
        CHECK(review(16s) == Next::Replan);
    }
    SECTION("pausing, replacing an order or losing coverage cancels the turn") {
        motion.moving_order.reset();
        CHECK(review(2s) == Next::Replan);
        CHECK_FALSE(choose());
        motion.moving_order = DetourOrder{leader.version, turn->revision};
        motion.confirmed_exit_edges = 2;
        CHECK(review(3s) == Next::Replan);
        CHECK_FALSE(choose());
        motion.confirmed_exit_edges = 4;
        leader.key += "/other";
        CHECK(review(4s) == Next::Replan);
    }
    SECTION("a late report or a new revision never restarts the budget") {
        motion.fresh = false;
        CHECK_FALSE(choose());
        ++motion.moving_order->revision;
        CHECK(review(29999ms) == Next::Hold);
        CHECK(review(30s) == Next::Replan);
    }
    SECTION("no speculative stop, no solo wait, no priority inversion") {
        CHECK_FALSE(group_detour(planner.grant_window, self, via, 7, leader, motion, peers,
                                 now, [](auto) { return false; }));
        ++peers.front().rank.score;
        CHECK_FALSE(choose());
        --peers.front().rank.score;
        std::ranges::reverse(peers);
        REQUIRE(choose());
        peers.pop_back();
        CHECK_FALSE(choose());
        peers.clear();
        CHECK_FALSE(choose());
    }
    SECTION("let the queue go first if the shorter approach wins on total delay") {
        auto other = graph;
        other.edges.at(peers.front().path.edges.at(peers.front().path.reached)).length = 0.1;
        GrantWindow window(other, speed);
        auto alternate = group_detour(window, self, via, 7, leader, motion, peers, now, safe);
        REQUIRE(alternate);
        REQUIRE(alternate->peer);
        CHECK(alternate->first().key == peers.front().path.key);
        CHECK(alternate->peers_first.wait < alternate->direct.wait);
    }
    SECTION("a new occupant, a new base or a changed map invalidates the plan") {
        inventory.push_back({"parked", graph.map_id, "n055", true, false});
        CHECK(review(1s) == Next::Replan);
        inventory.pop_back();
        auto& own = bases.at(4);
        ++own.version;
        CHECK(review(2s) == Next::Replan);
        --own.version;
        own.nodes.push_back(self.path.nodes[1]);
        own.edges.push_back(self.path.edges[0]);
        CHECK(review(3s) == Next::Replan);
    }
    SECTION("the smaller saving sets the deadline without changing the usual short wait") {
        auto other = graph;
        other.edges.at(via.edges[1]).length -= 7;
        GrantWindow window(other, speed);
        auto short_wait = group_detour(window, self, via, 7, leader, motion, peers, now, safe);
        REQUIRE(short_wait);
        CHECK(short_wait->until > now + 24s);
        CHECK(short_wait->until < now + 25s);
        ++leader.reached;
        CHECK_FALSE(choose());
    }
    SECTION("no long wait when going straight saves too little") {
        via.nodes = self.path.nodes;
        via.edges = self.path.edges;
        CHECK_FALSE(choose());
    }
}

TEST_CASE("A close opposing robot keeps its turn when the leader clears", "[group-turn][group-turn-close][group-detour][decision-replay]") {
    using namespace std::chrono_literals;
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto data = json::parse(std::ifstream(dir / "group_turn_exit.json"));
    const bool bypass = GENERATE(false, true);
    CAPTURE(bypass);
    // Два кадра WSL. Во втором есть отдельный выезд мимо занятого n031.
    auto map = data.at("map");
    if (bypass) map.at("edges").push_back(data.at("connector"));
    const auto graph = read_map(map);
    const GrantWindow window(graph, map.at("speed").get<double>());
    const auto request = [&](const char* id) { return ReadyPassage{data.at(id).get<ProtectedRoute>(), {1, 0}}; };
    const auto self = request("main");
    const auto peer = request(bypass ? "open" : "follow");
    const std::array peers{peer, request("queue")};
    const auto& d = data.at("via");
    const routing::Route via{d.at("nodes").get<std::vector<std::uint32_t>>(),
                             d.at("edges").get<std::vector<std::uint32_t>>()};
    auto held = data.at("held").get<std::vector<ProtectedRoute>>();
    auto fleet = data.at("occupants").get<std::vector<TrafficOccupant>>();
    auto& leader = held.back();
    const auto& obs = data.at("observation");
    DetourObservation motion{true, {}, obs.at("moving_order").get<DetourOrder>(),
                             obs.at("confirmed_exit_edges").get<std::size_t>()};
    const auto now = Clock::time_point{};
    auto turn = group_detour(window, self, via, data.at("grant").get<std::size_t>(),
        leader, motion, peers, now, [&](auto node) { return graph.nodes.at(node).id == "n055"; });
    REQUIRE(turn);
    REQUIRE(turn->peer);
    CHECK(turn->first().key == peer.path.key);
    CHECK(graph.nodes[turn->exit_node].id == (bypass ? "n031" : "n078"));
    // При обратном порядке подачи выдаём тому же роботу.
    const std::array reversed{peers.back(), peers.front()};
    const auto other = group_detour(window, self, via, data.at("grant").get<std::size_t>(),
        leader, motion, reversed, now, [&](auto node) { return graph.nodes.at(node).id == "n055"; });
    REQUIRE(other);
    CHECK(other->first().key == peer.path.key);
    using Next = GroupTurn::Next;
    CHECK(turn->review(graph, fleet, held, motion, now) == Next::Hold);
    // №7 приехала в n031. Раньше в этом месте терялось решение пропустить №6.
    leader.reached = data.at("reached").get<std::size_t>();
    motion.confirmed_exit_edges = 1;
    fleet.back() = data.at("lead_at_exit").get<TrafficOccupant>();
    REQUIRE(turn->review(graph, fleet, held, motion, now + 13s) == (bypass ? Next::Grant : Next::Hold));
    const auto deadline = turn->until;
    std::vector<std::string> issued;
    bool accept = false;
    // Как в control, успешная постановка команды сразу устанавливает резерв.
    const auto submit = [&](const ProtectedRoute& grant, const GrantWindow::PassageEdges& shared) {
        CHECK(grant.key == peer.path.key);
        CHECK(grant.nodes == peer.path.nodes);
        CHECK(shared[1]);
        // Повторная проверка в queue_extension не должна обрезать разрешение до въезда.
        const auto tail = std::span(grant.nodes).subspan(grant.reached);
        CHECK(window.junction_end(tail.first(1), tail, tail.size() - 1, true,
            [&](auto i) { return i + 1 == tail.size(); }, shared) == tail.size() - 1);
        CHECK(FixedRouteGate{}.check(graph, fleet, held, grant).granted);
        if (!accept) return false;
        held[1] = grant;
        issued.push_back(grant.key);
        return true;
    };
    std::map<std::string, ProtectedRoute> before_close;
    const auto advance = [&](auto at) { return turn->advance(graph, fleet, held, motion, at, submit); };
    if (!bypass) {
        // У №6 свой выход. До ухода №7 он закрыт даже после освобождения пути №11.
        accept = true;
        CHECK(advance(now + 13s) == Next::Hold);
        CHECK(issued.empty());
        motion = {};
        motion.arrival = DetourObservation::Arrival{1, {graph.version, turn->revision}};
        CHECK(advance(now + 20s) == Next::Hold);
        for (const auto& base : held) before_close.emplace(base.robot, base);
        CHECK(issued.empty());
        held.pop_back();
        CHECK(turn->review(graph, fleet, held, motion, now + 20s) == Next::Replan);
        // Фактическая остановка лидера подтверждена отдельно от закрытия резерва.
        fleet.back() = {turn->leader, graph.map_id, "n078", true, false, 0.55};
        accept = false;
    }
    SECTION("failed enqueue does not consume the turn or reset the deadline") {
        CHECK(advance(now + 21s) == Next::Hold);
        CHECK(issued.empty());
        CHECK(turn->until == deadline);
        accept = true;
        CHECK(advance(now + 22s) == Next::Grant);
        CHECK(advance(now + 23s) == Next::Replan);
        REQUIRE(issued == std::vector{peer.path.key});
        CHECK_FALSE(FixedRouteGate{}.check(graph, fleet, held, turn->route).granted);
    }
    SECTION("a different attempt cannot take the old turn") {
        held[1].key += "/changed";
        accept = true;
        CHECK(advance(now + 21s) == Next::Replan);
        CHECK(issued.empty());
    }
    SECTION("a new base supersedes the saved approach") {
        held[1].nodes.push_back(peer.path.nodes.at(1));
        held[1].edges.push_back(peer.path.edges.at(0));
        accept = true;
        CHECK(advance(now + 21s) == Next::Replan);
        CHECK(issued.empty());
    }
    SECTION("no grant on timeout or a newly blocked exit") {
        CHECK(turn->review(graph, fleet, held, motion, deadline) == Next::Replan);
        fleet.push_back({"parked", graph.map_id, "n068", true, false, 0.55});
        accept = true;
        CHECK(advance(now + 21s) == Next::Replan);
        CHECK(issued.empty());
    }
    if (!bypass) {
        SECTION("the traffic loop keeps the selected peer through journal close") {
            // Реальный порядок WSL. Финал №7 пришёл, её последнее ребро ещё занято.
            turn->epoch = 8;
            std::map<std::string, GroupTurn> turns{{"main", *turn}};
            auto& saved = turns.at("main");
            std::map<std::string, int> jobs{{"lead", 1}};
            std::map<std::string, fms::v1::MissionStatus> reports;
            auto& report = reports["lead"];
            report.set_mission_id("lead");
            report.set_robot_id(saved.leader);
            report.set_state(fms::v1::MISSION_STATE_COMPLETED);
            auto* last = report.add_steps();
            last->set_node_id("s0");
            last->set_state(fms::v1::STEP_STATE_COMPLETED);
            last->mutable_move()->set_last_node_id("n078");
            bool ready = true;
            unsigned attempt = 0;
            std::string offline;
            GroupTurnPause::Orders orders;
            const auto pause = [&](auto at) {
                return GroupTurnPause{reports, before_close, 8, at}.hold(turns, orders, ready, jobs,
                    [&](const auto&) { return attempt; }, [&](const auto& robot) { return robot != offline; });
            };
            const std::set<std::string> waiting{self.path.key, peer.path.key};
            accept = true;
            SECTION("both entries wait, then only the winner gets the common passage") {
                CHECK(pause(now + 21s) == waiting);
                REQUIRE(saved.active);
                // В резерве, восстановленном из журнала, маркера парковки уже нет.
                before_close.at(saved.leader).terminal_parking = false;
                CHECK(pause(now + 22s) == waiting);
                CHECK(saved.until == deadline);
                CHECK(issued.empty());

                // Первый снимок после закрытия. №5 уже проехала несколько узлов.
                const auto& after = data.at("after_close");
                held = after.at("held").get<std::vector<ProtectedRoute>>();
                fleet = after.at("occupants").get<std::vector<TrafficOccupant>>();
                REQUIRE(saved.advance(graph, fleet, held, {}, now + 22309ms, submit) == Next::Grant);
                CHECK(issued == std::vector{peer.path.key});
                CHECK_FALSE(FixedRouteGate{}.check(graph, fleet, held, saved.route).granted);
            }
            SECTION("another journal may close after the leader") {
                jobs.emplace("other", 2);
                auto& other = reports["other"];
                other = report;
                other.set_mission_id("other");
                other.set_robot_id("independent");
                auto base = before_close.at(saved.leader);
                base.robot = other.robot_id();
                base.key = "other/0/s0";
                before_close.emplace(base.robot, base);
                REQUIRE(pause(now + 21s) == waiting);
                before_close.erase(saved.leader);
                jobs.erase("lead");
                reports.erase("lead");
                CHECK(pause(now + 22s) == waiting);
                CHECK(saved.until == deadline);
                CHECK(issued.empty());
            }
            SECTION("an obstacle at the exit still wins over the saved order") {
                REQUIRE(pause(now + 21s) == waiting);
                fleet.push_back({"parked", graph.map_id, "n068", true, false, 0.55});
                CHECK(saved.advance(graph, fleet, held, {}, now + 22s, submit) == Next::Replan);
                CHECK(issued.empty());
            }
            SECTION("invalidated turns stay invalid") {
                auto at = now + 22s;
                SECTION("stream changed") { ++saved.epoch; }
                SECTION("failed") { report.set_state(fms::v1::MISSION_STATE_FAILED); }
                SECTION("canceled") { report.set_state(fms::v1::MISSION_STATE_CANCELED); }
                SECTION("unknown checkpoint") { jobs.emplace("missing", 2); }
                SECTION("leader exit changed") { before_close.at(saved.leader).nodes.back() = 0; }
                SECTION("normal close of a different mission") { saved.key = "other/0/s0"; }
                SECTION("lost the inventory") { ready = false; }
                SECTION("new Add attempt") { ++attempt; }
                SECTION("peer offline") { offline = peer.path.robot; }
                SECTION("deadline during close") {
                    REQUIRE(pause(at) == waiting);
                    at = deadline;
                }
                CHECK(pause(at).empty());
                CHECK_FALSE(saved.active);
                CHECK(issued.empty());
            }
        }
    }
}

TEST_CASE("A newly ready opponent does not force an expensive reversal", "[queued-exit-cost][decision-replay]") {
    using namespace std::chrono_literals;
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto map = json::parse(std::ifstream(dir / "v10_detour_fork.json")).at("map");
    const auto data = json::parse(std::ifstream(dir / "v10_queued_exit.json"));
    const auto graph = read_map(map);
    const auto speed = map.at("speed").get<double>();
    TimedDetourPlanner planner(graph, speed);
    routing::Router router(graph, speed);
    const auto& before = data.at("before");
    auto after = data.at("after");

    // Кадр 1139. №9 выезжает, №7 уже ждёт у n056.
    const auto first = replay_frame(graph, router, planner, before);
    REQUIRE(first.wait);
    REQUIRE(first.wait->until == Clock::time_point{} + 30s);
    const auto dt = std::chrono::milliseconds(after.at("at_ms").get<Time>() - before.at("at_ms").get<Time>());
    REQUIRE(dt == 205ms);
    REQUIRE(after.at("prior_wait") == replay::wait_record(&*first.wait, Clock::time_point{} + dt));

    // Кадр 1141 сохранил только флаг очереди. Путь №8 есть в кадре 1142 того же такта.
    const auto& peer = data.at("peer");
    REQUIRE(peer.at("at_ms") == after.at("at_ms"));
    const auto path = peer.at("wanted").get<ProtectedRoute>();
    const auto bases = after.at("held").get<std::vector<ProtectedRoute>>();
    const auto anchor = std::ranges::find(bases, path.robot, &ProtectedRoute::robot);
    REQUIRE(anchor != bases.end());
    REQUIRE(anchor->key == path.key);
    REQUIRE(anchor->reached == path.reached);
    REQUIRE(anchor->edges.size() == path.reached);
    REQUIRE(path.nodes.size() >= anchor->nodes.size());
    REQUIRE(std::ranges::equal(std::span(path.nodes).first(anchor->nodes.size()), anchor->nodes));
    after["queue_paths"] = json::array({peer.at("wanted")});
    const auto plan = [&] { return replay_frame(graph, router, planner, after, false); };
    SECTION("a flag alone cannot price the queue") {
        after.erase("queue_paths");
        const auto old = plan();
        REQUIRE(old.detour);
        CHECK(std::abs(old.detour->seconds - after.at("gate").at("detour").at("seconds").get<double>()) < 1e-6);
    }
    SECTION("same deadline and no new permission") {
        const std::array peers{ReadyPassage{path, {}}};
        const auto self = after.at("wanted").get<ProtectedRoute>();
        const auto queue = opposing_clearance(planner.grant_window, self, peers);
        REQUIRE(queue);
        CHECK(queue->delay == 13'223);
        const auto choice = plan();
        REQUIRE_FALSE(choice.detour);
        REQUIRE_FALSE(choice.granted);
        REQUIRE(choice.wait);
        CHECK(choice.wait->confirmed_exit);
        CHECK(choice.wait->blocker_order == first.wait->blocker_order);
        CHECK(choice.wait->until == first.wait->until - dt);
        CHECK(choice.released_nodes == first.released_nodes);
    }
    SECTION("the two exits must fit strictly inside the remaining time") {
        // 12 458 мс на лидера и 13 223 мс на встречного с запасами.
        after["prior_wait"]["left_ms"] = 25'682;
        REQUIRE(plan().wait);
        after["prior_wait"]["left_ms"] = 25'681;
        REQUIRE(plan().detour);
    }
    SECTION("time remains but the detour is now cheaper") {
        // Замедляем только первое ребро прямого пути. Срок и очередь те же.
        auto slow = graph;
        const auto self = after.at("wanted").get<ProtectedRoute>();
        slow.edges.at(self.edges.at(self.reached)).max_speed = 0.1;
        TimedDetourPlanner costs(slow, speed);
        routing::Router routes(slow, speed);
        REQUIRE(replay_frame(slow, routes, costs, after, false).detour);
    }
    SECTION("the opponent ends on the shared lane") {
        auto short_path = path;
        short_path.nodes.pop_back();
        short_path.edges.pop_back();
        after["queue_paths"][0] = short_path;
        REQUIRE(plan().detour);
    }
    SECTION("our stop would block the opponent") {
        // Встречному нужно проехать через занятое нами место ожидания.
        auto blocked = path;
        blocked.reached = 0;
        blocked.nodes = {30, 0, 34, 54};
        blocked.edges = {39, 51, 103};
        after["queue_paths"][0] = blocked;
        REQUIRE(plan().detour);
    }
    SECTION("a second opponent also needs time to leave") {
        // Другой подъезд на той же карте, n042 → n019 → n086 → n001 → n052.
        auto second = path;
        second.robot = "another";
        second.key = "another/0/s0";
        second.reached = 0;
        second.nodes = {20, 10, 64, 0, 30};
        second.edges = {20, 141, 142, 38};
        const auto self = after.at("wanted").get<ProtectedRoute>();
        const std::array peers{ReadyPassage{path, {}}, ReadyPassage{second, {}}};
        const auto queue = opposing_clearance(planner.grant_window, self, peers);
        REQUIRE(queue);
        CHECK(queue->delay == 28'095);
        auto reversed = peers;
        std::ranges::reverse(reversed);
        CHECK(opposing_clearance(planner.grant_window, self, reversed) == queue);
        after["queue_paths"].push_back(second);
        REQUIRE(plan().detour);
    }
    SECTION("the leader stops") {
        after["observations"][first.wait->blocker] = {{"fresh", false}, {"progress", nullptr}};
        REQUIRE(plan().detour);
    }
}

TEST_CASE("An admitted queue keeps its original deadline across State gaps",
          "[queued-exit-deadline][decision-replay]") {
    using namespace std::chrono_literals;
    const auto trip = GENERATE(0, 1);
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures" / "queued_exit_deadline.json";
    const auto data = json::parse(std::ifstream(file));
    const auto graph = read_map(data.at("map"));
    const auto speed = data.at("map").at("speed").get<double>();
    TimedDetourPlanner planner(graph, speed);
    routing::Router router(graph, speed);
    const auto& run = data.at("trips").at(trip);
    const auto& frames = run.at("frames");
    REQUIRE(frames.size() == 50);
    const auto start = frames.front().at("at_ms").get<Time>();
    auto last = start;
    std::optional<DetourWait> prior;
    json frame = json::object();
    const auto plan = [&] { return replay_frame(graph, router, planner, frame, false); };

    // Храним только изменения входов. В следующий кадр передаём решение
    // предыдущего расчёта, а не записанный в старом журнале результат.
    for (const auto& change : frames) {
        frame.update(change);
        const auto now = frame.at("at_ms").get<Time>();
        CAPTURE(trip, now - start);
        frame["prior_wait"] = replay::wait_record(prior ? &*prior : nullptr,
            Clock::time_point{} + std::chrono::milliseconds(now - last));
        const auto choice = plan();
        REQUIRE_FALSE(choice.detour);
        REQUIRE_FALSE(choice.granted);
        REQUIRE(choice.wait);
        CHECK(choice.released_nodes == 2);
        CHECK(choice.wait->until + std::chrono::milliseconds(now - start) == Clock::time_point{} + 30s);
        CHECK(choice.wait->queue.has_value() == frame.contains("queue_paths"));
        prior = choice.wait;
        last = now;
    }

    // Проверяем отмену именно ранее принятого решения. Одинаковое время
    // проезда у нового встречного ещё не означает, что очередь прежняя.
    const auto unchanged = frame;
    const auto leader = prior->blocker;
    frame["queue_paths"][0]["robot"] = "replacement";
    REQUIRE(plan().detour);
    frame = unchanged;
    frame["queue_paths"][0]["key"] = "foe/1/s0";
    REQUIRE(plan().detour);
    frame = unchanged;
    frame["observations"][leader]["moving_order"]["revision"] = 2;
    REQUIRE(plan().detour);
    frame = unchanged;
    frame["observations"][leader] = {{"fresh", false}, {"progress", nullptr}}; // Пауза.
    REQUIRE(plan().detour);
    frame = unchanged;
    frame.erase("queue_paths"); // Остановка больше не разрешена или выход не подтверждён.
    REQUIRE(plan().detour);
    frame = unchanged;
    // Штатная остановка у конца base может прийти до обновления резерва.
    auto& motion = frame["observations"][leader];
    motion["arrival"] = {{"state_at_ms", last}, {"order", motion.at("moving_order")}};
    motion.erase("moving_order");
    const auto arrival = plan();
    REQUIRE(arrival.wait);
    REQUIRE(arrival.wait->review);
    CHECK(arrival.wait->review->awaiting_arrival);
    CHECK(arrival.wait->until == prior->until);
    CHECK_FALSE(arrival.granted);
    frame = unchanged;

    // Встречная заявка исчезла, а лидер всё ещё на выезде. Если та же
    // заявка вернётся, стоимость очереди нужно оценить заново.
    frame["prior_wait"] = replay::wait_record(&*prior, prior->until - 3s);
    for (auto& row : frame["ready_opposing"]) row["queued"] = false;
    frame.erase("queue_paths");
    const auto alone = plan();
    REQUIRE(alone.wait);
    CHECK_FALSE(alone.wait->queue);
    CHECK(alone.wait->until == Clock::time_point{} + 3s);
    frame = unchanged;
    frame["prior_wait"] = replay::wait_record(&*alone.wait, Clock::time_point{} + 1ms);
    REQUIRE(plan().detour);

    // Между сообщениями до самого срока удерживаем только уже выданные S и P.
    frame["prior_wait"] = replay::wait_record(&*prior, prior->until - 1ms);
    const auto final = plan();
    REQUIRE(final.wait);
    CHECK_FALSE(final.granted);
    CHECK(final.wait->until == Clock::time_point{} + 1ms);
    frame["prior_wait"] = replay::wait_record(&*prior, prior->until);
    const auto expired = plan();
    REQUIRE(expired.detour);
    CHECK(expired.detour->seconds == run.at("original_turn").get<double>());
}

TEST_CASE("A queued robot receives the crossing before we reverse",
          "[queued-exit-handoff][decision-replay]") {
    using namespace std::chrono_literals;
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures" / "queued_exit_handoff.json";
    const auto data = json::parse(std::ifstream(file));
    const auto graph = read_map(data.at("map"));
    const auto speed = data.at("map").at("speed").get<double>();
    TimedDetourPlanner planner(graph, speed);
    routing::Router router(graph, speed);
    const auto& frames = data.at("frames");
    const auto play = [&](const json& f) { return replay_frame(graph, router, planner, f, false); };

    // 151, 153. Последний State лидера пришёл до снятия его резерва.
    const auto arriving = play(frames.at("151"));
    REQUIRE(arriving.wait);
    REQUIRE(arriving.wait->queue);
    auto closed = frames.at("153");
    closed["prior_wait"] = replay::wait_record(&*arriving.wait, Clock::time_point{} + 101ms);
    const auto closing = play(closed);
    REQUIRE(closing.wait);
    CHECK(closing.wait->blocker == "amr-02");

    // 155–156. Физически путь свободен для обоих, группа пропускает встречного.
    const auto& own = frames.at("155");
    const auto& peer = frames.at("156");
    REQUIRE(play(own).granted);
    REQUIRE(play(peer).granted);
    REQUIRE_FALSE(own.at("group_stop").at("first").get<bool>());
    REQUIRE(peer.at("group_stop").at("first").get<bool>());
    const auto robot = peer.at("wanted").at("robot").get<std::string>();
    REQUIRE(own.at("group_stop").at("lead_robot") == robot);

    // 157. У прежнего лидера больше нет миссии. Единственный встречный
    // уже получил всю base. Других готовых встречных в этой записи нет.
    auto frame = frames.at("157");
    REQUIRE(frame.at("gate").at("detour").at("seconds") == 45);
    REQUIRE(frame.at("held").size() == 2);
    REQUIRE(frame.at("held").at(1).at("edges") == peer.at("wanted").at("edges"));
    REQUIRE(frame.at("occupants").at(1).at("has_mission") == false);
    REQUIRE(frame.at("prior_wait").at("queue") == replay::wait_record(&*closing.wait, {}).at("queue"));
    REQUIRE(frame.at("prior_wait").at("left_ms") == 14'453);
    frame["queue_paths"] = json::array();
    const auto plan = [&] { return play(frame); };
    const auto accepted = plan();
    REQUIRE_FALSE(accepted.detour);
    REQUIRE_FALSE(accepted.granted);
    REQUIRE(accepted.wait);
    REQUIRE(accepted.wait->review);
    CHECK(accepted.released_nodes == 2);
    CHECK(accepted.wait->blocker == robot);
    CHECK(accepted.wait->blocker_key == "foe/0/s0");
    CHECK(accepted.wait->until == Clock::time_point{} + 14'453ms);
    CHECK(accepted.wait->review->until == Clock::time_point{} + 1s);

    SECTION("a delayed order acknowledgement cannot start a second budget") {
        namespace fm = fms::v1;
        using Result = ExitConfirmation::Result;
        const auto before = own.at("held").at(1).get<ProtectedRoute>();
        const auto after = frame.at("held").at(1).get<ProtectedRoute>();
        const auto base = frame.at("held").at(0).get<ProtectedRoute>();
        fm::MoveProgress progress;
        progress.set_last_node_id("Q");
        progress.set_released_nodes(1);
        progress.set_total_nodes(4);
        fms::dispatch::v1::ExtendMissionRequest req;
        req.set_mission_id("foe");
        req.set_move_node_id("s0");
        req.set_revision(1);
        req.set_released_nodes(4);
        const ExtensionCommand command(req, progress);
        const auto issued = Clock::time_point{} + 403ms;
        auto prior = *closing.wait;
        const auto track = [&] {
            return ExitConfirmation::follow(issued, prior, 1, before, after, command, 0, 1, 42);
        };
        const auto ack = track();
        REQUIRE(ack);
        CHECK(ack->queued_exit);
        CHECK(ack->until == issued + 1s);
        fm::RobotStatus state;
        state.set_robot_id(robot);
        state.set_mission_id("foe");
        state.set_connection(fm::CONNECTION_STATE_ONLINE);
        state.set_operating_mode(fm::OPERATING_MODE_AUTOMATIC);
        state.mutable_safety()->set_emergency_stop(fm::EMERGENCY_STOP_NONE);
        state.set_last_node_id("Q");
        state.mutable_observed_order()->set_order_id("foe-s0");
        const auto check = [&](auto dt) {
            return ack->check(issued + dt, base, 1, 42, after, 1, progress, &command, state);
        };
        // Резерв уже есть, оба потока подтверждают команду независимо.
        CHECK(check(50ms) == Result::Pending);
        state.set_paused(true);
        CHECK(check(60ms) == Result::Replan);
        state.set_paused(false);
        state.mutable_observed_order()->set_update_id(1);
        CHECK(check(999ms) == Result::Pending);
        CHECK(check(1s) == Result::Expired);
        progress.set_revision(1);
        progress.set_confirmed_revision(1);
        progress.set_released_nodes(4);
        CHECK(check(999ms) == Result::Confirmed);
        prior.until = issued + 80ms;
        const auto short_ack = track();
        REQUIRE(short_ack);
        CHECK(short_ack->until == prior.until);
        prior.queue->members.at(robot).key = "foe/1/s0";
        CHECK_FALSE(track());
    }

    // Дальше — варианты продолжения после последнего записанного кадра.
    const auto recorded = frame;
    auto& motion = frame["observations"][robot];
    SECTION("another start State does not restart the one-second window") {
        motion["departure_state_ms"] = frame.at("at_ms");
        frame["prior_wait"] = replay::wait_record(&*accepted.wait, Clock::time_point{} + 999ms);
        const auto repeated = plan();
        REQUIRE(repeated.wait);
        REQUIRE(repeated.wait->review);
        CHECK(repeated.wait->review->until == Clock::time_point{} + 1ms);
        CHECK(repeated.wait->until == Clock::time_point{} + 13'454ms);
        frame["prior_wait"] = replay::wait_record(&*repeated.wait, Clock::time_point{} + 1ms);
        REQUIRE(plan().detour);
    }
    SECTION("only the approved exit can take over") {
        frame["held"][1]["key"] = "foe/1/s0";
        REQUIRE(plan().detour);
        frame = recorded;
        frame["prior_wait"]["queue"]["members"][robot]["edges"][2] = 9;
        REQUIRE(plan().detour);
        frame = recorded;
        frame["prior_wait"]["queue"]["boundary"] = 0;
        REQUIRE(plan().detour);
        frame = recorded;
        frame["observations"][robot]["confirmed_exit_edges"] = 2;
        REQUIRE(plan().detour);
        frame = recorded;
        frame.erase("queue_paths"); // нет подтверждения возможности стоять
        REQUIRE(plan().detour);
    }
    SECTION("the first State already reports driving") {
        motion.erase("departure_state_ms");
        motion["moving_order"] = DetourOrder{1, 1};
        const auto moving = plan();
        REQUIRE(moving.wait);
        CHECK_FALSE(moving.wait->review);
        CHECK(moving.wait->until == accepted.wait->until);
    }
    SECTION("movement, final State, then actual release") {
        frame["prior_wait"] = replay::wait_record(&*accepted.wait, Clock::time_point{} + 200ms);
        motion.erase("departure_state_ms");
        motion["moving_order"] = DetourOrder{1, 1};
        const auto moving = plan();
        REQUIRE(moving.wait);
        CHECK_FALSE(moving.granted);
        CHECK_FALSE(moving.wait->review);
        CHECK(moving.wait->until == Clock::time_point{} + 14'253ms);
        frame["prior_wait"] = replay::wait_record(&*moving.wait, Clock::time_point{} + 9s);
        frame["held"][1]["reached"] = 2;
        frame["occupants"][2]["node"] = "X";
        frame["occupants"][2].erase("pose");
        motion["confirmed_exit_edges"] = 1;
        const auto across = plan();
        REQUIRE(across.wait);
        CHECK(across.wait->until == Clock::time_point{} + 5'253ms);
        frame["prior_wait"] = replay::wait_record(&*across.wait, Clock::time_point{} + 4s);
        motion.erase("moving_order");
        motion["arrival"] = {{"state_at_ms", 123}, {"order", DetourOrder{1, 1}}};
        const auto arrival = plan();
        REQUIRE(arrival.wait);
        CHECK_FALSE(arrival.granted);
        CHECK(arrival.wait->until == Clock::time_point{} + 1'253ms);

        // Индекс резерва обновился, но без подтверждённой позы на U
        // прежнюю полосу всё ещё защищает проверка габаритов.
        frame["prior_wait"] = replay::wait_record(&*arrival.wait, Clock::time_point{} + 150ms);
        frame["held"][1]["reached"] = 3;
        frame["occupants"][2]["node"] = "U";
        const auto unverified = plan();
        CHECK((!unverified.granted || unverified.detour.has_value()));
        // Штатный State подтвердил U и sequenceId. Проезд через X свободен.
        frame["occupants"][2]["pose"] = ObservedTrafficPose{1.0, 3.0, "foe-s0", 6};
        const auto clear = plan();
        REQUIRE(clear.granted);
        CHECK_FALSE(clear.detour);
        CHECK_FALSE(clear.wait);
        CHECK(clear.released_nodes == 5);
    }
    SECTION("a pause, another revision or an expired deadline triggers a new decision") {
        motion.erase("departure_state_ms");
        motion["moving_order"] = DetourOrder{1, 1};
        const auto moving = plan();
        REQUIRE(moving.wait);
        frame["prior_wait"] = replay::wait_record(&*moving.wait, moving.wait->until - 1ms);
        REQUIRE(plan().wait);
        motion["moving_order"] = DetourOrder{1, 2};
        REQUIRE(plan().detour);
        motion = {{"fresh", false}, {"progress", nullptr}};
        REQUIRE(plan().detour);
        frame = recorded;
        frame["prior_wait"] = replay::wait_record(&*moving.wait, moving.wait->until);
        REQUIRE(plan().detour);
    }
}

TEST_CASE("A queue of two can clear in either order without gaining time",
          "[queued-exit-handoff][decision-replay]") {
    using namespace std::chrono_literals;
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures" / "queued_exit_handoff.json";
    const auto data = json::parse(std::ifstream(file)).at("multi");
    const auto graph = read_map(data.at("map"));
    TimedDetourPlanner planner(graph, data.at("map").at("speed").get<double>());
    const auto self = data.at("wanted").get<ProtectedRoute>();
    std::vector<ReadyPassage> peers;
    for (const auto& path : data.at("queue_paths")) peers.push_back({path.get<ProtectedRoute>(), {}});
    REQUIRE(peers.size() == 2);
    // В отличие от заезда multi здесь лидер вышел раньше и оба проезда
    // уже помещаются в срок. Проверяем оба возможных порядка выдачи.
    const auto queue = [&] { return opposing_clearance(planner.grant_window, self, peers); };
    DetourWait wait{self.key, "leader", "old/0/s0", 0, Clock::time_point{} + 25s, "exit"};
    wait.confirmed_exit = true;
    wait.queue = queue();
    REQUIRE(wait.queue);
    REQUIRE(wait.queue->delay < 25'000);
    if (GENERATE(false, true)) std::ranges::reverse(peers);
    DetourTiming timing{planner, {}, {}, nullptr, {}, {}, queue};
    const DetourObservation motion{.moving_order = DetourOrder{self.version, 1}, .confirmed_exit_edges = 3};
    const auto first = peers.back().path;
    peers.pop_back();
    auto second = peers.front().path;
    const auto follow = [&] { return follow_queued_exit(wait, self, first, motion, timing); };
    const auto riding = follow();
    REQUIRE(riding);
    CHECK(riding->until == wait.until);
    CHECK(riding->blocker == first.robot);
    peers.front().path.key += "-retry";
    CHECK_FALSE(follow());
    peers.clear();
    CHECK_FALSE(follow()); // второй исчез до выдачи, прежний расчёт устарел

    timing.tick += 12s;
    const auto last = follow_queued_exit(*riding, self, second, motion, timing);
    REQUIRE(last);
    REQUIRE(last->queue);
    CHECK(last->queue->members.size() == 1);
    CHECK(last->queue->members.contains(second.robot));
    CHECK(last->blocker == second.robot);
    CHECK(last->until == wait.until);
    CHECK_FALSE(follow_queued_exit(*last, self, first, motion, timing));
    timing.tick = wait.until;
    CHECK_FALSE(follow_queued_exit(*last, self, second, motion, timing));
}

TEST_CASE("A contested reverse turn waits only for a confirmed direct exit",
          "[contested-turn][decision-replay]") {
    using namespace std::chrono_literals;
    const std::string_view number = GENERATE("1017", "1990");
    CAPTURE(number);
    std::ifstream input(std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_contested_turn.json");
    const auto data = json::parse(input);
    const auto& sample = data.at(std::string(number));
    const auto& frame = sample.at("frame");
    const auto graph = read_map(data.at("map"));
    const auto speed = data.at("map").at("speed").get<double>();
    const TimedDetourPlanner planner(graph, speed);
    routing::Router router(graph, speed);

    // №11 у n055 и №10 у n082. Сначала воспроизводим старый маршрут
    // и длину выдачи, затем проверяем решение перед отправкой команды.
    const auto choice = replay_frame(graph, router, planner, frame);
    REQUIRE(choice.detour);
    const auto& via = *choice.detour;
    const auto wanted = frame.at("wanted").get<ProtectedRoute>();
    auto held = frame.at("held").get<std::vector<ProtectedRoute>>();
    const auto own = std::ranges::find(held, wanted.robot, &ProtectedRoute::robot);
    REQUIRE(own != held.end());
    const auto& base = *own;
    const auto next = wanted.nodes.at(base.nodes.size());
    const auto peer = std::ranges::find_if(held, [&](const auto& r) {
        return std::ranges::contains(std::span(r.nodes).subspan(r.reached), next);
    });
    REQUIRE(peer != held.end());
    const auto grant = frame.at("window_edges").get<std::size_t>();
    const auto& group = frame.at("group_stop");
    REQUIRE_FALSE(group.at("first").get<bool>());
    REQUIRE(group.at("lead_robot") == "");
    const auto edge = group.at("edge_limit").get<std::size_t>() + 1;
    REQUIRE(std::ranges::any_of(frame.at("opposing"), [&](const auto& claim) {
        return !claim.at("future").template get<bool>() && claim.at("edge_index") == edge &&
            claim.at("from") == graph.nodes[via.nodes.at(edge + 1)].id &&
            claim.at("to") == graph.nodes[via.nodes.at(edge)].id;
    }));

    // Хвосты взяты из последних order на момент кадра. Не используем
    // фактическое время выезда соседа, ставшее известным только позднее.
    TrafficPassages traffic;
    std::vector<ParkingContinuation> exits;
    std::vector<std::uint32_t> parked;
    for (const auto& move : sample.at("moves")) {
        const auto& id = move.at("robot").get_ref<const std::string&>();
        const auto r = std::ranges::find(held, id, &ProtectedRoute::robot);
        REQUIRE(r != held.end());
        for (auto node : std::span(r->nodes).subspan(r->reached))
            traffic.add(base.map, graph.nodes[node].id, id, TrafficPassages::Part::Retained);
        if (r->terminal_parking) parked.push_back(r->nodes.back());
        const auto& tail = move.at("tail");
        if (!tail.empty()) exits.push_back({r->nodes.back(), graph.node_index.at(tail.back().get<std::string>())});
        for (const auto& node : tail)
            traffic.add(base.map, node.get_ref<const std::string&>(), id, TrafficPassages::Part::UnreleasedTail);
    }
    const auto safe = [&](auto node) {
        return traffic.can_wait(base.map, graph.nodes[node].id, base.robot) &&
               !parking_blocks_exit(router, node, parked, exits);
    };
    REQUIRE(safe(base.nodes.back()));
    auto prior = read_detour_wait(frame, {});
    auto motion = read_motion(frame, *peer);
    DetourTiming timing{planner, [&](const auto& r) {
        return r.robot == peer->robot ? motion : DetourObservation{};
    }, {}, prior ? &*prior : nullptr};
    std::optional<DetourReview> review;
    const auto hold = [&] {
        return FixedRouteGate::wait_before_detour(base, wanted, via, grant, held, timing, review, safe, edge);
    };
    // Свободный объезд оставляем в силе. В обоих кадрах помешала
    // именно встречная заявка за пределами разрешённого подъезда.
    CHECK_FALSE(FixedRouteGate::wait_before_detour(base, wanted, via, grant, held, timing, review, safe));
    REQUIRE(hold() == &*peer);
    REQUIRE(review);
    const auto deadline = review->until;
    CHECK(deadline == timing.tick + (number == "1017" ? 20652ms : 19366ms));
    const auto approach = planner.grant_window.remaining_time(std::span(via.edges).first(edge - 1), {0, 1.0});
    CHECK(approach == (number == "1017" ? 23048 : 19615));
    if (prior) CHECK(deadline <= prior->until);
    // Контрольный снимок после выезда соседа. Оставляем на месте только
    // проверяемого робота. Все чужие резервы берём из следующего журнала.
    const auto& after = sample.at("after");
    const auto elapsed = std::chrono::milliseconds(after.at("at_ms").get<Time>() - frame.at("at_ms").get<Time>());
    REQUIRE(elapsed > 0ms);
    CHECK(timing.tick + elapsed < deadline);
    const auto fleet = frame.at("occupants").get<std::vector<TrafficOccupant>>();
    auto later = after.at("occupants").get<std::vector<TrafficOccupant>>();
    auto issued = after.at("held").get<std::vector<ProtectedRoute>>();
    const auto before = std::ranges::find(fleet, base.robot, &TrafficOccupant::robot);
    const auto robot = std::ranges::find(later, base.robot, &TrafficOccupant::robot);
    const auto retained = std::ranges::find(issued, base.robot, &ProtectedRoute::robot);
    REQUIRE(before != fleet.end());
    REQUIRE(robot != later.end());
    REQUIRE(retained != issued.end());
    *robot = *before;
    *retained = base;
    // Проверяем физическую возможность проехать через занятый узел и выйти
    // из него. Выдать base по таймеру даже в этом случае нельзя.
    auto through = wanted;
    through.nodes.resize(base.nodes.size() + 2);
    through.edges.resize(through.nodes.size() - 1);
    CHECK_FALSE(FixedRouteGate{}.check(graph, fleet, held, through).granted);
    const auto cleared = FixedRouteGate{}.check(graph, later, issued, through);
    INFO(cleared.reason);
    CHECK(cleared.granted);
    CHECK_FALSE(FixedRouteGate::wait_before_detour(base, wanted, via, grant, issued, timing, review, safe, edge));

    timing.tick += 500ms;
    REQUIRE(hold());
    CHECK(review->until == deadline);
    timing.tick = deadline;
    CHECK_FALSE(hold());
    timing.tick = {};
    review.reset();
    const auto original = motion;
    motion.moving_order.reset();
    CHECK_FALSE(hold());
    motion = original;
    --motion.confirmed_exit_edges;
    CHECK_FALSE(hold());
    motion = original;
    traffic.add(base.map, graph.nodes[base.nodes.back()].id, "third", TrafficPassages::Part::UnreleasedTail);
    CHECK_FALSE(hold());
}

TEST_CASE("A ready robot clears the opposing lane while its peer can still approach",
          "[early-passage][decision-replay]") {
    const std::string number = GENERATE("1578", "1614", "1649", "1742", "1743");
    CAPTURE(number);
    std::ifstream in(std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_early_passage.json");
    const auto data = json::parse(in);
    const auto& sample = data.at(number);
    const auto& frame = sample.at("frame");
    const auto graph = read_map(data.at("map"));
    const auto speed = data.at("map").at("speed").get<double>();
    const TimedDetourPlanner planner(graph, speed);
    routing::Router router(graph, speed);
    const auto old = replay_frame(graph, router, planner, frame);
    if (number == "1742") {
        // Оба уже у входов. Существующий выбор №4 сохраняется.
        CHECK(frame.at("group_stop").at("first") == true);
        CHECK(frame.at("window_edges") == 7);
        return;
    }
    if (number == "1743") {
        // После выдачи №4 первая встречная полоса защищена.
        CHECK_FALSE(old.granted);
        CHECK(old.blocking_robot == "amr-01");
        return;
    }
    REQUIRE(old.granted);
    REQUIRE(frame.at("window_edges") == 0);
    const auto want = frame.at("wanted").get<ProtectedRoute>();
    auto held = frame.at("held").get<std::vector<ProtectedRoute>>();
    auto occupants = frame.at("occupants").get<std::vector<TrafficOccupant>>();
    const auto a = std::ranges::find(held, want.robot, &ProtectedRoute::robot);
    const auto b = std::ranges::find(held, "amr-01", &ProtectedRoute::robot);
    REQUIRE(a != held.end());
    REQUIRE(b != held.end());
    const auto path = std::span(want.nodes).subspan(a->edges.size());
    const auto edges = std::span(want.edges).subspan(a->edges.size());
    const auto& window = planner.grant_window;
    TrafficPassages claims;
    for (const auto& r : held) {
        for (auto v : std::span(r.nodes).subspan(r.reached))
            claims.add(r.map, graph.nodes[v].id, r.robot, TrafficPassages::Part::Retained);
        for (const auto& edge : sample.at("orders").at(r.robot).at("tail")) {
            const auto v = graph.edges[graph.edge_index.at(edge.get<std::string>())].to;
            claims.add(r.map, graph.nodes[v].id, r.robot, TrafficPassages::Part::UnreleasedTail);
        }
    }

    // Конец выдачи выбираем по карте и заявкам, не задаём его в алгоритме.
    GrantWindow::PassageEdges shared;
    for (std::size_t i = 0; i < edges.size(); ++i)
        shared.set(i, !claims.can_wait(a->map, graph.nodes[path[i + 1]].id, a->robot));
    const auto exit = window.shared_exit(path, edges.size(), shared, [&](auto i) {
        return claims.can_wait(a->map, graph.nodes[path[i]].id, a->robot);
    });
    REQUIRE(exit == 6);
    REQUIRE(graph.nodes[path[exit]].id == "n044");
    const auto& order = sample.at("orders").at(b->robot);
    const auto tail = order.at("tail").get<std::vector<std::string>>();
    DetourObservation state;
    state.fresh = order.at("driving").get<bool>() && order.at("age_ms") <= DetourTiming::state_interval;
    state.moving_order = DetourOrder{graph.version, order.at("revision").get<std::uint32_t>()};
    state.confirmed_exit_edges = order.at("edges").get<std::size_t>();
    const auto choose = [&] {
        return opposing_wait_point(graph, window, claims, occupants, held, a->robot,
            {path.first(exit + 1), edges.first(exit), 0}, b->robot, tail, state);
    };
    if (number == "1649") {
        // У №4 уже разрешено до самого входа. Поздно менять очередь этим правилом.
        CHECK_FALSE(choose());
        return;
    }
    REQUIRE(choose() == graph.find_node("n055"));
    CHECK(window.junction_end(std::span(a->nodes).last(1), path, exit, false,
        [exit](auto i) { return i == exit; }, shared) == exit);
    SECTION("the approach stays open but entry needs confirmed clearance") {
        const FixedRouteGate gate;
        const auto report = [&](const ProtectedRoute& base) {
            auto robot = std::ranges::find(occupants, base.robot, &TrafficOccupant::robot);
            REQUIRE(robot != occupants.end());
            const auto& node = graph.nodes[base.nodes.at(base.reached)];
            robot->node = node.id;
            robot->pose = ObservedTrafficPose{node.x, node.y, robot->pose.value().order,
                static_cast<std::uint32_t>(2 * base.reached)};
        };
        // №1 получила только шесть рёбер, до первого безопасного выхода.
        a->edges.insert(a->edges.end(), edges.begin(), edges.begin() + exit);
        a->nodes.insert(a->nodes.end(), path.begin() + 1, path.begin() + exit + 1);
        auto approach = *b;
        for (const auto& id : tail) {
            const auto e = graph.edge_index.at(id);
            if (graph.nodes[graph.edges[e].to].id == "n006") break;
            approach.edges.push_back(e);
            approach.nodes.push_back(graph.edges[e].to);
        }
        REQUIRE(graph.nodes[approach.nodes.back()].id == "n055");
        REQUIRE(gate.check(graph, occupants, held, approach).granted);
        *b = approach;
        b->reached = b->edges.size();
        report(*b);
        auto enter = *b;
        enter.edges.push_back(graph.edge_index.at("n055_n006"));
        enter.nodes.push_back(graph.node_index.at("n006"));
        // Даже на самом перекрёстке №1 ещё не освободила полосу.
        a->reached = a->edges.size() - 1;
        report(*a);
        CHECK_FALSE(gate.check(graph, occupants, held, enter).granted);
        ++a->reached;
        CHECK_FALSE(gate.check(graph, occupants, held, enter).granted);
        report(*a);
        CHECK(gate.check(graph, occupants, held, enter).granted);
    }
    SECTION("no confirmed movement") {
        state.fresh = false;
        CHECK_FALSE(choose());
        state.fresh = true;
        --state.confirmed_exit_edges;
        CHECK_FALSE(choose());
    }
    SECTION("another robot needs the waiting point") {
        claims.add(a->map, "n055", "third", TrafficPassages::Part::UnreleasedTail);
        CHECK_FALSE(choose());
    }
    SECTION("occupied departure or approach") {
        auto parked = std::ranges::find(occupants, "amr-02", &TrafficOccupant::robot);
        REQUIRE(parked != occupants.end());
        parked->pose.reset();
        for (auto id : {"n044", "n055", "n005"}) {
            parked->node = id;
            CHECK_FALSE(choose());
        }
    }
}

TEST_CASE("A detour can be reconsidered before committing the turn", "[before-fork][decision-replay]") {
    std::ifstream in(std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_before_fork.json");
    const auto data = json::parse(in);
    const auto graph = read_map(data.at("map"));
    const auto speed = data.at("map").at("speed").get<double>();
    TimedDetourPlanner planner(graph, speed);
    routing::Router router(graph, speed);
    const auto& original = data.at("1457").at("frame");
    const auto gate = FixedRouteGate{};

    const std::string number = GENERATE("1457", "1488", "1512", "1871");
    CAPTURE(number);
    if (number == "1871") {
        auto frame = data.at("1871").at("frame");
        const auto recorded = replay_frame(graph, router, planner, frame);
        REQUIRE(recorded.detour);
        REQUIRE(frame.at("prior_wait").at("left_ms") == 3184);
        // Проверяем даже с включённым поиском. В X нельзя остановиться.
        frame["check_fork"] = true;
        const auto current = replay_frame(graph, router, planner, frame);
        REQUIRE(current.detour);
        CHECK(current.detour->edges == recorded.detour->edges);
        CHECK(graph.nodes[current.detour->nodes[2]].id == "n046");
        CHECK_FALSE(current.review_at_fork);
        CHECK_FALSE(current.wait);
        return;
    }

    const auto before = replay_frame(graph, router, planner, original);
    REQUIRE(before.granted);
    REQUIRE(original.at("window_edges") == 2);
    auto wanted = original.at("wanted").get<ProtectedRoute>();
    const auto index = [&](const char* id) { return graph.node_index.at(id); };
    const auto initial = original.at("held").get<std::vector<ProtectedRoute>>();
    const auto issued = std::ranges::find(initial, wanted.robot, &ProtectedRoute::robot);
    REQUIRE(issued != initial.end());
    const auto& base = *issued;
    REQUIRE(base.nodes.back() == index("n082"));
    REQUIRE(wanted.nodes[base.nodes.size() + 1] == index("n046"));

    // Для двух следующих снимков сохраняем реальные резервы соседей.
    // Моделируем только результат отказа от команды №11 через n046.
    const auto& sample = data.at(number);
    const auto& frame = sample.at("frame");
    auto held = frame.at("held").get<std::vector<ProtectedRoute>>();
    auto occupants = frame.at("occupants").get<std::vector<TrafficOccupant>>();
    const auto me = std::ranges::find(held, wanted.robot, &ProtectedRoute::robot);
    REQUIRE(me != held.end());
    const bool stopped = number != "1457";
    const auto stop_at_boundary = [&] {
        *me = base;
        wanted.reached = me->reached = base.edges.size();
        auto robot = std::ranges::find(occupants, me->robot, &TrafficOccupant::robot);
        REQUIRE(robot != occupants.end());
        const auto& point = graph.nodes[me->nodes.back()];
        robot->node = point.id;
        robot->stationary = true;
        REQUIRE(robot->pose);
        robot->pose->x = point.x;
        robot->pose->y = point.y;
        robot->pose->sequence = 2 * me->reached;
    };
    if (stopped) stop_at_boundary();

    TrafficPassages claims;
    for (const auto& r : held) {
        for (auto v : std::span(r.nodes).subspan(r.reached))
            claims.add(r.map, graph.nodes[v].id, r.robot, TrafficPassages::Part::Retained);
        for (const auto& e : sample.at("orders").at(r.robot).at("tail")) {
            const auto v = graph.edges[graph.edge_index.at(e.get<std::string>())].to;
            claims.add(r.map, graph.nodes[v].id, r.robot, TrafficPassages::Part::UnreleasedTail);
        }
    }
    const auto can_wait = [&](auto v) { return claims.can_wait(me->map, graph.nodes[v].id, me->robot); };
    const auto other = std::ranges::find(held, "amr-06", &ProtectedRoute::robot);
    REQUIRE(other != held.end());
    auto motion = read_motion(original, *other);
    const auto& state = sample.at("orders").at("amr-06");
    REQUIRE(state.at("driving") == true);
    REQUIRE(state.at("revision") == state.at("order"));
    motion.confirmed_exit_edges = state.at("edges").get<std::size_t>();
    DetourTiming timing{planner, [&](const ProtectedRoute& peer) {
        return peer.robot == "amr-06" ? motion : DetourObservation{};
    }, {}};
    timing.fork.emplace(router, [](auto, bool) { return true; });
    const auto decide = [&] {
        return gate.plan_extension(graph, occupants, held, wanted, can_wait, stopped ? &router : nullptr,
            &timing, false, &planner.grant_window, false, [](auto) { return false; }, stopped);
    };
    const auto choice = decide();
    CAPTURE(choice.reason);
    if (!stopped) {
        // Предложение дождаться State ничего не добавляет в base.
        CHECK(choice.review_at_fork);
        CHECK_FALSE(choice.detour);
        CHECK(choice.released_nodes == before.released_nodes);
        CHECK(me->edges == base.edges);
        SECTION("review the rolling window, preserving the original order") {
            // Сохраняем исходную заявку на два ребра. Дополняем только те
            // проверки, которые старая версия не запрашивала для новой ветки.
            auto replay = original;
            const auto shortcut = router.route(base.nodes.back(), std::span(wanted.nodes).last(1));
            REQUIRE(shortcut);
            const auto old_path = std::span(wanted.nodes).subspan(base.edges.size());
            replay["check_fork"] = true;
            replay["ready_opposing"] = json::array({
                {{"path", shortcut->nodes}, {"queued", false}},
                {{"path", std::vector(old_path.begin(), old_path.end())}, {"queued", false}}});
            for (auto v : {index("n082"), index("n083"), index("n048")}) {
                replay["can_wait"][std::to_string(v)] = can_wait(v);
                replay["fork_stops"][std::to_string(v)] = true;
            }
            replay["window_edges"] = 0;
            replay["hold_before_fork"] = true;
            CHECK(replay_frame(graph, router, planner, replay).review_at_fork);
        }
        SECTION("the exit is clear but there is nowhere to wait beyond the junction") {
            timing.fork->stop_admitted = [&](auto v, bool) { return v == index("n082"); };
            CHECK_FALSE(decide().review_at_fork);
        }
        SECTION("the same peer has not reached the merge yet when we stop") {
            // Сосед медленнее записи. Он ещё удерживает и n009, и n060.
            stop_at_boundary();
            const auto next = gate.plan_extension(graph, occupants, held, wanted, can_wait, &router,
                &timing, false, &planner.grant_window, false, {}, true);
            CAPTURE(next.reason);
            REQUIRE(next.detour);
            CHECK(next.shorter_tail);
            CHECK(next.detour->nodes[2] == index("n083"));
            CHECK(next.released_nodes == base.nodes.size() + 2);
        }
        SECTION("no accepted exit of the current owner") {
            motion.moving_order.reset();
            CHECK_FALSE(decide().review_at_fork);
        }
        SECTION("no safe stop at P") {
            claims.add(me->map, "n082", "third", TrafficPassages::Part::UnreleasedTail);
            CHECK_FALSE(decide().review_at_fork);
        }
        SECTION("ready opposing traffic") {
            timing.ready_opposing = [](auto) { return true; };
            CHECK_FALSE(decide().review_at_fork);
        }
        SECTION("the turn is already in base") {
            me->edges.push_back(wanted.edges[me->edges.size()]);
            me->nodes.push_back(index("n049"));
            me->edges.push_back(wanted.edges[me->edges.size()]);
            me->nodes.push_back(index("n046"));
            CHECK_FALSE(decide().review_at_fork);
        }
        return;
    }

    // После State проверяем ветку заново. Полный маршрут и реальная выдача различаются.
    REQUIRE(choice.detour);
    const auto& route = *choice.detour;
    CHECK(route.nodes == std::vector<std::uint32_t>{index("n082"), index("n049"), index("n083"),
                                                  index("n048"), index("n009"), index("n060")});
    CHECK(route.seconds < 18.17);
    CHECK(router.path_seconds(std::span(wanted.edges).subspan(base.edges.size())) > 51.15);
    auto trial = *me;
    trial.edges.insert(trial.edges.end(), route.edges.begin(), route.edges.begin() + 2);
    trial.nodes.insert(trial.nodes.end(), route.nodes.begin() + 1, route.nodes.begin() + 3);
    REQUIRE(gate.check(graph, occupants, held, trial).granted);
    trial.edges.insert(trial.edges.end(), route.edges.begin() + 2, route.edges.end());
    trial.nodes.insert(trial.nodes.end(), route.nodes.begin() + 3, route.nodes.end());
    CHECK(gate.check(graph, occupants, held, trial).granted == (number == "1512"));
    if (number == "1488") {
        CHECK(choice.released_nodes == base.nodes.size() + 2);
        // Пока ехали до P, выход мог занять третий робот.
        occupants.push_back({"parked", graph.map_id, "n083", true, false, 0.55});
        const auto blocked = decide();
        CHECK_FALSE(blocked.review_at_fork);
        CHECK_FALSE(blocked.detour);
    }
}

TEST_CASE("A single departing body covers both sides of the merge", "[fork-footprint][decision-replay]") {
    std::ifstream in(std::filesystem::path(__FILE__).parent_path() / "fixtures/fork_footprint.json");
    const auto data = json::parse(in);
    const auto graph = read_map(data.at("map"));
    const auto speed = data.at("map").at("speed").get<double>();
    TimedDetourPlanner planner(graph, speed);
    routing::Router router(graph, speed);
    const auto& frame = data.at("frame");
    auto wanted = frame.at("wanted").get<ProtectedRoute>();
    auto held = frame.at("held").get<std::vector<ProtectedRoute>>();
    auto fleet = frame.at("occupants").get<std::vector<TrafficOccupant>>();
    auto& me = held.at(0);
    auto& peer = held.at(1);
    const auto node = [&](const char* id) { return graph.node_index.at(id); };
    REQUIRE(me.robot == wanted.robot);
    REQUIRE(peer.robot == fleet.at(1).robot);
    REQUIRE(peer.nodes.at(peer.reached) == node("M"));
    REQUIRE(fleet[1].pose);
    const auto path = router.route(me.nodes.back(), std::span(wanted.nodes).last(1));
    REQUIRE(path);
    REQUIRE(path->nodes == std::vector{node("P"), node("X"), node("Q"), node("R"), node("M"), node("G")});
    auto motion = read_motion(frame, peer);
    DetourTiming timing{planner, [&](const ProtectedRoute& row) {
        return row.robot == peer.robot ? motion : DetourObservation{};
    }, {}};
    timing.fork.emplace(router, [](auto, bool) { return true; });
    const FixedRouteGate gate;
    const auto plan = [&](bool stopped = false) {
        return gate.plan_extension(graph, fleet, held, wanted, [](auto) { return true; },
            stopped ? &router : nullptr, &timing, false, &planner.grant_window, false,
            [](auto) { return false; }, stopped);
    };

    SECTION("do not commit X-Y while approaching P") {
        // Сохраняем исходную геометрию, заказы и резервы. Старая версия
        // не запрашивала места ожидания на коротком пути и выдала два ребра.
        auto replay = frame;
        REQUIRE(replay.at("window_edges") == 2);
        for (auto v : {node("P"), node("Q")}) {
            replay["can_wait"][std::to_string(v)] = true;
            replay["fork_stops"][std::to_string(v)] = true;
        }
        replay["window_edges"] = 0;
        replay["hold_before_fork"] = true;
        const auto choice = replay_frame(graph, router, planner, replay);
        CHECK(choice.review_at_fork);
        CHECK_FALSE(choice.detour);
    }
    SECTION("at P grant only through Q, keep M locked until confirmed departure") {
        // Моделируем следующий State нашего робота. Сосед пока ещё в M.
        wanted.reached = me.reached = me.edges.size();
        fleet[0].stationary = true;
        fleet[0].node = "P";
        fleet[0].pose = ObservedTrafficPose{-3, 0, "a-main-s1", 4};
        const auto choice = plan(true);
        REQUIRE(choice.detour);
        CHECK(choice.detour->edges == path->edges);
        CHECK(choice.released_nodes == me.nodes.size() + 2);
        auto trial = me;
        for (std::size_t k = 0; k < 4; ++k) {
            trial.nodes.push_back(path->nodes[k + 1]);
            trial.edges.push_back(path->edges[k]);
            CHECK(gate.check(graph, fleet, held, trial).granted == (k < 3));
        }
        // Даже когда корпус уже не задевает рёбра, резерв M остаётся.
        fleet[1].pose->y = 1.11;
        CHECK_FALSE(gate.check(graph, fleet, held, trial).granted);
        peer.reached = 2;
        fleet[1].node = "B";
        fleet[1].pose = ObservedTrafficPose{8, 6, "b-peer-s0", 4};
        CHECK(gate.check(graph, fleet, held, trial).granted);
    }
    SECTION("the choice is stable on both sides of the footprint threshold") {
        const double y = GENERATE(-0.9, 0., 1.09, 1.11);
        fleet[1].pose->y = y;
        CHECK(plan().review_at_fork);
    }
    SECTION("another body on either edge must not be hidden by the first hit") {
        const std::array<const ProtectedRoute*, 2> routes{&me, &peer};
        const auto only_peer = [&](std::optional<ProjectedStop> stop = {}) {
            return PointPassage(graph, fleet, routes, stop).only_body_at_join(
                me.robot, peer.robot, path->edges[3], path->edges[4]);
        };
        REQUIRE(only_peer());
        // Резерв того же владельца тоже не является его текущим корпусом.
        CHECK_FALSE(only_peer(ProjectedStop{peer.robot, node("G")}));
        const double x = GENERATE(6.5, 9.5);
        fleet.push_back({"parked", graph.map_id, "", true, false, 0.55, ObservedTrafficPose{x, 0, "", 0}});
        CHECK_FALSE(only_peer());
        std::ranges::reverse(fleet);
        CHECK_FALSE(only_peer());
    }
    SECTION("a separate reservation at the destination still blocks review") {
        fleet.push_back({"parked", graph.map_id, "G", true, false, 0.55});
        CHECK_FALSE(plan().review_at_fork);
    }
    SECTION("the exit must belong to the current moving order") {
        SECTION("no motion") { motion.moving_order.reset(); }
        SECTION("no accepted edge") { motion.confirmed_exit_edges = 0; }
        SECTION("another order") { fleet[1].pose->order = "old-s0"; }
        SECTION("different state sequence") { fleet[1].pose->sequence = 4; }
        SECTION("stationary owner") { fleet[1].stationary = true; }
        SECTION("no measured position") { fleet[1].pose.reset(); }
        CHECK_FALSE(plan().review_at_fork);
    }
}

TEST_CASE("A costly reversal respects progress and a confirmed change of owner",
          "[exit-progress][decision-replay]") {
    using namespace std::chrono_literals;
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto data = json::parse(std::ifstream(dir / "v10_exit_progress.json"));
    const auto map = json::parse(std::ifstream(dir / "v10_detour_fork.json")).at("map");
    const auto graph = read_map(map);
    const auto speed = map.at("speed").get<double>();
    TimedDetourPlanner planner(graph, speed);
    routing::Router router(graph, speed);
    const auto plan = [&](const json& f) { return replay_frame(graph, router, planner, f, false); };
    const auto after = [&](json f, const DetourWait& wait, std::chrono::milliseconds elapsed) {
        // Передаём решение нового кода, не подставляя прежний срок из следующего кадра.
        f["prior_wait"] = replay::wait_record(&wait, Clock::time_point{} + elapsed);
        return f;
    };
    const auto delay = [&](const char* from, const char* to) {
        return std::chrono::milliseconds(data.at(to).at("at_ms").get<Time>() - data.at(from).at("at_ms").get<Time>());
    };
    const auto held = [&](const json& f, const char* owner) {
        auto result = plan(f);
        REQUIRE_FALSE(result.granted);
        REQUIRE_FALSE(result.detour);
        REQUIRE(result.wait);
        CHECK(result.wait->blocker == owner);
        return *result.wait;
    };
    const auto scene_at = [&](const char* from, const char* at) {
        // Меняем только положение ожидающего. Остальные роботы и резервы взяты из журнала.
        auto scene = data.at(at);
        const auto wanted = data.at(from).at("wanted").get<ProtectedRoute>();
        for (auto field : {"held", "occupants"}) {
            const auto own = [&](const json& row) { return row.at("robot") == wanted.robot; };
            auto now = std::ranges::find_if(scene.at(field), own);
            const auto before = std::ranges::find_if(data.at(from).at(field), own);
            REQUIRE(now != scene.at(field).end());
            REQUIRE(before != data.at(from).at(field).end());
            *now = *before;
        }
        auto f = data.at(from);
        f.update(scene);
        return f;
    };
    const auto direct_open = [&](const char* from, const char* at) {
        const auto f = scene_at(from, at);
        return FixedRouteGate{}.check(graph, f.at("occupants").get<std::vector<TrafficOccupant>>(),
            f.at("held").get<std::vector<ProtectedRoute>>(), f.at("wanted").get<ProtectedRoute>()).granted;
    };

    SECTION("5: the last edge of the exit straddles the ten second limit") {
        const auto first = held(data.at("694"), "amr-05");
        CHECK(first.until == Clock::time_point{} + 10s);
        const auto approach = held(after(data.at("715"), first, delay("694", "715")), "amr-05");
        CHECK(approach.until + delay("694", "715") == first.until);
        const auto edge = held(after(data.at("750"), approach, delay("715", "750")), "amr-05");
        REQUIRE(edge.blocker_order);
        CHECK(edge.until + delay("694", "750") > first.until);
        REQUIRE(first.continuation_deadline);
        CHECK(edge.until + delay("694", "750") <= *first.continuation_deadline);
        const auto pending = held(after(data.at("798"), edge, delay("750", "798")), "amr-05");
        CHECK(pending.until + delay("750", "798") == edge.until);

        // Старый код в 801 уже не запрашивал наблюдение. В MQTT между 798 и 801
        // нового State не было. Оставляем последнее движение без свежей позиции.
        auto decision = after(data.at("801"), pending, delay("798", "801"));
        decision["observations"] = data.at("798").at("observations");
        decision["ready_opposing"] = data.at("798").at("ready_opposing");
        const auto last = held(decision, "amr-05");
        CHECK(last.until + delay("750", "801") == edge.until);
        CHECK(last.until >= Clock::time_point{} + delay("801", "811"));
        CHECK_FALSE(direct_open("801", "801"));
        CHECK(direct_open("801", "811"));
        CHECK_FALSE(direct_open("801", "917")); // Новый владелец, проезд снова закрыт.
        const auto left = std::chrono::ceil<std::chrono::milliseconds>(last.until.time_since_epoch());
        CHECK(plan(after(decision, last, left)).detour);
        decision["observations"]["amr-05"].erase("moving_order");
        CHECK(plan(decision).detour);
    }
    SECTION("no extra time from a duplicate, a stop or a late report") {
        auto f = data.at("750");
        auto& motion = f["observations"]["amr-05"];
        SECTION("same node") { f["prior_wait"]["reached"] = 4; }
        SECTION("not driving") { motion.erase("moving_order"); }
        SECTION("stale") { motion["fresh"] = false; motion["progress"] = nullptr; }
        SECTION("different map") { motion["moving_order"]["map_version"] = 11; }
        SECTION("no forecast") { motion["progress"] = nullptr; }
        SECTION("no released exit") { motion["confirmed_exit_edges"] = 0; }
        SECTION("prior budget already exhausted") { f["prior_wait"]["left_ms"] = 0; }
        SECTION("no time left in original limit") { f["prior_wait"]["continuation_left_ms"] = 3316; }
        auto choice = plan(f);
        if (choice.wait) CHECK(choice.wait->until <= Clock::time_point{} + 3316ms);
        else CHECK(choice.detour);
    }
    SECTION("11: a second robot has already accepted the crossing and its exit") {
        const auto boundary = held(data.at("146"), "amr-06");
        REQUIRE(boundary.review);
        const auto f = after(data.at("149"), boundary, delay("146", "149"));
        const auto next = held(f, "amr-03");
        REQUIRE(next.review);
        CHECK(next.review->until == Clock::time_point{} + 896ms);
        CHECK(next.until + delay("146", "149") <= boundary.until);
        const auto same = held(after(f, next, 200ms), "amr-03");
        REQUIRE(same.review);
        CHECK(same.review->until + 200ms == next.review->until);
        CHECK(plan(after(f, next, 896ms)).detour);

        // Следующее событие MQTT через 196 мс. Меняем только наблюдение выезжающего.
        auto moving = after(f, next, 196ms);
        moving["observations"]["amr-03"] = {{"fresh", true}, {"progress", nullptr},
            {"moving_order", {{"map_version", 10}, {"revision", 3}}}, {"confirmed_exit_edges", 2}};
        const auto driving = held(moving, "amr-03");
        REQUIRE(driving.blocker_order);
        CHECK(driving.until + 196ms <= next.until);
        CHECK_FALSE(direct_open("149", "159")); // n005 уже свободен, но дальше ещё занят n021.
        CHECK(direct_open("149", "175"));

        // После выезда №7 окно её подтверждения не мешает снова оценить №6.
        // Оба варианта допустимости остановки проверяем на тех же резервах.
        auto cleared = after(scene_at("149", "159"), driving, delay("149", "159") - 196ms);
        cleared["observations"]["amr-06"] = {{"fresh", false}, {"progress", nullptr},
            {"moving_order", {{"map_version", 10}, {"revision", 3}}}, {"confirmed_exit_edges", 2}};
        for (const bool stop : {false, true}) {
            for (auto id : {"n005", "n054"})
                cleared["can_wait"][std::to_string(graph.node_index.at(id))] = stop;
            const auto result = plan(cleared);
            CHECK_FALSE(result.detour);
            CHECK(result.granted == stop);
            if (stop) {
                REQUIRE(result.released_nodes > 2);
                const auto nodes = cleared.at("wanted").at("nodes").get<std::vector<std::uint32_t>>();
                CHECK(nodes.at(result.released_nodes - 1) == graph.node_index.at("n054"));
            } else {
                REQUIRE(result.wait);
                CHECK(result.wait->until + delay("149", "159") <= next.until);
            }
        }
    }
    SECTION("11: no handover on a mere reservation or after the review") {
        auto f = data.at("149");
        SECTION("unconfirmed exit") { f["observations"]["amr-03"]["confirmed_exit_edges"] = 1; }
        SECTION("paused") { f["observations"]["amr-03"].erase("departure_state_ms"); }
        SECTION("expired") { f["prior_wait"]["review"]["left_ms"] = 0; }
        SECTION("different attempt") { f["prior_wait"]["base"] = "other"; }
        SECTION("too little time") { f["prior_wait"]["left_ms"] = 100; }
        SECTION("opposing request") {
            f["ready_opposing"] = json::array({
                {{"path", data.at("146").at("ready_opposing").at(0).at("path")}, {"queued", true}},
                {{"path", f.at("gate").at("detour").at("nodes")}, {"queued", false}}});
        }
        REQUIRE(plan(f).detour);
    }
    SECTION("5: keep the earlier inexpensive detour") {
        const auto choice = plan(data.at("295"));
        REQUIRE(choice.detour);
        CHECK(choice.detour->nodes == data.at("295").at("gate").at("detour").at("nodes").get<std::vector<std::uint32_t>>());
    }
}

TEST_CASE("A queued approach leaves a usable exit from the shared point", "[projected-exit][decision-replay]") {
    std::ifstream input(std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_projected_exit.json");
    const auto data = json::parse(input);
    const auto graph = read_map(data.at("map"));
    const auto speed = data.at("map").at("speed").get<double>();
    routing::Router router(graph, speed);
    const GrantWindow window(graph, speed);
    for (const int line : {192, 203, 274, 275, 1135, 1429, 1445, 1447, 1488, 1520}) {
        CAPTURE(line);
        const auto& f = data.at(std::to_string(line));
        const auto owner = f.at("owner").get<std::string>();
        const auto point = f.at("from").get<std::uint32_t>();
        const auto approach = f.at("approach").get<ProtectedRoute>();
        const auto fleet = f.at("occupants").get<std::vector<TrafficOccupant>>();
        const auto held = f.at("held").get<std::vector<ProtectedRoute>>();
        const auto goals = f.at("goals").get<std::vector<std::uint32_t>>();
        std::map<std::string, ProtectedRoute> bases;
        std::vector<TransitPassage> passages;
        std::vector<ParkingContinuation> exits;
        for (const auto& h : held) {
            bases.emplace(h.robot, h);
            if (h.robot == owner) continue;
            const auto edges = f.at("tails").at(h.robot).get<std::vector<std::uint32_t>>();
            for (auto e : edges) passages.push_back({h.robot, e});
            if (!edges.empty() && graph.edges.at(edges.back()).to != h.nodes.back())
                exits.push_back({h.nodes.back(), graph.edges.at(edges.back()).to, false, h.robot});
        }
        // Сначала проверяем подъезд по настоящим резервам. Только потом
        // моделируем остановку второго и пробуем освободить общую точку.
        const auto grant = FixedRouteGate{}.check(graph, fleet, held, approach);
        REQUIRE(grant.granted);
        REQUIRE(grant.released_nodes == approach.nodes.size());
        const ProjectedStop stop{approach.robot, approach.nodes.back()};
        const work_point::DepartureTraffic traffic{fleet, bases, goals, exits};
        const auto old = work_point::departure_with_traffic(graph, router, window, point, owner, traffic, stop);
        CHECK(old.has_value() == f.at("regular").get<bool>());
        const work_point::NearbyExit nearby{passages};
        const auto route = work_point::departure_with_traffic(graph, router, window, point, owner, traffic, stop, &nearby);
        const auto& base = bases.at(approach.robot);
        const auto boundary = window.junction_end(std::span(base.nodes).subspan(base.reached),
            std::span(approach.nodes).subspan(base.nodes.size() - 1), 2, false,
            [&](auto i) { return i == 2 && route.has_value(); });
        // Между 1445 и 1447 №2 освободила n040, но ещё держит n008.
        const bool blocked = line == 1135 || line == 1429 || line == 1445;
        CHECK(boundary == (blocked ? 0 : 2));
        if (blocked) {
            CHECK_FALSE(route); // №10 ещё не может оставить свободный выезд для №4.
            continue;
        }
        REQUIRE(route);
        if (line == 1520) {
            REQUIRE(old); // №9 уже претендует на n071. Остаётся обычный выезд.
            CHECK(route->nodes == old->nodes);
            continue;
        }
        const auto end = graph.node_index.at(f.at("mission") == 10 ? "n071" : "n079");
        CHECK(route->nodes == std::vector<std::uint32_t>{point, window.single_access(point).value(), end});
        // До подтверждения State реальный резерв остаётся на прежнем узле.
        CHECK(base.nodes.back() != stop.node);
        CHECK_FALSE(base.terminal_parking);
        if (line == 275) {
            // Есть дальний выезд, но он не подтверждает команду именно к n079.
            const work_point::NearbyExit exact{passages, end};
            REQUIRE(work_point::departure_with_traffic(graph, router, window, point, owner, traffic, stop, &exact));
            auto changed = passages;
            changed.push_back({approach.robot, route->edges.back()});
            const work_point::NearbyExit taken{changed, end};
            CHECK_FALSE(work_point::departure_with_traffic(graph, router, window, point, owner, traffic, stop, &taken));
        }
    }
}

TEST_CASE("A close merge protects the costly approach before either grant", "[merge-order][decision-replay]") {
    std::ifstream input(std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_merge_order.json");
    const auto data = json::parse(input);
    const auto graph = read_map(data.at("map"));
    const auto speed = data.at("map").at("speed").get<double>();
    TimedDetourPlanner planner(graph, speed);
    routing::Router router(graph, speed);
    const auto& frames = data.at("frames");
    REQUIRE(frames[0].at("at_ms") == frames[1].at("at_ms"));
    REQUIRE(frames[0].at("held") == frames[1].at("held"));

    // Кадры 1125 и 1128. Сначала воспроизводим допуск и длину обеих base.
    std::array<ProtectedRoute, 2> paths;
    std::array<JunctionBid, 2> bids;
    std::array<std::size_t, 2> stops;
    for (std::size_t i = 0; i < 2; ++i) {
        const auto& f = frames[i];
        const auto gate = replay_frame(graph, router, planner, f);
        REQUIRE(gate.granted);
        REQUIRE_FALSE(gate.detour);
        REQUIRE_FALSE(gate.first_approach);
        REQUIRE_FALSE(f.contains("group_stop"));
        auto& p = paths[i];
        f.at("wanted").get_to(p);
        REQUIRE(gate.released_nodes == p.nodes.size());
        const auto count = f.at("window_edges").get<std::size_t>();
        stops[i] = p.reached + count;
        REQUIRE(graph.nodes.at(p.nodes.at(stops[i])).id == "n085");
        bids[i] = junction_bid(planner.grant_window, graph.map_id,
            {std::span(p.nodes).subspan(p.reached, count + 1),
             std::span(p.edges).subspan(p.reached, count), f.at("remaining").get<Time>()},
            {f.at("rank").get<std::uint64_t>(), f.at("wait_ms").get<std::uint64_t>()}, true);
    }
    const auto request = [&](auto i) { return MergeRequest{paths[i], stops[i], bids[i]}; };
    const auto loss = merge_loss(router, request(0));
    REQUIRE(loss);
    CHECK(std::abs(*loss - 38.3303) < 0.001);
    CHECK(merge_loss(router, request(1)) == 0.);
    CHECK(bids[0].stop_at - bids[1].stop_at == 649);
    const auto order = [&] {
        return junction_order(bids, [&](auto a, auto b) {
            return prefer_merge(router, request(a), request(b));
        });
    };
    REQUIRE(junction_order(bids).front() == 1); // Раньше выигрывала №10.
    CHECK(order().front() == 0);               // №8 сохраняет короткий путь.

    // Выбор очереди не разрешает второму ехать по резерву первого.
    auto held = frames[0].at("held").get<std::vector<ProtectedRoute>>();
    auto fleet = frames[0].at("occupants").get<std::vector<TrafficOccupant>>();
    const auto base = [&](int i, std::size_t end) {
        auto p = paths[i];
        p.nodes.resize(end + 1);
        p.edges.resize(end);
        return p;
    };
    auto owner = std::ranges::find(held, paths[0].robot, &ProtectedRoute::robot);
    auto robot = std::ranges::find(fleet, paths[0].robot, &TrafficOccupant::robot);
    REQUIRE(owner != held.end());
    REQUIRE(robot != fleet.end());
    REQUIRE(robot->pose);
    const auto second = base(1, stops[1]);
    const auto can_follow = [&] {
        const auto gate = FixedRouteGate{}.check(graph, fleet, held, second);
        return gate.granted && gate.released_nodes == second.nodes.size();
    };
    *owner = base(0, stops[0]);
    CHECK_FALSE(can_follow());
    // Дальше моделируем два State. Один прогресс миссии не освобождает проезд.
    for (auto k : {stops[0], stops[0] + 1}) {
        *owner = base(0, k);
        owner->reached = k;
        CHECK_FALSE(can_follow());
        const auto& node = graph.nodes.at(owner->nodes.back());
        robot->node = node.id;
        robot->pose = ObservedTrafficPose{node.x, node.y, robot->pose->order, std::uint32_t(2*k)};
        CHECK(can_follow() == (node.id == "n019"));
    }
}

TEST_CASE("Merge preference respects readiness, age and the cost of yielding", "[merge-order]") {
    // A и B сходятся в X, доезжают до Y и продолжают через Z к разным целям.
    Graph g;
    g.nodes.resize(7);
    g.edges = {{"AX",0,2,4}, {"BX",1,2,3.4}, {"XY",2,3,3}, {"YZ",3,4,1},
               {"ZG",4,5,1}, {"ZH",4,6,1}, {"XG",2,5,30}, {"XH",2,6,5}};
    ProtectedRoute a{"a","a","map",1,{0,2,3,4,5},{0,2,3,4}};
    ProtectedRoute b{"b","b","map",1,{1,2,3,4,6},{1,2,3,5}};
    JunctionBid x{"map", {{2,4000}}, 7000, {1,2000}, true};
    JunctionBid y{"map", {{2,3400}}, 6400, {1,0}, true};
    const auto prefer_a = [&] {
        routing::Router router(g, 1.);
        return prefer_merge(router, {b,2,y}, {a,2,x});
    };
    REQUIRE(prefer_a());
    SECTION("blocked exit") { x.can_go_first = false; }
    SECTION("earlier arrival") { y.stop_at = 5900; }
    SECTION("higher score") { ++y.rank.score; }
    SECTION("older peer") { y.rank.wait_ms = 3000; }
    SECTION("different map version") { ++a.version; }
    SECTION("no measured bypass") { g.edges.pop_back(); }
    SECTION("saving only covers the grant and margin") { g.edges[6].length = 15; }
    SECTION("three contenders keep the group decision") {
        std::array bids{x, y, y};
        CHECK(junction_order(bids, [](auto, auto) { FAIL("pair rule for three"); return true; })
              == junction_order(bids));
        return;
    }
    CHECK_FALSE(prefer_a());
}

TEST_CASE("v10 forecasts the next approach after the first grant at n057",
          "[start-forecast][decision-replay]") {
    using namespace assignment;
    const auto number = GENERATE("588", "683", "684");
    CAPTURE(number);
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    std::ifstream original(dir / "v10_ready_assignment.json"), records(dir / "v10_start_forecast.json");
    REQUIRE(original.good());
    REQUIRE(records.good());
    const auto map = json::parse(original).at("map");
    const auto frame = json::parse(records).at(number);
    const auto graph = read_map(map);
    const auto speed = map.at("speed").get<double>();
    routing::Router router(graph, speed);
    GrantWindow window(graph, speed);
    const auto node = [&](const auto& id) { return graph.find_node(id).value(); };
    auto fleet = frame.at("occupants").get<std::vector<TrafficOccupant>>();
    std::map<std::string, ProtectedRoute> held;
    TrafficPassages passages;
    std::vector<ParkingContinuation> exits;
    std::vector<Start> starts{{"amr-02", node("n057")}};
    for (const auto& b : frame.at("held").get<std::vector<ProtectedRoute>>()) {
        // Кадр 683 записан до назначения. В 588 и 684 движение ещё не выдано.
        if (b.robot == "amr-02") {
            REQUIRE(b.nodes == std::vector{node("n057")});
            continue;
        }
        held.emplace(b.robot, b);
        for (auto v : std::span(b.nodes).subspan(b.reached))
            passages.add(graph.map_id, graph.nodes[v].id, b.robot, TrafficPassages::Part::Retained);
        const auto tail = frame.at("claims").at(b.robot).get<std::vector<std::string>>();
        for (const auto& v : tail)
            passages.add(graph.map_id, graph.nodes[node(v)].id, b.robot, TrafficPassages::Part::UnreleasedTail);
        if (!tail.empty()) exits.push_back({b.nodes.back(), node(tail.back()), false, held.at(b.robot).robot});
        if (b.terminal_parking && tail.empty())
            starts.push_back({b.robot, b.nodes.back(), remaining_seconds(b, router)});
    }
    const bool early = std::string_view(number) == "588";
    REQUIRE(starts.size() == (early ? 3 : 2));
    for (auto& o : fleet) if (o.robot == "amr-02") { o.stationary = true; o.has_mission = false; }
    const auto saved = held;
    std::vector<Mission> jobs;
    for (const auto& j : frame.at("assignments")) {
        jobs.push_back(Mission{.id=j.at("id"), .map_id=graph.map_id, .created_at_ms=j.at("at")});
        for (const auto& point : j.at("points")) jobs.back().steps.push_back({point.get<std::string>()});
    }
    std::vector<Mission*> queue;
    for (auto& job : jobs) queue.push_back(&job);
    REQUIRE(queue.at(3)->id == "9");
    const auto can_wait = [&](std::string_view robot, auto v) {
        return passages.can_wait(graph.map_id, graph.nodes[v].id, robot);
    };
    const AssignmentTraffic snapshot(graph, fleet, held);
    const auto head = snapshot.assess(router, "amr-02", node("n057"), graph.arrival_nodes(node("n065")), true);
    REQUIRE(head);
    const auto goals = work_point::remaining_arrival_nodes(graph, queue, "amr-02");
    const work_point::DepartureTraffic state{fleet, held, goals, exits};
    auto local = work_point::follow_up_route(*queue[1], graph, router, window,
        node("n057"), "amr-02", state, [&](auto v) { return can_wait("amr-02", v); });
    REQUIRE(local);
    std::optional<ForecastResult> review;
    ReadyTurns turns;
    turns.overtaken(*queue.front());
    const auto choose = [&] {
        return choose_starts(graph, router, snapshot, std::span(queue).first(starts.size()),
            starts, 1, turns.get(*queue.front()), [&](std::size_t row, std::size_t j) {
                REQUIRE(row == 0);
                return projected_cost(graph, router, snapshot, "amr-02", node("n057"), 0, *queue[j]);
            }, [&](const auto& normal, const auto& other, auto costs) {
                review = review_start(graph, router, window, state,
                    {snapshot, queue, starts, head->route, *local, normal, other, costs}, can_wait);
                return review == ForecastResult::Clear || review == ForecastResult::Following;
            });
    };
    SECTION("preserve the oldest when the forecast is not reliable") {
        CHECK(choose().empty());
        if (early) CHECK(review == ForecastResult::CompetingJob);
        else CHECK_FALSE(review); // Два оставшихся ребра уже дороже выигрыша.
    }
    SECTION("without the competing job a short follow-up is possible") {
        queue.erase(queue.begin() + 3);
        if (!early) starts[1].edge_seconds = 3.4; // Контрольная подстановка.
        CHECK(choose() == std::vector<std::string>{"amr-02"});
        CHECK(review == ForecastResult::Following);

        // Даже на таком же выгодном снимке второго пропуска уже нет.
        turns.keep_next(*queue.front());
        review.reset();
        CHECK(choose().empty());
        CHECK_FALSE(review);
    }
    SECTION("a lower priority move does not take this robot from the protected job") {
        queue[3]->priority = 0;
        starts[1].edge_seconds = 3.4;
        CHECK(choose() == std::vector<std::string>{"amr-02"});
        CHECK(review == ForecastResult::Following);
    }
    SECTION("opposite directions at n051 cannot share the exit") {
        queue.erase(queue.begin() + 3);
        starts[1].edge_seconds = 3.4;
        // Выход через n069 пересекается со встречным подходом к n051.
        local = router.route(node("n057"), graph.arrival_nodes(node("n063")),
            [&](auto, auto to) { return to != node("n017"); });
        REQUIRE(local);
        REQUIRE(local->nodes.at(2) == node("n069"));
        CHECK(choose().empty());
        CHECK(review == ForecastResult::NoApproach);
    }
    SECTION("a peer needs the stopping point") {
        queue.erase(queue.begin() + 3);
        starts[1].edge_seconds = 3.4;
        passages.add(graph.map_id, "n069", "peer", TrafficPassages::Part::Retained);
        CHECK(choose().empty());
        CHECK(review == ForecastResult::NoApproach);
    }
    CHECK(held == saved);
}

TEST_CASE("v10 compares a local start with the protected job near frame 612",
          "[ready-allocation][decision-replay]") {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_ready_assignment.json";
    std::ifstream input(file);
    REQUIRE(input.good());
    const auto saved = json::parse(input);
    const auto graph = read_map(saved.at("map"));
    const auto speed = saved.at("map").at("speed").get<double>();
    routing::Router router(graph, speed);
    const GrantWindow window(graph, speed);
    const auto node = [&](const std::string& id) { return graph.find_node(id).value(); };
    auto fleet = saved.at("occupants").get<std::vector<TrafficOccupant>>();
    std::map<std::string, ProtectedRoute> held;
    for (const auto& base : saved.at("held").get<std::vector<ProtectedRoute>>())
        held.emplace(base.robot, base);

    // Запись на 158 мс позже назначения. Возвращаем только AMR 02
    // в IDLE на n057. Сохраняем позиции и уже выданные base соседей.
    REQUIRE(held.at("amr-02").nodes == std::vector{node("n057")});
    held.erase("amr-02");
    for (auto& o : fleet) if (o.robot == "amr-02") {
        o.has_mission = false;
        o.stationary = true;
    }
    Mission old{.id="8", .map_id=graph.map_id, .steps={{"n065"}, {"n068"}}, .created_at_ms=303};
    Mission local{.id="1", .map_id=graph.map_id, .steps={{"n057"}, {"n063"}}, .created_at_ms=361};
    Mission next{.id="2", .map_id=graph.map_id, .steps={{"n060"}, {"n065"}}, .created_at_ms=408};
    std::array jobs{&old, &local, &next};
    std::vector<assignment::Start> starts{{"amr-02", node("n057")}};
    for (const auto* robot : {"amr-04", "amr-06"}) {
        const auto& base = held.at(robot);
        REQUIRE(base.terminal_parking);
        REQUIRE(base.reached + 2 == base.nodes.size());
        starts.push_back({robot, base.nodes.back(), router.path_seconds(std::span(base.edges).last(1))});
    }
    const auto departure = [&] {
        std::vector<std::uint32_t> goals;
        for (auto id : {"n064","n059","n066","n058","n060","n061","n065","n068","n062"})
            goals.push_back(node(id));
        std::vector<ParkingContinuation> exits;
        for (const auto& [robot, goal] : {std::pair{"amr-01","n064"}, {"amr-03","n066"}, {"amr-05","n060"}})
            exits.push_back({held.at(robot).nodes.back(), node(goal), false, robot});
        return work_point::follow_up_route(local, graph, router, window, node("n057"), "amr-02",
                                           {fleet, held, goals, exits});
    };
    REQUIRE(departure());
    const AssignmentTraffic snapshot(graph, fleet, held);
    const auto select = [&](assignment::Turn turn) {
        return assignment::choose_starts(graph, router, snapshot, jobs, starts, 1, turn,
            [&](std::size_t row, std::size_t j) {
                REQUIRE(row == 0); // прогноз не проходит путь назначения IDLE
                return assignment::projected_cost(graph, router, snapshot,
                    starts[row].robot, starts[row].node, 0, *jobs[j]);
            });
    };
    using assignment::Turn;
    SECTION("only the robot already there gets a job") {
        CHECK(select(Turn::Protected) == std::vector<std::string>{"amr-02"});
        CHECK(select(Turn::Next).empty());
        CHECK_FALSE(assignment::projected_cost(graph, router, snapshot, "amr-06", node("n061"), 0, old));
    }
    SECTION("AMR 04 cannot be promised a new job if the final edge is too slow") {
        starts[1].edge_seconds = 20;
        CHECK(select(Turn::Protected).empty());
    }
    SECTION("a competing local job at n058 changes the price") {
        // Если вместо №2 готова №9, нельзя терять второй старт на месте.
        next.steps = {{"n058"}, {"n064"}};
        CHECK(select(Turn::Protected).empty());
    }
    SECTION("a new occupant blocks the only exit on recheck") {
        fleet.push_back({"parked", graph.map_id, "n051", true, false, 0.55});
        CHECK_FALSE(departure());
    }
    SECTION("priority and manual requests are boundaries") {
        next.priority = 0;
        CHECK(select(Turn::Protected).empty());
        next.priority = old.priority;
        local.requested_robot_id = "amr-02";
        CHECK(select(Turn::Protected).empty());
    }
}

TEST_CASE("v10 preserves a departure for mission 10 when mission 4 approaches",
          "[joint-base][joint-base-limit][joint-grant][decision-replay]") {
    std::ifstream input(std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_joint_base.json");
    REQUIRE(input.good());
    const auto data = json::parse(input);
    const auto& frames = data.at("frames");
    const auto graph = read_map(data.at("map"));
    const auto speed = data.at("map").at("speed").get<double>();
    routing::Router router(graph, speed);
    const GrantWindow window(graph, speed);
    const auto& before = frames.at("1775").at("held");
    const auto& after = frames.at("1778").at("held");
    const auto ten = after.at("amr-03").get<ProtectedRoute>();
    auto four = after.at("amr-01").get<ProtectedRoute>();
    const auto node = [&](const char* id) { return graph.find_node(id).value(); };
    const JointBaseIssue blocked{JointBaseIssue::NoExit, ten.robot};

    // Маршрут второго шага №10 взят из кадра 2064. Проверяем полный выезд.
    std::array exits{RequiredDeparture{ten.key, data.at("departure").get<ProtectedRoute>(),
                                       true, {window, {}, {}, {}}}};
    const auto check = [&](const char* number, std::span<const ProtectedRoute> extensions) {
        const auto& f = frames.at(number);
        const auto held = f.at("held").get<std::map<std::string, ProtectedRoute>>();
        const auto fleet = f.at("occupants").get<std::vector<TrafficOccupant>>();
        return joint_base_issue(graph, router, fleet, held, extensions, exits);
    };

    REQUIRE(before.at("amr-05") == after.at("amr-05"));
    REQUIRE(before.at("amr-05").get<ProtectedRoute>().nodes.back() == node("n071"));
    REQUIRE(before.at("amr-01").get<ProtectedRoute>().nodes.back() == node("n018"));
    REQUIRE(four.nodes.back() == node("n050"));
    REQUIRE(ten.nodes.back() == node("n059"));

    // №1 уже получила n071. При ожидании №4 на n018 есть другой выход.
    CHECK_FALSE(check("1775", std::array{ten}));
    exits[0].allow_detour = false;
    CHECK(check("1775", std::array{ten}) == blocked);
    exits[0].allow_detour = true;

    // Проверяем оба порядка подачи и фактическую пару резервов.
    CHECK(check("1775", std::array{ten, four}) == blocked);
    CHECK(check("1775", std::array{four, ten}) == blocked);
    CHECK(check("1778", {}) == blocked);

    // У №1 остаётся n071. Даже если разрешить остановку в n007,
    // №4 должна сохранить выезд №10 через n050 и n007.
    using Bases = std::map<std::string, ProtectedRoute>;
    const auto held = before.get<Bases>();
    const auto fleet = frames.at("1775").at("occupants").get<std::vector<TrafficOccupant>>();
    const auto allow = [](std::size_t) { return true; };
    const auto choose = [&] {
        return longest_safe_base(graph, router, fleet, held, std::array{ten}, four, exits, allow);
    };
    const auto wait = choose();
    REQUIRE(wait);
    CHECK(wait->nodes == held.at(four.robot).nodes);
    CHECK(wait->nodes.back() == node("n018"));
    // Как в MissionRunner. №10 уже заняла место в очереди до отправки в dispatch.
    auto reserved = held;
    reserved.at(ten.robot) = ten;
    std::vector<std::string> guards;
    auto request = four;
    CHECK_FALSE(fit_joint_grant(graph, router, fleet, reserved, exits, request, allow, guards));
    CHECK(guards.empty());
    CHECK(request.nodes == four.nodes); // Отказ не меняет ни заявку, ни резерв.
    CHECK(reserved.at(four.robot).nodes.back() == node("n018"));
    CHECK(reserved.at("amr-05").nodes.back() == node("n071"));
    exits[0].allow_detour = false;
    CHECK_FALSE(choose()); // Без обходного выезда даже ожидание №4 не спасает группу.
    exits[0].allow_detour = true;
    CHECK_FALSE(longest_safe_base(graph, router, fleet, after.get<Bases>(), {}, four, exits, allow));

    // В записи №4 уже прошла n007. При ожидании в n018 ей ещё нужно
    // занять n007. В 1952 этот узел нужен выезду №10 через n012.
    const auto start = std::ranges::find(fleet, four.robot, &TrafficOccupant::robot);
    REQUIRE(start != fleet.end());
    const auto replay = [&](const char* number, const char* expected) {
        CAPTURE(number);
        auto bases = frames.at(number).at("held").get<Bases>();
        auto robots = frames.at(number).at("occupants").get<std::vector<TrafficOccupant>>();
        // Меняем только №4. Состояние всех соседей берём из указанного кадра.
        bases.at(four.robot) = held.at(four.robot);
        const auto current = std::ranges::find(robots, four.robot, &TrafficOccupant::robot);
        REQUIRE(current != robots.end());
        *current = *start;
        const auto result = longest_safe_base(graph, router, robots, bases, {}, four, exits, allow);
        REQUIRE(result);
        CHECK(result->nodes.back() == node(expected));
        auto proposal = four;
        const bool go = node(expected) != node("n018");
        std::vector<std::string> protected_keys;
        REQUIRE(fit_joint_grant(graph, router, robots, bases, exits, proposal, allow, protected_keys) == go);
        if (go) {
            CHECK(protected_keys == std::vector{ten.key});
            bases.at(four.robot) = proposal;
            CHECK(joint_grant_clear(graph, router, robots, bases, exits, protected_keys));
        }
    };
    replay("1951", "n018");
    replay("1952", "n018");
    replay("1995", "n018");
    replay("1996", "n050"); // Через n019 можно выехать без n007.

    four.nodes.pop_back();
    four.edges.pop_back();
    REQUIRE(four.nodes.back() == node("n007"));
    CHECK(check("1775", std::array{ten, four}) == blocked);

    // После подтверждения n085 у №2 появился другой выход через n012.
    CHECK(check("1951", {}) == blocked);
    CHECK_FALSE(check("1952", {}));

    // Нельзя открыть выезд за счёт отмены уже выданного участка №1.
    auto one = before.at("amr-05").get<ProtectedRoute>();
    one.nodes.pop_back();
    one.edges.pop_back();
    CHECK(check("1775", std::array{one, ten}) == JointBaseIssue{JointBaseIssue::Invalid, one.robot});
}

TEST_CASE("Recovery cannot reserve the last exit after an independent mission finishes",
          "[joint-recovery][joint-grant][decision-replay]") {
    std::ifstream input(std::filesystem::path(__FILE__).parent_path() / "fixtures/recovery_joint_base.json");
    REQUIRE(input.good());
    const auto data = json::parse(input);
    const auto g = read_map(data.at("map"));
    routing::Router router(g, 1);
    const GrantWindow window(g, 1);
    const auto node = [&](const char* id) { return g.node_index.at(id); };
    const auto edge = [&](const char* id) { return g.edge_index.at(id); };
    // После P надо выйти через J. До G можно доехать через X или Y.
    const ProtectedRoute next{"amr-01", "visit/0/s1", g.map_id, g.version,
        {node("P"), node("J"), node("X"), node("G")}, {edge("P_J"), edge("J_X"), edge("X_G")}};
    const std::array parked{node("V")};
    const std::array exits{RequiredDeparture{"visit/0/s0", next, true, {window, parked, {}, {}}}};

    REQUIRE(data.at("cases").size() == 2);
    for (const auto& frame : data.at("cases")) {
        CAPTURE(frame.at("before_ms"), frame.at("after_ms"));
        // Последний резерв B до ошибки и позиции соседей после завершения U → V.
        auto held = frame.at("held").get<std::map<std::string, ProtectedRoute>>();
        auto fleet = frame.at("occupants").get<std::vector<TrafficOccupant>>();
        auto grant = frame.at("grant").get<ProtectedRoute>();
        const auto& base = held.at(grant.robot);
        REQUIRE(base.nodes == std::vector{node("B")});
        REQUIRE(grant.nodes == std::vector{node("B"), node("Y"), node("Z")});
        const auto fit = [&](auto& keys) {
            return fit_joint_grant(g, router, fleet, held, exits, grant, {}, keys);
        };
        const auto crossing = [&] {
            return window.junction_end(base.nodes, grant.nodes, 2, true,
                [](auto i) { return i == 2; }) == 2;
        };
        REQUIRE(crossing()); // Сам перекрёсток доступен. X ещё занят.
        CHECK_FALSE(admit_joint_grant(GrantKind::Extension, fit, crossing));
        CHECK_FALSE(admit_joint_grant(GrantKind::Recovery, fit, crossing));
        CHECK(base.nodes == std::vector{node("B")});

        // Одного изменения индекса недостаточно. Ждём State для того же заказа.
        held.at("amr-03").reached = 2;
        CHECK_FALSE(admit_joint_grant(GrantKind::Recovery, fit, crossing));
        const auto left = std::ranges::find(fleet, "amr-03", &TrafficOccupant::robot);
        REQUIRE(left != fleet.end());
        const auto& s = g.nodes.at(node("S"));
        left->node = "S";
        left->pose = ObservedTrafficPose{s.x, s.y, "left-s0", 4};
        left->stationary = true;
        const auto keys = admit_joint_grant(GrantKind::Recovery, fit, crossing);
        REQUIRE(keys);
        REQUIRE(*keys == std::vector<std::string>{"visit/0/s0"});
        held.at(grant.robot) = grant;
        CHECK(joint_grant_clear(g, router, fleet, held, exits, *keys));
        // Пока БД писала команду, X занял другой робот. Отправку откладываем.
        fleet.push_back({"neighbor", g.map_id, "X", true, false, 0.55});
        CHECK_FALSE(joint_grant_clear(g, router, fleet, held, exits, *keys));
    }
}

TEST_CASE("A pocket and a shared destination need different route checks",
          "[route-return][decision-replay]") {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_route_return.json";
    const auto data = json::parse(std::ifstream(file));
    const auto graph = read_map(data.at("map"));
    const auto speed = data.at("map").at("speed").get<double>();
    routing::Router router(graph, speed);
    TimedDetourPlanner planner(graph, speed);
    const auto node = [&](const char* id) { return graph.node_index.at(id); };
    const auto sample = GENERATE("nine", "eight");
    const auto& f = data.at(sample);
    auto wanted = f.at("wanted").get<ProtectedRoute>();
    auto held = f.at("held").get<std::vector<ProtectedRoute>>();
    auto fleet = f.at("occupants").get<std::vector<TrafficOccupant>>();
    TrafficPassages claims;
    for (const auto& r : held) {
        for (auto v : std::span(r.nodes).subspan(r.reached))
            claims.add(r.map, graph.nodes[v].id, r.robot, TrafficPassages::Part::Retained);
        for (const auto& v : f.at("claims").at(r.robot))
            claims.add(r.map, v.get_ref<const std::string&>(), r.robot, TrafficPassages::Part::UnreleasedTail);
    }
    const auto allowed = [&](auto v) { return claims.can_wait(graph.map_id, graph.nodes[v].id, wanted.robot); };
    if (std::string_view(sample) == "nine") {
        // №9. Возвращаем AMR 04 к назначению на n058. Сохраняем соседей из кадра 756.
        std::map<std::string, ProtectedRoute> others;
        std::vector<ParkingContinuation> exits;
        for (const auto& r : held) if (r.robot != wanted.robot) {
            others.emplace(r.robot, r);
            const auto& tail = f.at("claims").at(r.robot);
            if (!tail.empty())
                exits.push_back({r.nodes.back(), graph.node_index.at(tail.back().get<std::string>()), false, r.robot});
        }
        auto me = std::ranges::find(fleet, wanted.robot, &TrafficOccupant::robot);
        REQUIRE(me != fleet.end());
        me->stationary = true;
        me->has_mission = false;
        Mission job{.id="job", .map_id=graph.map_id, .steps={{"n058"}, {"n064"}}};
        std::vector<std::uint32_t> goals;
        for (auto id : {"n057","n063","n060","n065","n064","n059","n066","n068","n062"})
            goals.push_back(node(id));
        const auto plan = [&] {
            return work_point::follow_up_route(job, graph, router, planner.grant_window,
                node("n058"), wanted.robot, {fleet, others, goals, exits}, allowed);
        };
        SECTION("prefer the direct approach on the original snapshot") {
            const auto direct = router.route(node("n058"), graph.arrival_nodes(node("n064")));
            const auto path = plan();
            REQUIRE(direct);
            REQUIRE(path);
            CHECK(path->edges == direct->edges);
            CHECK(path->nodes.at(2) == node("n069"));
            CHECK(path->seconds < router.path_seconds(wanted.edges));
        }
        // Для проверки кармана закрываем место ожидания на коротком пути.
        // Остальные резервы и исходные проверки объезда сохраняем.
        SECTION("remove only the excursion into the temporary pocket") {
            claims.add(graph.map_id, "n069", "peer", TrafficPassages::Part::UnreleasedTail);
            auto expected = wanted.nodes;
            const auto pocket = std::ranges::find(expected, node("n067"));
            REQUIRE(expected.end() - pocket >= 2);
            expected.erase(pocket, pocket + 2);
            const auto path = plan();
            REQUIRE(path);
            CHECK(path->nodes == expected);
            CHECK(path->edges.size() + 1 == path->nodes.size());
            CHECK(path->seconds == router.path_seconds(path->edges));
            CHECK(path->seconds < router.path_seconds(wanted.edges));
            for (std::size_t i = 0; i < path->edges.size(); ++i) {
                CHECK(graph.edges.at(path->edges[i]).from == path->nodes[i]);
                CHECK(graph.edges.at(path->edges[i]).to == path->nodes[i + 1]);
            }
        }
        SECTION("if no earlier stop is safe the pocket remains necessary") {
            claims.add(graph.map_id, "n069", "peer", TrafficPassages::Part::UnreleasedTail);
            for (auto v : wanted.nodes) if (v != node("n067"))
                claims.add(graph.map_id, graph.nodes[v].id, "peer", TrafficPassages::Part::Retained);
            const auto path = plan();
            REQUIRE(path);
            CHECK(path->nodes == wanted.nodes);
        }
        SECTION("keep required actions out of this shortcut") {
            job.steps[1].actions.push_back({{"actionType", "inspect"}});
            CHECK_FALSE(plan());
        }
        SECTION("n067 can itself be the goal") {
            job.steps[1].node_id = "n067";
            const auto path = plan();
            REQUIRE(path);
            CHECK(path->nodes.back() == node("n067"));
        }
        return;
    }
    // №8. На n071 не даём новый срок после смены заказа AMR 01.
    const auto turn = replay_frame(graph, router, planner, data.at("turn"), false);
    REQUIRE(turn.detour);
    CHECK_FALSE(turn.wait);
    CHECK(turn.detour->nodes.at(1) == node("n009"));
    auto me = std::ranges::find(held, wanted.robot, &ProtectedRoute::robot);
    REQUIRE(me != held.end());
    REQUIRE(me->nodes.back() == node("n082"));
    auto leader = std::ranges::find(held, "amr-06", &ProtectedRoute::robot);
    REQUIRE(leader != held.end());
    auto motion = read_motion(f, *leader);
    bool stopped = false, opposing = false;
    std::optional<std::uint32_t> blocked;
    DetourTiming timing{planner, [&](const auto& r) {
        return r.robot == leader->robot ? motion : DetourObservation{};
    }, {}};
    timing.ready_opposing = [&](auto) { return opposing; };
    timing.fork.emplace(router, [&](auto v, bool final) {
        if (v == blocked || final) return false;
        // №2 должен сохранить выезд из общей цели при обеих остановках №8.
        std::map<std::string, ProtectedRoute> bases;
        std::vector<TransitPassage> roads;
        for (const auto& r : held) {
            bases.emplace(r.robot, r);
            if (r.robot == leader->robot) continue;
            const auto& route = r.robot == wanted.robot ? wanted : r;
            for (auto e : std::span(route.edges).subspan(route.reached)) roads.push_back({r.robot, e});
        }
        const work_point::NearbyExit nearby{roads};
        const std::array goals{node("n058"), node("n059"), node("n062"), node("n065"), node("n068")};
        const std::array exits{ParkingContinuation{me->nodes.back(), node("n065"), false, me->robot}};
        return work_point::departure_with_traffic(graph, router, planner.grant_window, node("n065"),
            leader->robot, {fleet, bases, goals, exits}, ProjectedStop{me->robot, v}, &nearby).has_value();
    });
    const auto check = [&] {
        return FixedRouteGate{}.plan_extension(graph, fleet, held, wanted, allowed,
            stopped ? &router : nullptr, &timing, false, &planner.grant_window,
            false, {}, stopped);
    };
    SECTION("frame 1658: review before n081, replace only at the confirmed boundary") {
        auto rolling = check();
        CHECK(rolling.review_at_fork);
        CHECK_FALSE(rolling.detour);
        // Следующий State AMR 06 из MQTT. Он уже прошёл n042.
        SECTION("leader at n019") {
            ++leader->reached;
            REQUIRE(leader->nodes.at(leader->reached) == node("n019"));
            auto peer = std::ranges::find(fleet, leader->robot, &TrafficOccupant::robot);
            REQUIRE(peer != fleet.end());
            peer->node = "n019";
            const auto& at = graph.nodes[node("n019")];
            REQUIRE(peer->pose);
            peer->pose->x = at.x;
            peer->pose->y = at.y;
            peer->pose->sequence = 2 * leader->reached;
            motion.confirmed_exit_edges = 1;
            motion.progress.reset();
        }
        SECTION("same confirmed lead at n042") {}
        // Остановка AMR 05 у конца base моделируется. В заезде он уже получил n080.
        stopped = true;
        me->reached = wanted.reached = me->edges.size();
        auto robot = std::ranges::find(fleet, wanted.robot, &TrafficOccupant::robot);
        REQUIRE(robot != fleet.end());
        robot->stationary = true;
        robot->node = "n082";
        robot->pose.reset();
        const auto next = check();
        REQUIRE(next.detour);
        REQUIRE(next.shorter_tail);
        CHECK(next.detour->nodes.at(2) == node("n045"));
        CHECK(next.detour->nodes.back() == node("n065"));
        REQUIRE(next.released_nodes > me->nodes.size());
        CHECK(next.detour->nodes.at(next.released_nodes - me->nodes.size()) == node("n044"));
        const auto margin = (DetourTiming::max_exit_wait + DetourTiming::limits.release_margin) / 1000.0;
        CHECK(next.detour->seconds + margin < router.path_seconds(std::span(wanted.edges).subspan(me->reached)));
    }
    SECTION("an unconfirmed or unsafe branch keeps the current plan") {
        SECTION("missing State") { motion.moving_order.reset(); }
        SECTION("stale State") { motion.fresh = false; }
        SECTION("only one edge confirmed") { motion.confirmed_exit_edges = 1; }
        SECTION("wrong map version") { ++motion.moving_order->map_version; }
        SECTION("leader can still change its destination") { leader->terminal_parking = false; }
        SECTION("opposing arrival") { opposing = true; }
        SECTION("no stop before the junction") { blocked = node("n082"); }
        SECTION("no exit after the junction") { blocked = node("n044"); }
        SECTION("parked robot on the shorter path") {
            fleet.push_back({"parked", graph.map_id, "n044", true, false, 0.55});
        }
        const auto result = check();
        CHECK_FALSE(result.review_at_fork);
        CHECK_FALSE(result.detour);
    }
}

TEST_CASE("A shared destination remains reachable after the first robot clears it",
          "[pocket-exit][decision-replay]") {
    std::ifstream input(std::filesystem::path(__FILE__).parent_path() / "fixtures/pocket_exit.json");
    REQUIRE(input.good());
    const auto saved = json::parse(input);
    const auto graph = read_map(saved.at("map"));
    const auto speed = saved.at("map").at("speed").get<double>();
    const TimedDetourPlanner planner(graph, speed);
    routing::Router router(graph, speed);
    const auto& window = planner.grant_window;
    const auto p = graph.node_index.at("P"), k = graph.node_index.at("K");

    // Первый кадр — AMR 02 ещё едет к D. Последний — он уже ждёт в F.
    REQUIRE(saved.at("frames").size() == 2);
    for (const auto& frame : saved.at("frames")) {
        CAPTURE(frame.at("at_ms"));
        const auto gate = replay_frame(graph, router, planner, frame);
        REQUIRE(frame.at("window_edges") == 0);
        REQUIRE(frame.at("opposing").empty());
        auto grant = frame.at("wanted").get<ProtectedRoute>();
        const auto held = frame.at("held").get<std::vector<ProtectedRoute>>();
        const auto fleet = frame.at("occupants").get<std::vector<TrafficOccupant>>();
        const std::array exits{ParkingContinuation{held.at(1).nodes.back(), p}};
        REQUIRE(parking_blocks_exit(router, p, {}, exits));
        REQUIRE_FALSE(parking_blocks_exit(router, k, {}, exits));

        const auto clear = std::max(gate.released_nodes, gate.free_nodes) - held.at(0).nodes.size();
        const auto pass = window.through_passage(grant.nodes, clear, [](auto) { return false; },
            [&](std::size_t i) {
                const auto v = grant.nodes[i];
                return frame.at("can_wait").at(std::to_string(v)).get<bool>() &&
                    !parking_blocks_exit(router, v, {}, exits);
            });
        REQUIRE(pass);
        REQUIRE(pass->end == 4);
        grant.nodes.resize(pass->end + 1);
        grant.edges.resize(pass->end);
        REQUIRE(grant.nodes.back() == k);
        CHECK(FixedRouteGate{}.check(graph, fleet, held, grant).granted);

        // Перепроверяем только конечную точку выбранной base, как в queue_extension.
        CHECK(window.junction_end(held.at(0).nodes, grant.nodes, pass->end, false,
            [&](auto i) { return i == pass->end; }, pass->edges) == pass->end);
        auto updated = frame;
        updated["through_passage"] = true;
        updated["shared_edges"] = pass->edges.to_ullong();
        updated["parking"]["4"] = true;
        updated["window_edges"] = pass->end;
        replay_frame(graph, router, planner, updated);
    }
}

TEST_CASE("The short route of mission nine has a usable first grant",
          "[partial-route][decision-replay]") {
    // v10, wsl-v10-pocket-exit-20261219-094438. Карта та же, снимки новые.
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto data = json::parse(std::ifstream(dir / "v10_route_return.json"));
    const auto frames = json::parse(std::ifstream(dir / "v10_partial_route.json"));
    const auto g = read_map(data.at("map"));
    const auto speed = data.at("map").at("speed").get<double>();
    routing::Router router(g, speed);
    GrantWindow window(g, speed);
    const auto node = [&](const char* id) { return g.node_index.at(id); };
    const auto start = node("n058");
    const std::string us = "amr-04";
    Mission job{.id="job", .map_id=g.map_id, .steps={{"n058"},{"n064"}}};
    const auto direct = router.route(start, g.arrival_nodes(node("n064")));
    REQUIRE(direct);
    std::vector<std::uint32_t> goals;
    for (auto id : {"n057","n063","n060","n065","n064","n059","n066","n068","n062"})
        goals.push_back(node(id));

    const auto i = GENERATE(0, 1, 2, 3);
    const auto& f = frames.at(i);
    CAPTURE(f.at("fn"), f.at("t"));
    // На поздних кадрах повторяем только выбор до назначения. Соседей не меняем.
    auto fleet = f.at("occupants").get<std::vector<TrafficOccupant>>();
    const auto me = std::ranges::find(fleet, us, &TrafficOccupant::robot);
    REQUIRE(me != fleet.end());
    REQUIRE(me->node == "n058");
    me->stationary = true;
    me->has_mission = false;
    auto bases = f.at("held").get<std::vector<ProtectedRoute>>();
    std::erase_if(bases, [&](const auto& r) { return r.robot == us; });
    std::map<std::string, ProtectedRoute> others;
    std::vector<ParkingContinuation> exits;
    TrafficPassages claims;
    for (const auto& r : bases) {
        others.emplace(r.robot, r);
        const auto& tail = f.at("claims").at(r.robot);
        for (auto v : std::span(r.nodes).subspan(r.reached))
            claims.add(g.map_id, g.nodes[v].id, r.robot, TrafficPassages::Part::Retained);
        for (const auto& id : tail)
            claims.add(g.map_id, id.get_ref<const std::string&>(), r.robot, TrafficPassages::Part::UnreleasedTail);
        if (!tail.empty()) exits.push_back({r.nodes.back(), g.node_index.at(tail.back().get<std::string>()), false, r.robot});
    }
    const auto allowed = [&](auto v) { return claims.can_wait(g.map_id, g.nodes[v].id, us); };
    const auto path = work_point::follow_up_route(job, g, router, window, start, us,
        {fleet, others, goals, exits}, allowed);
    REQUIRE(path);
    REQUIRE(path->edges == direct->edges);
    REQUIRE(path->nodes == direct->nodes);
    CHECK(path->seconds == router.path_seconds(path->edges));

    // Проверяем отдельно разрешение движения. Весь маршрут до n064 ещё занят.
    ProtectedRoute wanted{us,"job/0/s1",g.map_id,g.version,path->nodes,path->edges,0};
    bases.push_back({us,wanted.key,g.map_id,g.version,{start},{},0});
    const auto safe = [&](auto v) { return !std::ranges::contains(goals, v) && allowed(v); };
    // Как в кадре 753, до первого State нового шага разрешён только старт.
    const auto pending = FixedRouteGate{}.plan_extension(g, fleet, bases, wanted, safe, nullptr,
        nullptr, true, &window, true, [](auto) { return false; });
    CHECK_FALSE(pending.granted);
    CHECK(pending.released_nodes == 1);
    // После State повторно проверяем физические резервы того же снимка.
    const auto gate = FixedRouteGate{}.plan_extension(g, fleet, bases, wanted, safe, &router,
        nullptr, false, &window, true, [](auto) { return false; });
    REQUIRE(gate.granted);
    REQUIRE_FALSE(gate.detour);
    REQUIRE(gate.free_nodes < wanted.nodes.size());
    CHECK(g.nodes.at(wanted.nodes.at(gate.free_nodes)).id == (f.at("fn") == 749 ? "n017" : "n084"));
    const auto end = window.junction_end(bases.back().nodes, wanted.nodes, gate.released_nodes - 1,
        true, [&](auto index) { return safe(wanted.nodes[index]); });
    REQUIRE(end == 2);
    wanted.nodes.resize(*end + 1);
    wanted.edges.resize(*end);
    CHECK(wanted.nodes == std::vector{start, node("n070"), node("n069")});
    CHECK(FixedRouteGate{}.check(g, fleet, bases, wanted).granted);
}

TEST_CASE("A free opposing exit can overlap a confirmed departure", "[group-order][decision-replay]") {
    using namespace std::chrono_literals;
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto map = json::parse(std::ifstream(dir / "v10_route_return.json")).at("map");
    const auto graph = read_map(map);
    const auto speed = map.at("speed").get<double>();
    TimedDetourPlanner planner(graph, speed);
    routing::Router router(graph, speed);
    // Кадр 1227. №8 уже едет к n054. №2 только запросила путь от n071.
    auto f = json::parse(std::ifstream(dir / "v10_group_order.json"));
    const auto plan = [&] { return replay_frame(graph, router, planner, f, false); };
    const auto prior = read_detour_wait(f, Clock::time_point{});
    REQUIRE(prior);
    REQUIRE(prior->until == Clock::time_point{} + 27'300ms);
    REQUIRE(f.at("gate").at("detour").at("seconds").get<double>() > 113);

    SECTION("let the queue clear without extending either base") {
        const auto choice = plan();
        INFO(choice.reason);
        REQUIRE_FALSE(choice.detour);
        REQUIRE_FALSE(choice.granted);
        CHECK(choice.released_nodes == 5);
        REQUIRE(choice.wait);
        CHECK(choice.wait->until == prior->until);
        CHECK(choice.wait->blocker_order == prior->blocker_order);
        REQUIRE(choice.wait->queue);
        CHECK(choice.wait->parallel_exit);
        const auto& q = *choice.wait->queue;
        CHECK(q.delay == 21'707);
        const auto self = f.at("wanted").get<ProtectedRoute>();
        const auto via = f.at("gate").at("detour").at("edges").get<std::vector<std::uint32_t>>();
        const auto& window = planner.grant_window;
        const auto costs = compare_exit_orders(graph, window, self, q, 19'974,
                                               window.remaining_time(via, {0, 1.0}));
        REQUIRE(costs);
        CHECK(costs->direct_first.finish == 74'248);
        CHECK(costs->queue_first.finish == 53'774);
        CHECK(costs->queue_first.wait == 21'707);
        CHECK(costs->detour.finish == 113'359);
        CHECK(costs->prefer_queue());
        // Если объезд быстрее, прежняя очередность больше не выгодна.
        const auto cheap = compare_exit_orders(graph, planner.grant_window, self, q, 19'974, 50'000);
        REQUIRE(cheap);
        CHECK_FALSE(cheap->prefer_queue());
        CHECK(graph.nodes.at(graph.edges.at(q.members.at("amr-06").edges.back()).to).id == "n069");
        // Следующий такт не открывает ещё одно окно ожидания.
        f["prior_wait"] = replay::wait_record(&*choice.wait, Clock::time_point{} + 10s);
        const auto next = plan();
        REQUIRE(next.wait);
        CHECK(next.wait->until == prior->until - 10s);
        CHECK_FALSE(next.granted);
        f["prior_wait"] = replay::wait_record(&*choice.wait, prior->until);
        CHECK(plan().detour);
    }
    SECTION("both exits must fit the original deadline") {
        f["prior_wait"]["left_ms"] = 21'708;
        REQUIRE(plan().wait);
        f["prior_wait"]["left_ms"] = 21'707;
        CHECK(plan().detour);
    }
    SECTION("a third robot occupies the exit at n069") {
        const auto initial = plan();
        REQUIRE(initial.wait);
        const auto exit = graph.node_index.at("n069");
        for (auto& base : f["held"])
            if (base.at("robot") == "amr-03") base["nodes"] = {exit};
        for (auto& robot : f["occupants"])
            if (robot.at("robot") == "amr-03") {
                robot["node"] = "n069";
                robot.erase("pose");
            }
        CHECK(plan().detour);
        // Выезд закрыли уже ПОСЛЕ выбора очередности. Срок ещё не истёк.
        f["prior_wait"] = replay::wait_record(&*initial.wait, Clock::time_point{} + 1s);
        CHECK(plan().detour);
    }
    SECTION("a different robot blocks the exit with its footprint") {
        const auto& stop = graph.nodes.at(graph.node_index.at("n069"));
        for (auto& robot : f["occupants"])
            if (robot.at("robot") == "amr-03") {
                robot["pose"]["x"] = stop.x;
                robot["pose"]["y"] = stop.y;
            }
        CHECK(plan().detour);
    }
    SECTION("the leader has not confirmed the last edge of its exit") {
        f["observations"][prior->blocker]["confirmed_exit_edges"] = 4;
        CHECK(plan().detour);
    }
    SECTION("a second request has no independent way out") {
        auto peer = f["queue_paths"][0];
        peer["robot"] = "amr-03";
        f["queue_paths"].push_back(peer);
        CHECK(plan().detour);
    }
    SECTION("the opposing request no longer matches the issued base") {
        f["queue_paths"][0]["key"] = "another-step";
        CHECK(plan().detour);
    }
    SECTION("the leader has stopped") {
        f["observations"][prior->blocker] = {{"fresh", false}, {"progress", nullptr}};
        CHECK(plan().detour);
    }
}

TEST_CASE("Only the leader can overlap the opposing queue", "[group-order][decision-replay]") {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures" / "queued_exit_handoff.json";
    const auto data = json::parse(std::ifstream(file)).at("multi");
    const auto graph = read_map(data.at("map"));
    const GrantWindow window(graph, data.at("map").at("speed").get<double>());
    const auto self = data.at("wanted").get<ProtectedRoute>();
    std::vector<ReadyPassage> peers;
    for (const auto& p : data.at("queue_paths")) peers.push_back({p.get<ProtectedRoute>(), {}});
    REQUIRE(peers.size() == 2);
    if (GENERATE(false, true)) std::ranges::reverse(peers);

    // Обоим нужен Y → X. До U и W едем по очереди. Лидер выезжает 12 с.
    auto queue = opposing_clearance(window, self, peers);
    REQUIRE(queue);
    CHECK(queue->delay == 22'486);
    const auto order = compare_exit_orders(graph, window, self, *queue, 12'000, 45'000);
    REQUIRE(order);
    CHECK(order->queue_first.finish == 33'486);
    CHECK(order->direct_first.finish == 45'986);
    // 12 с у лидера и по 23,5 с дополнительного ожидания у двух встречных.
    CHECK(order->direct_first.wait == 59'000);
    CHECK(order->prefer_queue());

    // Нельзя дважды использовать одно и то же место для остановки.
    auto& members = queue->members;
    members.begin()->second.edges.back() = members.rbegin()->second.edges.back();
    CHECK_FALSE(compare_exit_orders(graph, window, self, *queue, 12'000, 45'000));
}

TEST_CASE("Only a clear access may serve as a stop before a junction",
          "[junction-approach][decision-replay]") {
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto map = json::parse(std::ifstream(dir / "v10_route_return.json")).at("map");
    const auto data = json::parse(std::ifstream(dir / "v10_junction_approach.json"));
    const auto graph = read_map(map);
    const auto speed = map.at("speed").get<double>();
    TimedDetourPlanner planner(graph, speed);
    routing::Router router(graph, speed);
    const auto& window = planner.grant_window;

    // Заявки восстанавливаем из путей активных шагов. Ссылки на строки
    // действуют до конца теста, как ссылки на планы в MissionRunner.
    const auto names = [&](const ProtectedRoute& path) {
        std::array<std::vector<std::string>, 1> steps;
        for (auto node : path.nodes) steps[0].push_back(graph.nodes[node].id);
        return steps;
    };
    const auto eleven = data.at("claim11").get<ProtectedRoute>();
    const auto four = data.at("claim4").get<ProtectedRoute>();
    const auto reverse = names(eleven), branch = names(four);
    const auto& f = data.at("444");
    const auto wanted = f.at("wanted").get<ProtectedRoute>();
    auto held = f.at("held").get<std::vector<ProtectedRoute>>();
    auto fleet = f.at("occupants").get<std::vector<TrafficOccupant>>();
    const auto gate = replay_frame(graph, router, planner, f);
    const auto n = wanted.reached + 1;
    const auto x = wanted.nodes[n], y = wanted.nodes[n + 1];
    REQUIRE(graph.nodes[wanted.nodes[n - 1]].id == "n071");
    REQUIRE(graph.nodes[x].id == "n040");
    REQUIRE(graph.nodes[y].id == "n008");
    REQUIRE_FALSE(gate.granted);
    REQUIRE(gate.free_nodes == n + 1);
    auto peer = std::ranges::find(held, eleven.robot, &ProtectedRoute::robot);
    REQUIRE(peer != held.end());
    TrafficPassages claims;
    const auto self = names(wanted);
    claims.add_active_step(graph.map_id, wanted.robot, self, {0, wanted.reached, n, true});
    claims.add_active_step(graph.map_id, eleven.robot, reverse, {0, peer->reached, peer->nodes.size(), true});
    REQUIRE_FALSE(claims.can_wait(graph.map_id, graph.nodes[x].id, wanted.robot));

    // В старом кадре 444 планировщик не запросил наблюдение. Сверяем
    // принятый State №12 с позой, ревизией и выездом из того же снимка.
    const auto& s = data.at("leaderState");
    const auto lead = std::ranges::find(held, gate.blocking_robot, &ProtectedRoute::robot);
    const auto robot = std::ranges::find(fleet, gate.blocking_robot, &TrafficOccupant::robot);
    REQUIRE(lead != held.end());
    REQUIRE(robot != fleet.end());
    REQUIRE(robot->pose);
    REQUIRE(robot->pose->order == s.at("orderId").get<std::string>());
    REQUIRE(robot->pose->sequence == s.at("lastNodeSequenceId"));
    REQUIRE(robot->pose->sequence == 2 * lead->reached);
    REQUIRE(s.at("lastNodeId").get<std::string>() == graph.nodes[y].id);
    REQUIRE(s.at("driving").get<bool>());
    REQUIRE_FALSE(s.at("paused").get<bool>());
    const auto age = f.at("at_ms").get<Time>() - s.at("at").get<Time>();
    REQUIRE(age == 127);
    const auto& released = s.at("released");
    REQUIRE(lead->reached + released.size() == lead->edges.size());
    for (std::size_t i = 0; i < released.size(); ++i)
        REQUIRE(released.at(i).get<std::string>() == graph.nodes[lead->nodes[lead->reached + 1 + i]].id);
    DetourObservation motion{.fresh = age <= DetourTiming::limits.max_sample_age,
        .moving_order = DetourOrder{graph.version, s.at("orderUpdateId").get<std::uint32_t>()},
        .confirmed_exit_edges = released.size()};
    const DetourTiming timing{planner, [&](const ProtectedRoute& r) {
        return r.key == lead->key ? motion : DetourObservation{};
    }, {}};
    bool safe_stop = true;
    const auto approach = [&] {
        return junction_approach(graph, window, claims, fleet, held, wanted, gate, timing,
            [&](auto node) { return safe_stop && node == x; });
    };

    SECTION("3 advances one edge, 12 keeps the junction") {
        auto next = approach();
        REQUIRE(next);
        REQUIRE(next->nodes.size() == n + 1);
        CHECK(next->nodes.back() == x);
        CHECK(next->edges.back() == wanted.edges[n - 1]);
        std::map<std::string, ProtectedRoute> bases;
        for (const auto& r : held) bases.emplace(r.robot, r);
        // Повторная проверка читает живые резервы в том же виде, что и queue_extension.
        REQUIRE(junction_access_clear(graph, window, claims, fleet, std::views::values(bases),
                                      bases.at(wanted.robot), x, y));
        REQUIRE_FALSE(joint_base_issue(graph, router, fleet, bases, std::span(&*next, 1), {}));
        CHECK(window.stage_before_group(std::span(next->nodes).subspan(n - 1, 1),
            std::span(next->nodes).last(2), 1, 1, [](auto) { return true; }) == 1);
        // Проверяем запрет на въезд в Y тем же физическим допуском.
        next->nodes.push_back(y);
        next->edges.push_back(wanted.edges[n]);
        CHECK_FALSE(FixedRouteGate{}.check(graph, fleet, held, *next).granted);
    }
    SECTION("the opposing base ends at the entrance") {
        // Меняем только выданную часть пути №11. До n008 остаётся одно ребро.
        peer->nodes.assign(eleven.nodes.begin(), eleven.nodes.begin() + 10);
        peer->edges.assign(eleven.edges.begin(), eleven.edges.begin() + 9);
        REQUIRE(window.at_entry(peer->nodes.back(), y));
        CHECK_FALSE(approach());
    }
    SECTION("a new reservation at the stop invalidates the proposal") {
        REQUIRE(approach());
        // Узел физически занят. Старого расчёта свободного префикса недостаточно.
        fleet.push_back({"new", graph.map_id, "n040", true});
        CHECK_FALSE(approach());
    }
    SECTION("the leader pauses or its exit is not confirmed") {
        const auto moving = motion;
        motion.fresh = false;
        CHECK_FALSE(approach());
        motion = moving;
        motion.moving_order.reset();
        CHECK_FALSE(approach());
        motion = moving;
        motion.confirmed_exit_edges = 0;
        CHECK_FALSE(approach());
        motion = moving;
        ++motion.moving_order->map_version;
        CHECK_FALSE(approach());
    }
    SECTION("another robot needs the branch or the stop closes an exit") {
        safe_stop = false;
        CHECK_FALSE(approach());
        safe_stop = true;
        fleet.push_back({"parked", graph.map_id, "n059", true});
        CHECK_FALSE(approach());
        fleet.pop_back();
        claims.add_active_step(graph.map_id, four.robot, branch, {0, 4, 5, true});
        CHECK_FALSE(approach());
    }
    SECTION("2 must leave access to n059 for 4") {
        const auto number = GENERATE(1228, 1287, 1350);
        CAPTURE(number);
        const auto& frame = data.at(std::to_string(number));
        const auto plan = frame.at("wanted").get<ProtectedRoute>();
        const auto routes = frame.at("held").get<std::vector<ProtectedRoute>>();
        const auto occupants = frame.at("occupants").get<std::vector<TrafficOccupant>>();
        const auto original = replay_frame(graph, router, planner, frame);
        const auto base = std::ranges::find(routes, plan.robot, &ProtectedRoute::robot);
        const auto other = std::ranges::find(routes, four.robot, &ProtectedRoute::robot);
        REQUIRE(base != routes.end());
        REQUIRE(other != routes.end());
        REQUIRE(other->key == four.key);
        REQUIRE(plan.nodes[base->nodes.size()] == x);
        TrafficPassages active;
        // После 1228 у №4 сменился путь, но остался тот же въезд в n059.
        const auto via = data.at(number == 1228 ? "claim4" : "claim4Detour").get<ProtectedRoute>();
        REQUIRE(std::ranges::equal(other->nodes, std::span(via.nodes).first(other->nodes.size())));
        const auto path = names(via);
        active.add_active_step(graph.map_id, four.robot, path, {0, other->reached, other->nodes.size(), true});
        const auto ten = data.at("claim10").get<ProtectedRoute>();
        const auto path10 = names(ten);
        if (number == 1350) {
            const auto follow = std::ranges::find(routes, ten.robot, &ProtectedRoute::robot);
            REQUIRE(follow != routes.end());
            REQUIRE(follow->key == ten.key);
            active.add_active_step(graph.map_id, ten.robot, path10, {0, follow->reached, follow->nodes.size(), true});
        }
        CHECK_FALSE(junction_access_clear(graph, window, active, occupants, routes, *base, x, y));
        const DetourTiming captured{planner, [&](const auto& r) { return read_motion(frame, r); }, {}};
        CHECK_FALSE(junction_approach(graph, window, active, occupants, routes, plan,
                                     original, captured, [](auto) { return true; }));
    }
}

TEST_CASE("A confirmed turn leaves room to approach the occupied junction",
          "[turn-approach][junction-approach][decision-replay]") {
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto map = json::parse(std::ifstream(dir / "v10_route_return.json")).at("map");
    const auto graph = read_map(map);
    const auto speed = map.at("speed").get<double>();
    TimedDetourPlanner planner(graph, speed);
    routing::Router router(graph, speed);
    const auto frames = json::parse(std::ifstream(dir / "v10_turn_approach.json"));
    REQUIRE(frames.size() == 4);
    for (const auto& f : frames) {
        CAPTURE(f.at("mission"), f.at("fn"));
        const auto wanted = f.at("wanted").get<ProtectedRoute>();
        const auto held = f.at("held").get<std::vector<ProtectedRoute>>();
        auto fleet = f.at("occupants").get<std::vector<TrafficOccupant>>();
        const auto gate = replay_frame(graph, router, planner, f);
        std::map<std::string, ProtectedRoute> projected;
        for (const auto& r : held) projected.emplace(r.robot, r);
        const auto base = projected.at(wanted.robot);
        const auto& peer = projected.at(gate.blocking_robot);
        const auto n = base.nodes.size();
        const auto x = graph.node_index.at("n045"), y = graph.node_index.at("n081");
        REQUIRE(base.nodes.back() == graph.node_index.at("n044"));
        REQUIRE(gate.free_nodes == n + 1);
        REQUIRE(peer.nodes.back() == graph.node_index.at("n062"));
        auto state = read_motion(f, peer);
        const DetourTiming timing{planner, [&](const auto&) { return state; }, {}};
        TrafficPassages claims;
        // В обоих заездах у соседей выдан весь остаток последнего шага.
        for (const auto& r : held) {
            if (r.robot == base.robot) continue;
            REQUIRE(r.terminal_parking);
            for (auto v : std::span(r.nodes).subspan(r.reached))
                claims.add(r.map, graph.nodes[v].id, r.robot, TrafficPassages::Part::Retained);
        }
        const auto approach = [&](bool admitted = true) {
            return junction_approach(graph, planner.grant_window, claims, fleet, held,
                wanted, gate, timing, [&](auto node) { return admitted && node == x; });
        };

        // Пока сосед подъезжает или уже поворачивает, добавляем только n044 → n045.
        auto next = approach();
        REQUIRE(next);
        auto expected = base;
        expected.nodes.push_back(x);
        expected.edges.push_back(wanted.edges.at(n - 1));
        CHECK(*next == expected);
        CHECK_FALSE(joint_base_issue(graph, router, fleet, projected, std::span(&*next, 1), {}));
        auto updated = held;
        *std::ranges::find(updated, base.robot, &ProtectedRoute::robot) = *next;
        CHECK(FixedRouteGate{}.check(graph, fleet, updated, peer).granted);
        next->nodes.push_back(y);
        next->edges.push_back(wanted.edges.at(n));
        CHECK_FALSE(FixedRouteGate{}.check(graph, fleet, held, *next).granted);

        // Резерва до перекрёстка недостаточно. Нужен подтверждённый выезд.
        const auto moving = state;
        REQUIRE(state.confirmed_exit_edges > 0);
        --state.confirmed_exit_edges;
        CHECK_FALSE(approach());
        state = moving;
        state.moving_order.reset();
        CHECK_FALSE(approach());
        state = moving;
        CHECK_FALSE(approach(false));
        fleet.push_back({"parked", graph.map_id, "n073", true, false, 0.55});
        CHECK_FALSE(approach());
        fleet.pop_back();
        claims.add(graph.map_id, "n073", "third", TrafficPassages::Part::UnreleasedTail);
        CHECK_FALSE(approach());
    }
}

TEST_CASE("A through road is never a waiting bay", "[junction-approach]") {
    // P → X → Y. У X два боковых тупика. У Y есть два выезда.
    constexpr std::uint32_t p = 0, x = 1, y = 2, left = 3, right = 4;
    Graph g;
    g.nodes.resize(7);
    const auto connect = [&](auto a, auto b) {
        g.edges.push_back({.from = a, .to = b, .length = 1});
    };
    connect(p, x);
    connect(x, y);
    connect(y, 5u);
    connect(y, 6u);
    for (auto side : {left, right}) {
        connect(x, side);
        connect(side, x);
    }
    const auto free = [](auto) { return true; };
    CHECK(GrantWindow(g, 1).access_before_junction(p, x, y, free));
    CHECK_FALSE(GrantWindow(g, 1).access_before_junction(p, x, y,
        [](auto node) { return node != right; }));
    SECTION("a side branch has a second exit") { connect(left, 5u); }
    SECTION("another road enters X in one direction") { connect(6u, x); }
    CHECK_FALSE(GrantWindow(g, 1).access_before_junction(p, x, y, free));
}

TEST_CASE("A wait survives unchanged State and yields to a newly ready queue",
          "[state-continuity][decision-replay]") {
    using namespace std::chrono_literals;
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto map = json::parse(std::ifstream(dir / "v10_route_return.json")).at("map");
    const auto graph = read_map(map);
    const auto speed = map.at("speed").get<double>();
    TimedDetourPlanner planner(graph, speed);
    routing::Router router(graph, speed);
    const auto rows = json::parse(std::ifstream(dir / "v10_state_continuity.json"));
    const auto start = rows.front().at("change").at("at_ms").get<Time>();
    WaitContinuity memory;
    std::optional<DetourWait> prior;
    std::vector<int> calculated;
    auto frame = json::object();

    // №4 у n004. В старом журнале нет времени приёма State в control.
    // Смену сообщения определяем по времени MQTT для тех же orderId и sequence.
    for (const auto& row : rows) {
        frame.update(row.at("change"));
        const auto id = row.at("frame").get<int>();
        CAPTURE(id);
        const auto tick = Clock::time_point{} + std::chrono::milliseconds(frame.at("at_ms").get<Time>() - start);
        const auto path = frame.at("wanted").get<ProtectedRoute>();
        const auto held = frame.at("held").get<std::vector<ProtectedRoute>>();
        const auto fleet = frame.at("occupants").get<std::vector<TrafficOccupant>>();
        const auto& stamps = row.at("broker_ms");
        const auto evidence = [&](const ProtectedRoute& lead) -> std::optional<WaitContinuity::Evidence> {
            const auto o = read_motion(frame, lead);
            REQUIRE(o.moving_order);
            return WaitContinuity::Evidence{stamps[0].get<Time>(), stamps[1].get<Time>(),
                frame.at("revision").get<unsigned>(), frame.at("attempt").get<unsigned>(),
                *o.moving_order, o.confirmed_exit_edges, frame.at("base_request").get<bool>(),
                frame.at("rank").get<std::uint64_t>()};
        };
        DetourTiming timing{planner, {}, tick, prior ? &*prior : nullptr};
        timing.opposing_queue = [&] {
            std::vector<ReadyPassage> peers;
            if (frame.at("ready_opposing").front().at("queued").get<bool>())
                for (const auto& p : frame.at("queue_paths")) peers.push_back({p.get<ProtectedRoute>(), {}});
            return opposing_clearance(planner.grant_window, path, peers);
        };
        memory.begin(1, held, fleet);
        frame["prior_wait"] = replay::wait_record(timing.waiting, tick);
        auto result = memory.repeat(path, timing, evidence);
        if (!result) {
            calculated.push_back(id);
            result = replay_frame(graph, router, planner, frame, false, tick);
            memory.remember(path, *result, held, fleet, evidence);
        } else {
            // Отдельно проверяем формат записи повтора в журнале.
            auto recorded = frame;
            recorded["wait_reused"] = true;
            recorded["wait_states"] = stamps;
            recorded["queue_paths"] = json::array();
            recorded["can_wait"][std::to_string(path.nodes[path.reached])] = true;
            recorded["gate"] = replay::gate_record(*result, tick);
            replay_frame(graph, router, planner, recorded, true, tick);
        }
        REQUIRE(result->wait);
        CHECK_FALSE(result->granted);
        CHECK_FALSE(result->detour);
        CHECK(result->released_nodes == 5);
        CHECK(result->wait->until == Clock::time_point{} + 30s);
        CHECK(result->wait->parallel_exit == (id == 1227));
        prior = result->wait;
    }
    REQUIRE(rows.size() == 14);
    // В 1203 и 1223 изменился снимок парка. В 1213 лидер достиг узла.
    // В 1227 появилась №2. Порядок выбираем заново по правилу 6а.
    CHECK(calculated == std::vector<int>{1171, 1203, 1213, 1223, 1227});
    REQUIRE(prior->queue);
    CHECK(prior->queue->members.contains("amr-06"));
}

TEST_CASE("Only a verified wait can survive the next planning cycle",
          "[state-continuity][group-order][decision-replay]") {
    using namespace std::chrono_literals;
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto map = json::parse(std::ifstream(dir / "v10_route_return.json")).at("map");
    const auto graph = read_map(map);
    const auto speed = map.at("speed").get<double>();
    TimedDetourPlanner planner(graph, speed);
    routing::Router router(graph, speed);
    const auto f = json::parse(std::ifstream(dir / "v10_group_order.json"));
    auto path = f.at("wanted").get<ProtectedRoute>();
    auto held = f.at("held").get<std::vector<ProtectedRoute>>();
    auto fleet = f.at("occupants").get<std::vector<TrafficOccupant>>();
    auto first = replay_frame(graph, router, planner, f, false);
    REQUIRE(first.wait);
    REQUIRE(first.wait->parallel_exit);
    const auto leader = std::ranges::find(held, first.wait->blocker, &ProtectedRoute::robot);
    REQUIRE(leader != held.end());
    const auto o = read_motion(f, *leader);
    REQUIRE(o.moving_order);
    std::optional<WaitContinuity::Evidence> state{{100, 101, 2, 1, *o.moving_order, o.confirmed_exit_edges, true, 1}};
    const auto evidence = [&](const ProtectedRoute&) { return state; };
    PassHistory history;
    auto& memory = history.continuity;
    const auto observe = [&](std::uint64_t epoch) {
        TrafficSnapshot::Bases bases;
        for (const auto& route : held) bases.emplace(route.robot, route);
        // Проверяем перенос решения с теми же резервами, что в начале прохода.
        const auto snapshot = history.start_snapshot(epoch, 0, fleet, bases,
            [](const auto&) { return nullptr; });
        REQUIRE(snapshot.held() == held);
    };
    observe(1);
    auto ready = first.wait->queue;
    DetourTiming timing{planner, {}, Clock::time_point{} + 200ms, &*first.wait};
    timing.opposing_queue = [&] { return ready; };

    SECTION("a grant is never reused") { first.granted = true; }
    SECTION("no waiting decision") { first.wait.reset(); timing.waiting = nullptr; }
    SECTION("a short confirmation window has its own rules") {
        first.wait->review = DetourStateReview{1, Clock::time_point{} + 1s};
    }
    SECTION("an unchanged queue keeps the original deadline") {
        memory.remember(path, first, held, fleet, evidence);
        for (auto time : {200ms, 10s + 1ms, 27'299ms}) {
            timing.tick = Clock::time_point{} + time;
            observe(1);
            const auto repeated = memory.repeat(path, timing, evidence);
            REQUIRE(repeated);
            REQUIRE(repeated->wait);
            CHECK(repeated->wait->until == first.wait->until);
            CHECK_FALSE(repeated->granted);
        }
        timing.tick = first.wait->until;
        observe(1);
        CHECK_FALSE(memory.repeat(path, timing, evidence));
        return;
    }
    SECTION("a change requires a new decision") {
        memory.remember(path, first, held, fleet, evidence);
        std::uint64_t epoch = 1;
        SECTION("new leader State") { ++state->leader_state_ms; }
        SECTION("new waiting State") { ++state->self_state_ms; }
        SECTION("pause or missing State") { state.reset(); }
        SECTION("different order") { ++state->order.revision; }
        SECTION("exit not confirmed") { state->confirmed_edges = 0; }
        SECTION("new step attempt") { ++state->attempt; }
        SECTION("new revision") { ++state->revision; }
        SECTION("new base request") { state->base_requested = false; }
        SECTION("higher priority") { ++state->score; }
        SECTION("new stream") { ++epoch; }
        SECTION("map update") { ++path.version; }
        SECTION("new horizon") { path.edges.back() = 0; }
        SECTION("changed reservation") { ++leader->reached; }
        SECTION("third robot") { fleet.push_back({"new", graph.map_id, "n069", true}); }
        SECTION("waiting no longer admitted") { ready.reset(); }
        SECTION("changed queue") { ready->members.clear(); }
        SECTION("changed exit") { ready->members.begin()->second.edges.back() = 0; }
        SECTION("preparation paused") { history.pause(); }
        SECTION("interrupted cycle") { observe(epoch); }
        observe(epoch);
        CHECK_FALSE(memory.repeat(path, timing, evidence));
        return;
    }
    memory.remember(path, first, held, fleet, evidence);
    observe(1);
    CHECK_FALSE(memory.repeat(path, timing, evidence));
}

TEST_CASE("A granted opposing exit stays in the queue until it clears",
          "[queue-continuity][decision-replay]") {
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto data = json::parse(std::ifstream(dir / "queue_continuity.json"));
    const auto graph = read_map(data.at("map"));
    const auto speed = data.at("map").at("speed").get<double>();
    TimedDetourPlanner planner(graph, speed);
    routing::Router router(graph, speed);
    const auto run = GENERATE(0, 1);
    const auto& frames = data.at("runs").at(run);
    const auto start = frames.front().at("at_ms").get<Time>();
    std::optional<DetourWait> wait;
    Clock::time_point deadline;
    for (auto frame : frames) {
        const auto elapsed = frame.at("at_ms").get<Time>() - start;
        CAPTURE(run, elapsed);
        const auto tick = Clock::time_point{} + std::chrono::milliseconds(elapsed);
        // Передаём реальное решение прошлого такта, включая исходный срок.
        if (wait) frame["prior_wait"] = replay::wait_record(&*wait, tick);
        // В последнем кадре старый код не запрашивал очередь. Моделируем
        // разрешённую остановку в P без новых встречных заявок.
        if (frame.contains("gate") && !frame.at("gate").at("detour").is_null())
            frame["queue_paths"] = json::array();
        const auto result = replay_frame(graph, router, planner, frame, false, tick);
        INFO(result.reason);
        CHECK_FALSE(result.detour.has_value());
        CHECK_FALSE(result.granted);
        CHECK(result.released_nodes == 2);
        REQUIRE(result.wait);
        wait = result.wait;
        if (!elapsed) {
            deadline = wait->until;
            REQUIRE(wait->parallel_exit);
        }
        CHECK(wait->until == deadline);
        CHECK((wait->queue && wait->queue->members.contains("amr-03")));
    }
    REQUIRE(wait);
    CHECK(wait->blocker == "amr-03");
    CHECK(frames.back().at("gate").at("detour").at("seconds") == 58.0);
    // Варианты после прежнего разворота. Наш робот остался у P.
    auto next = frames.back();
    auto tick = Clock::time_point{} + std::chrono::milliseconds(next.at("at_ms").get<Time>() - start + 1);
    next["queue_paths"] = json::array();
    const auto plan = [&] {
        next["prior_wait"] = replay::wait_record(&*wait, tick);
        return replay_frame(graph, router, planner, next, false, tick);
    };
    SECTION("same exit, still blocked") {
        const auto repeated = plan();
        REQUIRE(repeated.wait);
        CHECK(repeated.wait->until == deadline);
        CHECK_FALSE(repeated.granted);
    }
    SECTION("the last exit clears") {
        // Берём реальный State в U. Моделируем применение этого State
        // к резерву без выданного в старом заезде разворота.
        const auto& arrival = data.at("arrivals").at(run);
        tick = Clock::time_point{} + std::chrono::milliseconds(arrival.at("at_ms").get<Time>() - start);
        REQUIRE(tick < deadline);
        next["held"][1]["reached"] = 3;
        next["occupants"][2]["node"] = arrival.at("node");
        next["occupants"][2]["pose"] = arrival.at("pose");
        next["occupants"][2]["stationary"] = true;
        next["can_wait"]["10"] = next["can_wait"]["11"] = next["can_wait"]["2"] = true;
        next["observations"].clear();
        const auto clear = plan();
        INFO(clear.reason);
        REQUIRE(clear.granted);
        CHECK(clear.released_nodes > 2);
        CHECK_FALSE(clear.detour);
        CHECK_FALSE(clear.wait);
    }
    // Не переносим ожидание на другую попытку и не открываем новый срок.
    SECTION("reconsider the detour") {
        SECTION("peer paused") { next["observations"]["amr-03"].erase("moving_order"); }
        SECTION("exit not confirmed") { next["observations"]["amr-03"]["confirmed_exit_edges"] = 0; }
        SECTION("other attempt") { next["held"][1]["key"] = "foe/1/s0"; }
        SECTION("other revision") { next["observations"]["amr-03"]["moving_order"]["revision"] = 2; }
        SECTION("no stop confirmation") { next.erase("queue_paths"); }
        SECTION("original deadline reached") { tick = deadline; }
        const auto changed = plan();
        CHECK_FALSE(changed.wait);
        CHECK(changed.detour);
    }
}

TEST_CASE("Only an unfinished agreed exit belongs to the queue",
          "[queue-continuity][state-continuity][decision-replay]") {
    using namespace std::chrono_literals;
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto data = json::parse(std::ifstream(dir / "queue_continuity.json"));
    const auto graph = read_map(data.at("map"));
    const auto speed = data.at("map").at("speed").get<double>();
    TimedDetourPlanner planner(graph, speed);
    routing::Router router(graph, speed);
    const auto& frames = data.at("runs").front();
    const auto first = replay_frame(graph, router, planner, frames.front(), false);
    REQUIRE(first.wait);
    REQUIRE(first.wait->queue);
    const auto& queue = *first.wait->queue;
    const auto self = frames.at(1).at("wanted").get<ProtectedRoute>();
    auto held = frames.at(1).at("held").get<std::vector<ProtectedRoute>>();
    auto& peer = held.back();
    REQUIRE(peer.robot == "amr-03");
    const auto issued = [&] { return issued_exits(queue, self, held, planner.grant_window); };
    REQUIRE(issued() == queue);
    // Один проезд нельзя посчитать два раза.
    auto duplicate = queue;
    CHECK_FALSE(include_exits(duplicate, issued()));
    CHECK(duplicate == queue);
    CHECK(issued_exits(queue, self, held, planner.grant_window, peer.robot).members.empty());
    SECTION("the opposing robot clears before the leader") { peer.reached = 3; }
    SECTION("different attempt") { peer.key += "/retry"; }
    SECTION("another map version") { ++peer.version; }
    SECTION("different exit") { peer.edges.back() = 0; }
    SECTION("partial grant") { peer.edges.pop_back(); peer.nodes.pop_back(); }
    SECTION("same reservations, new State from the second robot") {
        // Оба выезда подтверждены. Затем второй робот меняет State
        // без изменения узла. Кэш больше нельзя использовать.
        const auto fleet = frames.at(1).at("occupants").get<std::vector<TrafficOccupant>>();
        WaitContinuity memory;
        Time stamp = 101;
        const auto evidence = [&](const ProtectedRoute& base) -> std::optional<WaitContinuity::Evidence> {
            return WaitContinuity::Evidence{100, base.robot == peer.robot ? stamp : 101,
                1, 0, {base.version, 1}, base.edges.size() - base.reached, true, 1};
        };
        DetourTiming timing{planner, {}, Clock::time_point{} + 200ms, &*first.wait};
        timing.opposing_queue = [&] { return std::optional{OpposingQueue{.boundary = self.reached}}; };
        memory.begin(1, held, fleet);
        memory.remember(self, first, held, fleet, evidence);
        memory.begin(1, held, fleet);
        REQUIRE(memory.repeat(self, timing, evidence));
        ++stamp;
        memory.begin(1, held, fleet);
        CHECK_FALSE(memory.repeat(self, timing, evidence));
        return;
    }
    CHECK(issued().members.empty());
}

namespace {
// Кадр 1700 предлагает разворот. Оставляем №1 и №4 на их границах.
// После решения подставляем из журнала только фактическое движение №2.
void replay_departure_wait(const Graph& graph, const TimedDetourPlanner& planner,
                           routing::Router& router, DepartureOrder order, const json& saved) {
    using namespace std::chrono_literals;
    const auto& f = saved.at("decision");
    const auto now = Clock::time_point{};
    const auto request = [](const json& row) {
        return ReadyPassage{row.at("wanted").get<ProtectedRoute>(),
            {row.at("rank").get<std::uint64_t>(), row.at("wait_ms").get<std::uint64_t>()}};
    };
    const auto self = request(f);
    std::array peers{request(saved.at("peer"))};
    auto bases = f.at("held").get<std::vector<ProtectedRoute>>();
    auto fleet = f.at("occupants").get<std::vector<TrafficOccupant>>();
    const auto wait = read_detour_wait(f, now);
    REQUIRE(wait);
    REQUIRE(wait->until == now + 8'170ms);
    const auto leader = std::ranges::find(bases, wait->blocker, &ProtectedRoute::robot);
    REQUIRE(leader != bases.end());
    const auto robot = std::ranges::find(fleet, leader->robot, &TrafficOccupant::robot);
    REQUIRE(robot != fleet.end());
    auto motion = read_motion(f, *leader);
    REQUIRE_FALSE(motion.fresh); // Позиция устарела, но заказ по-прежнему подтверждён.
    REQUIRE(motion.moving_order);
    REQUIRE(order.issued(*leader));
    REQUIRE(order.precedes(self.path, peers));
    const auto choice = replay_frame(graph, router, planner, f, false);
    REQUIRE(choice.detour);
    REQUIRE(choice.bypassed_node);
    auto via = *choice.detour;
    REQUIRE(graph.nodes[via.nodes[1]].id == "n069");
    TrafficPassages claims;
    for (const auto& base : bases)
        for (auto node : std::span(base.nodes).subspan(base.reached))
            claims.add(base.map, graph.nodes[node].id, base.robot, TrafficPassages::Part::Retained);
    const auto& other = peers.front().path;
    for (auto node : std::span(other.nodes).subspan(other.reached + 1))
        claims.add(other.map, graph.nodes[node].id, other.robot, TrafficPassages::Part::UnreleasedTail);
    const auto safe = [&](auto node) {
        return claims.can_wait(graph.map_id, graph.nodes[node].id, self.path.robot);
    };
    REQUIRE(safe(self.path.nodes[self.path.reached]));
    const auto choose = [&](const DepartureOrder* saved_order, Clock::time_point tick = {}) {
        return group_detour(planner.grant_window, self, via, f.at("window_edges").get<std::size_t>(),
            *leader, motion, peers, tick, safe, saved_order, &*wait);
    };
    CHECK_FALSE(choose(nullptr));
    auto turn = choose(&order);
    REQUIRE(turn);
    REQUIRE(turn->order);
    CHECK(turn->first().key == self.path.key);
    CHECK(turn->yielding == std::vector{peers.front().path.key});
    CHECK(turn->direct.beats(turn->detour));
    CHECK(turn->direct.beats(turn->peers_first));
    CHECK(turn->direct.finish == 58'852);
    CHECK(turn->peers_first.finish == 70'296);
    CHECK(turn->detour.finish == 77'652);
    CHECK(turn->until == wait->until);
    CHECK(graph.nodes[turn->exit_node].id == "n043");
    CHECK(graph.nodes[turn->route.nodes.back()].id == "n044");
    using Next = GroupTurn::Next;
    CHECK(turn->review(graph, fleet, bases, motion, now) == Next::Hold);
    CHECK(turn->review(graph, fleet, bases, motion, wait->until) == Next::Replan);
    CHECK_FALSE(choose(&order, wait->until));

    // Проверяем отмену совета при изменении условий.
    auto changed = order;
    std::ranges::reverse(changed.sequence.begin() + 1, changed.sequence.end());
    CHECK_FALSE(choose(&changed));
    ++changed.version;
    CHECK_FALSE(changed.issued(*leader));
    auto short_base = *leader;
    short_base.nodes.pop_back();
    short_base.edges.pop_back();
    CHECK_FALSE(order.issued(short_base));
    auto other_map = *leader;
    other_map.map += "-copy";
    CHECK_FALSE(order.issued(other_map));
    auto other_bases = bases;
    other_bases[leader - bases.begin()].edges.back() = leader->edges.front();
    CHECK(turn->review(graph, fleet, other_bases, motion, now) == Next::Replan);
    ++motion.moving_order->revision;
    CHECK_FALSE(choose(&order));
    --motion.moving_order->revision;
    --motion.confirmed_exit_edges;
    CHECK_FALSE(choose(&order));
    ++motion.confirmed_exit_edges;
    auto stale = motion;
    stale.moving_order.reset();
    CHECK(turn->review(graph, fleet, bases, stale, now) == Next::Replan);
    ++peers[0].rank.score;
    CHECK_FALSE(choose(&order));
    --peers[0].rank.score;
    peers[0].path.key += "-retry";
    CHECK_FALSE(choose(&order));
    peers[0] = request(saved.at("peer"));
    peers[0].path.edges.back() = peers[0].path.edges.front();
    CHECK_FALSE(choose(&order));
    peers[0] = request(saved.at("peer"));
    auto blocked = fleet;
    blocked.push_back({"parked", graph.map_id, "n044", true, false, 0.55});
    CHECK(turn->review(graph, blocked, bases, motion, now) == Next::Replan);

    int grants = 0;
    const auto submit = [&](const ProtectedRoute& route, const auto&) {
        CHECK(route.robot == self.path.robot);
        CHECK(FixedRouteGate{}.check(graph, fleet, bases, route).granted);
        ++grants;
        return true;
    };
    REQUIRE(turn->advance(graph, fleet, bases, motion, now, submit) == Next::Hold);
    REQUIRE(turn->until == wait->until);
    auto deadline = turn->until;
    for (const auto& row : saved.at("progress")) {
        CAPTURE(row.at("fn"));
        row.at("base").get_to(*leader);
        row.at("robot").get_to(*robot);
        const auto tick = now + std::chrono::milliseconds(row.at("at_ms").get<Time>() - f.at("at_ms").get<Time>());
        const bool released = row.at("fn") == 1744;
        const auto state = released ? DetourObservation{} : read_motion(row, *leader);
        const auto result = turn->advance(graph, fleet, bases, state, tick, submit);
        if (row.at("fn") == 1714) {
            // Лидер действительно прошёл следующий узел. Повтор того же
            // State и продление base не могут снова изменить срок.
            REQUIRE(turn->until > deadline);
            deadline = turn->until;
            REQUIRE(wait->continuation_deadline);
            CHECK(deadline <= *wait->continuation_deadline);
        }
        CHECK(turn->until == deadline);
        CHECK(result == (released ? Next::Grant : Next::Hold));
        CHECK(grants == (released ? 1 : 0));
    }
    CHECK_FALSE(turn->active);
    CHECK(turn->advance(graph, fleet, bases, {}, now + 9s, submit) == Next::Replan);
    CHECK(grants == 1);
}
} // namespace

TEST_CASE("Compare two checked departures in the v10 queue at n071",
          "[group-boundary][departure-wait][departure-impact][departure-order][group-passage][decision-replay]") {
    // Кадры 1366–1368 сняты за один проход control. Для будущего шага №1
    // из кадра 1442 берём только путь. На снимке робот ещё едет к n057.
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto map = json::parse(std::ifstream(dir / "v10_detour_fork.json")).at("map");
    // Во втором заезде кадры 1365–1367. Из 1463 нужен только маршрут №1.
    // Третий снимок — кадры 1361–1363. Из 1439 берём только будущий путь №1.
    const auto run = GENERATE(0, 1, 2);
    const bool current = run != 0, boundary = run == 2;
    CAPTURE(run);
    const auto impact = json::parse(std::ifstream(dir /
        (boundary ? "v10_group_boundary.json" : "v10_departure_impact.json")));
    const auto data = current ? impact.at("current") : json::parse(std::ifstream(dir / "v10_departure_order.json"));
    const auto graph = read_map(map);
    const auto speed = map.at("speed").get<double>();
    const GrantWindow window(graph, speed);
    routing::Router router(graph, speed);
    const auto held = data.at("held").get<std::vector<ProtectedRoute>>();
    auto fleet = data.at("occupants").get<std::vector<TrafficOccupant>>();
    const auto& group = data.at("group");
    constexpr std::size_t next = 0, ten = 1, two = 2, four = 3;
    REQUIRE(group.at(ten).at("recorded").at("first") == !current);
    REQUIRE(group.at(two).at("recorded").at("edge_limit") == (current ? 9 : 0));
    std::array<ProtectedRoute, 4> routes;
    std::array<StoppedPassage, 4> stops;
    std::array<PassageTiming, 4> bids;
    std::array<std::vector<std::string>, 4> paths;
    TrafficPassages claims;
    using Part = TrafficPassages::Part;
    for (const auto& base : held)
        for (auto v : std::span(base.nodes).subspan(base.reached))
            claims.add(base.map, graph.nodes[v].id, base.robot, Part::Retained);
    const auto& tail = data.at("other_tail");
    for (const auto& v : tail.at("nodes"))
        claims.add(graph.map_id, v.get_ref<const std::string&>(), tail.at("robot").get_ref<const std::string&>(),
                   Part::UnreleasedTail);
    for (std::size_t i = 0; i < routes.size(); ++i) {
        const auto& row = group.at(i);
        auto& r = routes[i];
        row.at("route").get_to(r);
        const auto base = std::ranges::find(held, r.robot, &ProtectedRoute::robot);
        REQUIRE(base != held.end());
        const auto start = i == next ? 0 : base->edges.size();
        REQUIRE(base->nodes.back() == r.nodes[start]);
        for (auto v : std::span(r.nodes).subspan(start)) {
            paths[i].push_back(graph.nodes[v].id);
            if (i != next) claims.add(r.map, graph.nodes[v].id, r.robot, Part::UnreleasedTail);
        }
        const auto count = std::min(r.edges.size() - start, GrantWindow::intersection_lookahead);
        stops[i] = {std::span(r.nodes).subspan(start, count + 1),
            {row.at("rank").get<unsigned>(), row.at("wait_ms").get<unsigned>()}, {},
            row.at("ready").get<bool>(), false, std::span(r.edges).subspan(start, count),
            count, count + start == r.edges.size(), r.robot};
    }

    const FixedRouteGate gate;
    const auto grant = [&](std::size_t i, std::size_t end) {
        auto r = routes[i];
        r.edges.resize(r.reached + end);
        r.nodes.resize(r.edges.size() + 1);
        return r;
    };
    const auto can_stop = [&](std::size_t i, std::size_t end) {
        const auto r = grant(i, end);
        const auto stop = r.nodes.back();
        if (!claims.can_wait(r.map, graph.nodes[stop].id, r.robot) ||
            !gate.check(graph, fleet, held, r).granted) return false;
        std::vector<ParkingContinuation> departures;
        for (std::size_t j = 0; j < routes.size(); ++j)
            if (j != i) departures.push_back({stops[j].nodes.front(), routes[j].nodes.back()});
        departures.push_back({graph.node_index.at("n054"), graph.node_index.at("n068")});
        const std::array parked{graph.node_index.at("n064")};
        return !parking_blocks_exit(router, stop, parked, departures);
    };
    for (std::size_t i = 0; i < stops.size(); ++i) {
        auto& a = stops[i];
        for (std::size_t j = 0; j < stops.size(); ++j) {
            if (i == j) continue;
            a.shared |= opposing_passage_edges(paths[i], paths[j]);
            const auto v = std::ranges::find_first_of(a.nodes, stops[j].nodes);
            a.first_common = std::min(a.first_common, static_cast<std::size_t>(v - a.nodes.begin()));
        }
        REQUIRE(a.first_common < a.edges.size());
        bids[i] = {window.remaining_time(a.edges.first(a.first_common), {0, 1}),
            window.remaining_time(a.edges.subspan(a.first_common), {0, 1}), a.rank,
            a.ends_step && can_stop(i, a.edges.size())};
    }
    REQUIRE_FALSE(can_stop(four, 1)); // №8 ещё держит n005.
    REQUIRE(can_stop(two, 9));
    REQUIRE(can_stop(ten, 4));
    // В исходном расчёте №10 выигрывает. У №2 и №10 одинаковый балл.
    const auto original = plan_opposing_passage(window, bids, stops, can_stop);
    REQUIRE(original);
    CHECK(original->member == ten);
    CHECK(original->edges == 4);
    const auto choose = [&] {
        return plan_opposing_passage(window, bids, stops, can_stop, {}, DepartureGeometry{graph, fleet});
    };
    SECTION("both directions and every shorter stop with two neighbours") {
        const DepartureGeometry scene{graph, fleet};
        const TimedDetourPlanner planner(graph, speed);
        const auto& samples = boundary ? impact.at("samples") : impact.at("samples").at(run);
        constexpr auto now = DetourTiming::state_interval;
        // Берём последний State до расчёта. У №4 первое ребро пока держит №8.
        const auto motion = [&](const ProtectedRoute& base) {
            const auto& s = samples.at(base.robot);
            const auto robot = std::ranges::find(fleet, base.robot, &TrafficOccupant::robot);
            REQUIRE(robot != fleet.end());
            REQUIRE(robot->pose);
            REQUIRE(s.at("order") == robot->pose->order);
            REQUIRE(s.at("node") == graph.nodes[base.nodes[base.reached]].id);
            REQUIRE(s.at("driving").get<bool>());
            const auto age = data.at("at_ms").get<Time>() - s.at("at_ms").get<Time>();
            auto p = planner.forecast.progress_at(graph, std::span(base.edges).first(base.reached + 1),
                base.reached, {now - age, robot->pose->x, robot->pose->y, s.at("theta")}, 0.5);
            REQUIRE(p);
            p->confirmed_edges = s.at("confirmed");
            return *p;
        };
        const auto get_base = [&](const std::string& robot) -> const ProtectedRoute& {
            const auto base = std::ranges::find(held, robot, &ProtectedRoute::robot);
            REQUIRE(base != held.end());
            return *base;
        };
        const auto& one = get_base(routes[next].robot);
        const auto& eight = get_base(gate.check(graph, fleet, held, grant(four, 1)).blocking_robot);
        const auto after = [&](ForecastProgress p) {
            return approach_after_clearance(window, scene, stops[four], eight.robot,
                std::span(eight.nodes).subspan(eight.reached), std::span(eight.edges).subspan(eight.reached), p, now);
        };
        const auto arrive = window.confirmed_approach_time(std::span(one.edges).subspan(one.reached), motion(one), now);
        auto moving = motion(eight);
        const auto clear = after(moving);
        REQUIRE(arrive);
        REQUIRE(clear);
        moving.confirmed_edges = 1;
        CHECK_FALSE(after(moving)); // Одного ребра до n005 недостаточно.
        REQUIRE(*arrive == std::array{6'194, 6'199, 5'821}[run]);
        REQUIRE(*clear == std::array{5'442, 5'447, 5'068}[run]);
        const auto eta = [&](auto i) { return i == next ? arrive : clear; };

        // Третий вариант. Проверяем каждую остановку №2 до n043.
        for (std::size_t end = 1; end < 9; ++end) {
            CAPTURE(end);
            CHECK(window.shared_exit(stops[two].nodes, end, stops[two].shared,
                [&](auto n) { return can_stop(two, n); }) == 0);
            if (window.is_junction(stops[two].nodes[end])) continue;
            CHECK_FALSE(can_stop(two, end));
            const auto& peer = stops[end == 2 ? ten : four];
            CHECK_FALSE(scene.clear_after(stops[two].robot, stops[two].nodes.first(end + 1),
                                          peer.robot, peer.nodes));
        }
        std::array paths4{stops[two], stops[ten], stops[next], stops[four]};
        for (const auto& [i, end] : {std::pair{0, 9}, std::pair{1, 4}}) {
            paths4[i].edges = paths4[i].edges.first(end);
            paths4[i].nodes = paths4[i].nodes.first(end + 1);
        }
        auto plan = departure_schedule(window, scene, std::span(paths4).first(2));
        REQUIRE(plan);
        REQUIRE(include_neighbour(window, scene, *plan, std::span(paths4).first(2), 2, paths4[2], *arrive));
        REQUIRE(include_neighbour(window, scene, *plan, std::span(paths4).first(3), 2, paths4[3], *clear));
        // Сравниваем лучшую очередь для каждого лидера. Индексы в расчёте
        // идут в порядке №2, №10, №1, №4. Соседи не могут стать лидерами.
        std::array<std::size_t, 4> order{0, 1, 2, 3};
        std::array<DepartureSchedule::Times, 2> starts{};
        std::array<PassageScore, 2> best;
        best.fill({kForever, kForever});
        do {
            if (order[0] > 1) continue;
            DepartureSchedule::Times start;
            const auto score = plan->evaluate(order, start);
            if (score < best[order[0]]) {
                best[order[0]] = score;
                starts[order[0]] = start;
            }
        } while (std::next_permutation(order.begin(), order.end()));
        CHECK(best[0] == PassageScore{77'097, std::array{68'729, 68'719, 69'476}[run]});
        CHECK(best[1] == PassageScore{std::array{89'764, 89'769, 89'390}[run],
                                      std::array{87'187, 87'192, 86'812}[run]});
        CHECK(starts[0][1] == 22'972);
        CHECK(starts[0][2] == 12'363);
        CHECK(starts[0][3] == 45'030);
        CHECK(starts[1][2] == *clear + 47'430);
        CHECK(starts[1][3] == *clear);
        std::vector<std::size_t> sequence;
        const auto issued = plan_opposing_passage(window, bids, stops, can_stop, {}, scene, eta, &sequence);
        REQUIRE(issued);
        CHECK(issued->member == two);
        CHECK(issued->edges == 9);
        REQUIRE(sequence.size() == 4);
        REQUIRE(sequence.front() == two);
        CHECK(std::ranges::find(sequence, next) < std::ranges::find(sequence, four));
        if (current) {
            DepartureOrder order{.map = graph.map_id, .version = graph.version, .revision = 1};
            for (auto index : sequence) {
                const auto& path = routes[index];
                const auto edges = index == two ? stops[index].edges.first(issued->edges) : stops[index].edges;
                order.sequence.push_back({path.robot, path.key, path.reached, {edges.begin(), edges.end()}});
            }
            if (!boundary) {
                replay_departure_wait(graph, planner, router, order,
                    json::parse(std::ifstream(dir / "v10_departure_wait.json")));
            } else {
                REQUIRE(group.at(two).at("frame") == 1362);
                REQUIRE(sequence == std::vector<std::size_t>{two, ten, next, four});
                const auto& base = get_base(routes[two].robot);
                const AlternativeRequest q{graph, router, base, routes[two], issued->shared};
                const auto paths = RouteAlternatives{}.cycle(std::span(&q, 1)).results.front().paths;
                REQUIRE(paths.size() == 2);
                CHECK(graph.nodes[paths[1].nodes.at(2)].id == "n048");
                CHECK(paths[1].seconds - router.path_seconds(q.plan.edges) > 7);
                auto robots = fleet;
                const auto check = [&](const routing::Route& path, std::size_t count) {
                    auto trial = base;
                    trial.edges = path.edges;
                    trial.nodes = path.nodes;
                    if (!claims.can_wait(base.map, graph.nodes[path.nodes[count]].id, base.robot) ||
                        !gate.check(graph, robots, held, trial).granted) return false;
                    trial.edges.resize(count);
                    trial.nodes.resize(count + 1);
                    std::map<std::string, ProtectedRoute> saved;
                    for (const auto& r : held) saved.emplace(r.robot, r);
                    return !joint_base_issue(graph, router, robots, saved, std::span(&trial, 1), {});
                };
                auto budget = RouteAlternatives::limit;
                const auto choose_exit = [&] { return TurnRoutes::earlier_exit(q, window, robots, order, budget, check); };
                const auto exit = choose_exit();
                REQUIRE(exit);
                CHECK(exit->count == 7);
                CHECK(graph.nodes[exit->path.nodes[exit->count]].id == "n027");
                CHECK(exit->shared.to_ulong() == 62);
                CHECK(exit->path.nodes.back() == routes[two].nodes.back());
                CHECK(budget < RouteAlternatives::limit);
                const auto& alt = exit->path;
                CHECK(alt.seconds - router.path_seconds(q.plan.edges) < 0.26);
                CHECK(window.junction_end(base.nodes, alt.nodes, 7, false,
                    [](auto i) { return i == 7; }, exit->shared) == 7);
                // Запомнить новую очередь можно только после выдачи выбранных рёбер.
                auto changed = order;
                changed.sequence.front().edges.assign(alt.edges.begin(), alt.edges.begin() + 7);
                auto issued_base = base;
                issued_base.edges = changed.sequence.front().edges;
                issued_base.nodes.assign(alt.nodes.begin(), alt.nodes.begin() + 8);
                CHECK_FALSE(order.issued(issued_base));
                CHECK(changed.issued(issued_base));
                CHECK_FALSE(changed.issued(grant(two, 9)));
                const StoppedPassage shorter{.nodes = std::span(alt.nodes).first(8),
                    .edges = std::span(alt.edges).first(7), .robot = base.robot};
                for (auto i : {ten, next, four}) {
                    const auto& other = stops[i];
                    auto a = departure_release(window, scene, paths4[0], other.robot, other.nodes);
                    auto b = departure_release(window, scene, shorter, other.robot, other.nodes);
                    CAPTURE(i, a, b);
                    CHECK(a == (i == ten ? 22'972 : 40'463));
                    CHECK(b == (i == ten ? 22'972 : 34'201));
                }
                // У №4 остаётся конфликт с №1. Сравниваем на тех же горизонтах.
                auto revised = *plan;
                revised.drive[0] = window.remaining_time(shorter.edges, {0, 1.});
                revised.release[0][1] = departure_release(window, scene, shorter, paths4[1].robot, paths4[1].nodes);
                for (auto i : {2, 3})
                    departure_gap(window, scene, shorter, paths4[i], revised.release[0][i], revised.approach[0][i]);
                DepartureSchedule::Times start;
                CHECK(revised.evaluate(std::array<std::size_t, 4>{0, 1, 2, 3}, start) == best[0]);
                CHECK(start == starts[0]);
                // Запрет остановки или занятая ветка сохраняют исходную выдачу.
                CHECK_FALSE(TurnRoutes::earlier_exit(q, window, fleet, order, budget,
                    [](const auto&, auto) { return false; }));
                robots.push_back({"parked", graph.map_id, "n027", true, false, 0.55});
                CHECK_FALSE(choose_exit());
                robots.back().node = "n074"; // За границей нужен свободный путь дальше.
                CHECK_FALSE(choose_exit());
                robots.pop_back();
                robots.back().radius.reset();
                CHECK_FALSE(choose_exit());
                robots = fleet;
                auto& peer = order.sequence.back();
                const auto saved = peer.edges;
                peer.edges = {alt.edges[7]}; // На съезде теперь стоит другой участник очереди.
                CHECK_FALSE(choose_exit());
                peer.edges = saved;
                ++order.version;
                CHECK_FALSE(choose_exit());
                --order.version;
                budget = 1;
                CHECK_FALSE(choose_exit());
                CHECK(budget == 0);
            }
        }
        // Расчёт времени не снял резерв №8 и не разрешил встречный въезд.
        CHECK_FALSE(can_stop(four, 1));
        auto protected_bases = held;
        auto leader = std::ranges::find(protected_bases, routes[two].robot, &ProtectedRoute::robot);
        REQUIRE(leader != protected_bases.end());
        *leader = grant(two, issued->edges);
        CHECK_FALSE(gate.check(graph, fleet, protected_bases, grant(ten, 4)).granted);
    }
    SECTION("same snapshot, both departure orders") {
        const auto first = choose();
        REQUIRE(first);
        CHECK(first->member == two);
        CHECK(first->edges == 9);
        const auto candidate = grant(two, first->edges);
        CHECK(graph.nodes[candidate.nodes.back()].id == "n043");
        REQUIRE(first->shared == stops[two].shared);
        const auto path = std::span(candidate.nodes);
        CHECK(window.junction_end(path.first(1), path, first->edges, false,
            [&](auto at) { return at == first->edges; }, first->shared) == first->edges);
        std::map<std::string, ProtectedRoute> saved;
        for (const auto& base : held) saved.emplace(base.robot, base);
        CHECK_FALSE(joint_base_issue(graph, router, fleet, saved, std::array{candidate}, {}));

        // Сравниваем одинаковые границы. Не включаем путь после остановки.
        const auto prefix = [&](auto i, auto count) {
            auto a = stops[i];
            a.edges = a.edges.first(count);
            a.nodes = a.nodes.first(count + 1);
            return a;
        };
        const std::array pair{prefix(two, 9), prefix(ten, 4)};
        const auto plan = departure_schedule(window, {graph, fleet}, pair);
        REQUIRE(plan);
        const std::array<std::size_t, 2> two_first{0, 1}, ten_first{1, 0};
        CHECK(plan->drive[0] == 37'463);
        CHECK(plan->drive[1] == 19'179);
        CHECK((*plan)(two_first) == PassageScore{42'151, 22'972});
        CHECK((*plan)(ten_first) == PassageScore{59'642, 22'179});

        // Смена порядка обхода кандидатов не меняет победителя.
        constexpr std::array reversed{next, two, ten, four};
        const std::array view{stops[next], stops[two], stops[ten], stops[four]};
        const std::array order{bids[next], bids[two], bids[ten], bids[four]};
        const auto reordered = plan_opposing_passage(window, order, view, [&](auto i, auto end) {
            return can_stop(reversed[i], end);
        }, {}, DepartureGeometry{graph, fleet});
        REQUIRE(reordered);
        CHECK(reversed[reordered->member] == two);
        CHECK(reordered->edges == 9);
    }
    SECTION("both directions require actual clearance") {
        for (auto lead : {two, ten}) {
            const auto follow = lead == two ? ten : two;
            auto projected = held;
            auto robots = fleet;
            const auto issuing = std::ranges::find(projected, routes[lead].robot, &ProtectedRoute::robot);
            REQUIRE(issuing != projected.end());
            auto& base = *issuing;
            const auto observed = std::ranges::find(robots, base.robot, &TrafficOccupant::robot);
            REQUIRE(observed != robots.end());
            auto& state = *observed;
            REQUIRE(state.pose);
            base = grant(lead, lead == two ? 9 : 4);
            const auto other = grant(follow, follow == two ? 9 : 4);
            const auto clear = [&] { return gate.check(graph, robots, projected, other).granted; };
            CHECK_FALSE(clear());
            const auto confirm = [&](std::size_t reached) {
                const auto& at = graph.nodes[base.nodes[reached]];
                base.reached = reached;
                state.node = at.id;
                state.pose = ObservedTrafficPose{at.x, at.y, state.pose->order,
                    static_cast<std::uint32_t>(2 * reached)};
            };
            confirm(3); // Лидер ещё на последнем общем узле.
            CHECK_FALSE(clear());
            base.reached = 4;
            CHECK_FALSE(clear()); // В сведениях о роботе ещё старая позиция.
            confirm(4);
            CHECK(state.node == (lead == two ? "n008" : "n048"));
            CHECK(clear());
        }
    }
    SECTION("a later grant to another robot stays protected") {
        if (current) return;
        // Эти кадры относятся к реальному заезду. №10 уже проехала,
        // но №4 получила n040. Прогноз не отменяет её разрешение.
        const TimedDetourPlanner planner(graph, speed);
        const auto& later = data.at("later");
        CHECK(replay_frame(graph, router, planner, later.at("1495")).granted);
        for (auto key : {"1565", "1635"}) {
            const auto checked = replay_frame(graph, router, planner, later.at(key));
            CHECK(checked.blocking_robot == routes[four].robot);
            CHECK(checked.released_nodes == 3); // Только до n071.
        }
    }
    SECTION("an unavailable exit cannot win") {
        fleet.push_back({"parked", graph.map_id, "n043", true, false, 0.55});
        REQUIRE_FALSE(can_stop(two, 9));
        const auto first = choose();
        REQUIRE(first);
        CHECK(first->member == ten);
        CHECK(first->edges == 4);
    }
    SECTION("priority and a missing confirmation both override the forecast") {
        ++bids[ten].rank.score;
        stops[ten].rank = bids[ten].rank;
        const auto senior = choose();
        REQUIRE(senior);
        CHECK(senior->member == ten);
        --bids[ten].rank.score;
        stops[ten].rank = bids[ten].rank;
        stops[two].ready = false;
        const auto pending = choose();
        REQUIRE(pending);
        CHECK(pending->member == ten);
    }
}

TEST_CASE("A separate journal close keeps the issued departure order",
          "[passage-order][departure-pause][departure-wait][group-passage][decision-replay]") {
    using namespace std::chrono_literals;
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto saved = json::parse(std::ifstream(dir / "departure_pause.json"));
    const auto& f = saved.at("decision");
    std::map<std::string, ProtectedRoute> bases;
    for (const auto& r : saved.at("closing").get<std::vector<ProtectedRoute>>())
        bases.emplace(r.robot, r);

    // Очередь восстановлена расчётом на первом кадре WSL. В журнале есть
    // сама выдача лидеру, но нет внутренней таблицы MissionRunner.
    DepartureOrder order{.map = f.at("wanted").at("map"), .version = 10, .revision = 1, .epoch = 8};
    for (const auto& e : saved.at("calculated"))
        order.sequence.push_back({e.at("robot"), e.at("key"), e.at("anchor"), e.at("edges")});
    REQUIRE(order.issued(bases.at("amr-06")));
    PassageOrder passage;
    passage.begin(8, [](const auto&) { return true; });
    REQUIRE(passage.issued(order, bases.at("amr-06"), 1));
    const auto view = passage.view();
    const auto& orders = view.orders;
    const auto& turns = view.turns;

    // Между выдачей и развилкой закончилась clear. Её резерв ещё в таблице.
    std::map<std::string, int> jobs{{"clear", 0}};
    std::map<std::string, fms::v1::MissionStatus> reports;
    auto& done = reports["clear"];
    done.set_mission_id("clear");
    done.set_robot_id("amr-02");
    done.set_state(fms::v1::MISSION_STATE_COMPLETED);
    auto* step = done.add_steps();
    step->set_node_id("s0");
    step->set_state(fms::v1::STEP_STATE_COMPLETED);
    GroupTurnPause pause{reports, bases, 8, {}};
    bool ready = true;
    std::string offline;
    const auto hold = [&] {
        return passage.pause(pause, ready, jobs, [&](const auto& id) { return jobs.at(id); },
            [&](const auto& robot) { return robot != offline; });
    };

    SECTION("same snapshot with and without the order") {
        // Пока нет активного ожидания, подсказка не блокирует независимый выезд.
        CHECK(hold().empty());
        CHECK(hold().empty());
        REQUIRE(orders.contains("amr-06"));
        const auto map = json::parse(std::ifstream(dir / "v10_detour_fork.json")).at("map");
        const auto graph = read_map(map);
        const auto speed = map.at("speed").get<double>();
        routing::Router router(graph, speed);
        const TimedDetourPlanner planner(graph, speed);
        const auto choice = replay_frame(graph, router, planner, f, false);
        REQUIRE(choice.detour);
        REQUIRE(graph.nodes[choice.detour->nodes[1]].id == "n069");
        const auto wait = read_detour_wait(f, {});
        REQUIRE(wait);
        const auto held = f.at("held").get<std::vector<ProtectedRoute>>();
        const auto lead = std::ranges::find(held, wait->blocker, &ProtectedRoute::robot);
        REQUIRE(lead != held.end());
        const auto motion = read_motion(f, *lead);
        const auto request = [](const json& row) {
            return ReadyPassage{row.at("wanted").get<ProtectedRoute>(), {row.at("rank"), row.at("wait_ms")}};
        };
        const auto self = request(f);
        const std::array peers{request(saved.at("peer"))};
        TrafficPassages claims;
        for (const auto& r : held)
            for (auto v : std::span(r.nodes).subspan(r.reached))
                claims.add(r.map, graph.nodes[v].id, r.robot, TrafficPassages::Part::Retained);
        const auto& other = peers.front().path;
        for (auto v : std::span(other.nodes).subspan(other.reached + 1))
            claims.add(other.map, graph.nodes[v].id, other.robot, TrafficPassages::Part::UnreleasedTail);
        const auto safe = [&](auto v) { return claims.can_wait(graph.map_id, graph.nodes[v].id, self.path.robot); };
        const auto choose = [&](const DepartureOrder* hint) {
            return group_detour(planner.grant_window, self, *choice.detour, f.at("window_edges"),
                *lead, motion, peers, {}, safe, hint, &*wait);
        };
        CHECK_FALSE(choose(nullptr));
        auto turn = choose(&orders.at("amr-06"));
        REQUIRE(turn);
        CHECK(turn->until == wait->until);
        CHECK(graph.nodes[turn->route.nodes.back()].id == "n044");
        CHECK(graph.nodes[turn->exit_node].id == "n043");
        CHECK(graph.nodes[turn->route.nodes[self.path.reached + 1]].id == "n008");
        CHECK(turn->review(graph, f.at("occupants").get<std::vector<TrafficOccupant>>(),
                           held, motion, {}) == GroupTurn::Next::Hold);

        // Повторная пауза сохраняет остаток срока и удерживает обе заявки.
        for (const auto& r : held) bases.at(r.robot) = r;
        REQUIRE(passage.consider("main", *turn, [&](const auto&, auto& proposed) {
            return proposed.review(graph, f.at("occupants").get<std::vector<TrafficOccupant>>(),
                                   held, motion, {});
        }));
        pause.now += 100ms;
        CHECK(hold() == std::set<std::string>{self.path.key, peers.front().path.key});
        CHECK_FALSE(turns.at("main").closing_leader);
        CHECK(turns.at("main").until == wait->until);
        pause.now = wait->until;
        CHECK(hold().empty());
        CHECK_FALSE(turns.at("main").active);
        return;
    }
    SECTION("lost snapshot") { ready = false; }
    SECTION("missing checkpoint") { jobs.clear(); }
    SECTION("missing leader") { bases.erase("amr-06"); }
    SECTION("different map version") { ++bases.at("amr-03").version; }
    SECTION("failed mission") { done.set_state(fms::v1::MISSION_STATE_FAILED); }
    SECTION("new stream") { ++pause.epoch; }
    SECTION("different attempt") { ++jobs.at("clear"); }
    SECTION("unverified second job") { jobs.emplace("unknown", 0); }
    SECTION("leader route changed") { bases.at("amr-06").edges.back()++; }
    SECTION("peer stopped reporting") { offline = "amr-01"; }
    SECTION("peer closed") {
        reports["peer"] = done;
        reports["peer"].set_mission_id("peer");
        reports["peer"].set_robot_id("amr-01");
        jobs.emplace("peer", 0);
    }
    CHECK(hold().empty());
    CHECK(orders.empty());
}

TEST_CASE("Two ways around the first opposing passage on v10",
          "[route-alternatives][decision-replay]") {
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto map = json::parse(std::ifstream(dir / "v10_detour_fork.json")).at("map");
    const auto data = json::parse(std::ifstream(dir / "v10_departure_wait.json"));
    const auto g = read_map(map);
    routing::Router router(g, map.at("speed").get<double>());
    const auto& frame = data.at("decision");
    const auto plan = frame.at("wanted").get<ProtectedRoute>();
    const auto peer = data.at("peer").at("wanted").get<ProtectedRoute>();
    const auto held = frame.at("held").get<std::vector<ProtectedRoute>>();
    auto names = [&](auto nodes) {
        std::vector<std::string> ids;
        for (auto v : nodes) ids.push_back(g.nodes.at(v).id);
        return ids;
    };
    auto tail = [&](const ProtectedRoute& p) {
        const auto it = std::ranges::find(held, p.robot, &ProtectedRoute::robot);
        REQUIRE(it != held.end());
        return names(std::span(p.nodes).subspan(it->edges.size()));
    };
    // №1 уже получила base до n070. №4 идёт ей навстречу от n055.
    const auto base = std::ranges::find(held, plan.robot, &ProtectedRoute::robot);
    REQUIRE(base != held.end());
    const auto shared = opposing_passage_edges(tail(plan), tail(peer));
    REQUIRE(shared.count() == 4);
    RouteAlternatives planner;
    const AlternativeRequest q{g, router, *base, plan, shared};
    const auto batch = planner.cycle(std::span(&q, 1));
    const auto& result = batch.results.at(0);
    REQUIRE_FALSE(result.pending);
    REQUIRE(result.paths.size() == 2);
    const auto& a = result.paths[0];
    const auto& b = result.paths[1];
    CHECK(names(a.nodes) == std::vector<std::string>{"n070","n008","n050","n007","n047","n072",
        "n046","n049","n082","n081","n080","n023","n063"});
    CHECK(names(b.nodes) == std::vector<std::string>{"n070","n008","n040","n071","n009","n048",
        "n083","n049","n082","n081","n080","n023","n063"});
    CHECK(std::abs(a.seconds - 48.56004) < 0.0001);
    CHECK(std::abs(b.seconds - 49.08793) < 0.0001);
    CHECK(router.path_seconds(a.edges) == a.seconds);
    CHECK(router.path_seconds(b.edges) == b.seconds);
}

static void run_saved_route_test(bool live) {
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto data = json::parse(std::ifstream(dir / "v10_route_evaluation.json"));
    const auto map = json::parse(std::ifstream(dir / "v10_detour_fork.json")).at("map");
    const auto g = read_map(map);
    routing::Router router(g, map.at("speed").get<double>());
    const GrantWindow window(g, map.at("speed").get<double>());

    // В 1702 проверяем альтернативное решение ДО выдачи №1 пути через n006.
    const int frame = GENERATE(1700, 1701, 1702);
    CAPTURE(frame);
    std::map<std::string, ProtectedRoute> held;
    auto fleet = data.at("occupants").get<std::vector<TrafficOccupant>>();
    for (const auto& p : data.at("held").get<std::vector<ProtectedRoute>>()) held[p.robot] = p;
    if (frame != 1701) {
        const auto& delta = data.at(frame == 1700 ? "before" : "after");
        for (const auto& p : delta.at("held").get<std::vector<ProtectedRoute>>()) held.at(p.robot) = p;
        for (const auto& r : delta.at("occupants").get<std::vector<TrafficOccupant>>()) {
            const auto it = std::ranges::find(fleet, r.robot, &TrafficOccupant::robot);
            REQUIRE(it != fleet.end());
            *it = r;
        }
    }
    const auto saved = held;
    auto plans = data.at("plans").get<std::array<ProtectedRoute, 3>>();
    for (auto& p : plans) p.reached = held.at(p.robot).reached;
    const auto& [one, four, ten] = plans;
    const auto& base = held.at(one.robot);
    const auto& moving = held.at(ten.robot);
    const auto eta = window.remaining_time(std::span(moving.edges).subspan(moving.reached), {0, 1.});
    const std::array<RouteMember, 3> order{{{ten, eta}, {one, 0}, {four, 0}}};

    // Маску встречного участка получаем из путей №1 и №4.
    const auto names = [&](const ProtectedRoute& p) {
        std::vector<std::string> ids;
        for (auto n : std::span(p.nodes).subspan(held.at(p.robot).edges.size()))
            ids.push_back(g.nodes[n].id);
        return ids;
    };
    const AlternativeRequest q{g, router, base, one, opposing_passage_edges(names(one), names(four))};
    const auto paths = RouteAlternatives{}.cycle(std::span(&q, 1)).results.at(0);
    REQUIRE(paths.paths.size() == 2);
    RouteScene scene{g, router, window, fleet, held, {}, [](const auto&, auto, auto) { return true; }};
    const auto choice = compare_routes(scene, order, 1, paths);
    REQUIRE(choice.scores.size() == 3);
    for (const auto& score : choice.scores) {
        REQUIRE(score);
        REQUIRE(score->preview.size() == 3);
        CHECK_FALSE(joint_base_issue(g, router, fleet, held, score->preview, {}));
        CHECK(score->waits.front() == 0); // Движение №10 до конца base не является простоем.
    }
    const auto& direct = *choice.scores[0];
    const auto& via = *choice.scores[1];
    const auto& other = *choice.scores[2];
    const auto stop = [&](const RouteScore& score, std::size_t i) {
        return g.nodes.at(score.preview[i].nodes.back()).id;
    };
    CHECK_FALSE(other.usable); // Через n040 нельзя уйти за развилку из-за №10.
    CHECK(stop(other, 1) == "n070");
    CHECK(held == saved);
    if (live) {
        // Очередь из кадра 1700. №2 получил n043 и остаётся в held.
        const auto& leader = held.at("amr-06");
        GroupTurn turn;
        turn.route = one;
        turn.route.edges.resize(one.reached + 6);
        turn.route.nodes.resize(turn.route.edges.size() + 1);
        turn.leader = leader.robot;
        turn.key = leader.key;
        turn.leave = 9;
        turn.exit_node = leader.nodes.at(turn.leave);
        turn.revision = 1;
        turn.until = Clock::time_point{} + std::chrono::seconds(10);
        auto& agreed = turn.order.emplace();
        agreed.map = g.map_id;
        agreed.version = g.version;
        agreed.sequence.push_back({leader.robot, leader.key, 0,
                                   {leader.edges.begin(), leader.edges.begin() + 9}});
        TrafficPassages claims;
        TurnRoutes::Entries entries;
        for (const auto& member : order) {
            const auto& p = member.plan;
            const auto at = held.at(p.robot).edges.size();
            // Кадр 1364. В момент выбора очереди границы ещё были 0, 0 и 4.
            const std::size_t old = p.robot == four.robot ? 4 : 0;
            const auto end = std::min(p.edges.size(), old + GrantWindow::intersection_lookahead);
            agreed.sequence.push_back({p.robot, p.key, old, {p.edges.begin() + old, p.edges.begin() + end}});
            for (auto k = at + 1; k < p.nodes.size(); ++k)
                entries.emplace(std::pair{std::string_view(g.map_id), std::string_view(g.nodes[p.nodes[k]].id)}, p.robot);
            for (auto k = p.reached; k < p.nodes.size(); ++k)
                claims.add(g.map_id, g.nodes[p.nodes[k]].id, p.robot,
                    k <= at ? TrafficPassages::Part::Retained : TrafficPassages::Part::UnreleasedTail);
        }
        scene.can_stop = [&](const auto& p, auto at, auto replaced) {
            return at == p.edges.size() || claims.can_wait(g.map_id, g.nodes[p.nodes[at]].id, p.robot, replaced);
        };

        // Два сообщения State №10. Берём возраст сообщения на момент расчёта.
        constexpr auto age = DetourTiming::state_interval;
        const ForecastPose pose = frame == 1700
            ? ForecastPose{age - 3782, 28.030301148, -28.846485947, 1.448750458}
            : ForecastPose{age - (frame == 1701 ? 1604 : 5805), 33.391553276, -28.737592079, -0.068962089};
        const TrafficForecast forecast(g, map.at("speed").get<double>());
        auto motion = forecast.progress_at(g, moving.edges, moving.reached, pose, 0.5);
        REQUIRE(motion);
        const auto left = std::span(moving.edges).subspan(moving.reached);
        motion->confirmed_edges = left.size();
        const auto arrival = window.confirmed_approach_time(left, *motion, age);
        REQUIRE(arrival);
        const auto read = [&](const auto& b) -> std::optional<TurnRoutes::Approach> {
            const auto p = std::ranges::find(plans, b.robot, &ProtectedRoute::robot);
            if (p == plans.end()) return {};
            return TurnRoutes::Approach{*p, b.robot == ten.robot ? *arrival : 0};
        };
        const auto routes = TurnRoutes::collect(turn, held, read);
        REQUIRE(routes);
        const auto query = routes->request(g, router, held);
        RouteAlternatives search;
        const auto batch = std::span(&query, 1);
        CHECK_FALSE(routes->select(scene, search.cycle(batch, 1).results.at(0), entries));
        const auto result = search.cycle(batch).results.at(0);
        REQUIRE(result.paths.size() == 2);
        CHECK(result.paths[0].nodes == paths.paths[0].nodes);
        CHECK(result.paths[1].nodes == paths.paths[1].nodes);

        auto external = entries;
        external.emplace(std::pair{std::string_view(g.map_id), "n047"}, "newcomer");
        CHECK_FALSE(routes->select(scene, result, external));

        // Пробуем отправить ровно одну команду. До её принятия база не меняется.
        std::vector<ProtectedRoute> bases;
        for (const auto& [id, route] : held) bases.push_back(route);
        const DetourObservation state{.moving_order=DetourOrder{g.version, 1},
                                      .confirmed_exit_edges=leader.edges.size() - leader.reached};
        // Если очередь команд отклонила замену, сохраняем исходный срок.
        auto retry = turn;
        auto refused = retry.advance(g, fleet, bases, state, {}, [](auto&, auto&) { return true; },
                                     [] { return false; });
        CHECK(refused == (frame == 1702 ? GroupTurn::Next::Grant : GroupTurn::Next::Hold));
        CHECK(retry.until == turn.until);
        auto expired = turn;
        CHECK(expired.advance(g, fleet, bases, state, turn.until,
            [](auto&, auto&) { FAIL("expired direct"); return false; },
            [] { FAIL("expired replacement"); return false; }) == GroupTurn::Next::Replan);

        int direct_calls = 0, replacements = 0;
        const auto next = turn.advance(g, fleet, bases, state, {}, [&](auto&, auto&) {
            ++direct_calls;
            return true;
        }, [&] {
            const auto grant = routes->select(scene, result, entries);
            if (!grant) return false;
            const auto& path = result.paths.at(grant->path);
            CHECK(grant->count == 6);
            CHECK(g.nodes.at(path.nodes.at(4)).id == "n047");
            CHECK(g.nodes.at(path.nodes.at(grant->count)).id == "n046");
            CHECK(grant->shared[1]);
            CHECK_FALSE(grant->shared[3]);
            ++replacements;
            return true;
        });
        CHECK(next == (frame == 1700 ? GroupTurn::Next::Hold : GroupTurn::Next::Grant));
        CHECK(replacements == (frame == 1700 ? 0 : 1));
        CHECK(direct_calls == 0);
        CHECK(held == saved);

        // Устаревший снимок не позволяет переиграть выдачу.
        turn.active = true;
        auto changed = turn;
        changed.order->sequence.at(1).edges.front() = one.edges.front();
        CHECK_FALSE(TurnRoutes::collect(changed, held, read));
        CHECK_FALSE(TurnRoutes::collect(turn, held, [](const auto&) {
            return std::optional<TurnRoutes::Approach>{}; // Нет свежего State.
        }));
        agreed.sequence.at(1).key += "-retry";
        CHECK_FALSE(TurnRoutes::collect(turn, held, read));
        held.at(one.robot) = turn.route;
        CHECK_FALSE(routes->select(scene, result, entries));
        return;
    }
    if (frame == 1700) {
        CHECK_FALSE(via.usable); // №2 ещё на n007. Общий подъезд не разрешает поворот.
        CHECK(choice.selected == 0);
        return;
    }
    CHECK(choice.selected == 1);
    CHECK(stop(via, 0) == "n062");
    CHECK(stop(via, 1) == "n046");
    CHECK(stop(via, 2) == (frame == 1701 ? "n055" : "n018"));
    CHECK(via.waits[2] < direct.waits[2]);
    CHECK(via.wait < direct.wait);
    CHECK(via.finish < direct.finish);
    if (frame != 1702) return;

    CHECK(stop(direct, 1) == "n044");
    CHECK(stop(direct, 2) == "n055");
    CHECK(direct.waits[2] == 25'662);
    CHECK(via.waits[2] == 12'729);
    CHECK(direct.finish == 56'768);
    CHECK(via.finish == 50'852);
    SECTION("late wait does not delay an earlier exit") {
        auto later = order;
        later[0].to_boundary = eta + 5'000;
        const auto slow = compare_routes(scene, later, 1, paths);
        REQUIRE(slow.scores.at(0));
        CHECK(slow.scores[0]->waits[1] > direct.waits[1]);
        CHECK(slow.scores[0]->waits[2] == direct.waits[2]);
    }
    SECTION("candidate order does not decide the route") {
        auto swapped = paths;
        std::swap(swapped.paths[0], swapped.paths[1]);
        CHECK(compare_routes(scene, order, 1, swapped).selected == 2);
    }
    SECTION("holding closer is impossible") {
        scene.can_stop = [&](const auto& p, auto at, auto) { return g.nodes[p.nodes[at]].id != "n018"; };
        const auto limit = compare_routes(scene, order, 1, paths);
        REQUIRE(limit.scores.at(1));
        CHECK(stop(*limit.scores[1], 2) == "n055");
        CHECK(limit.scores[1]->waits[2] > via.waits[2]);
    }
    SECTION("stale branch after an actual extension") {
        held.at(one.robot) = direct.preview[1];
        const auto keep = compare_routes(scene, order, 1, paths);
        CHECK(keep.selected == 0);
        CHECK(held.at(one.robot) == direct.preview[1]);
    }
    SECTION("an idle robot blocks the exit after the turn") {
        fleet.push_back({.robot="parked", .map=g.map_id, .node="n046", .stationary=true, .radius=0.55});
        scene.fleet = fleet;
        const auto blocked = compare_routes(scene, order, 1, paths);
        REQUIRE(blocked.scores.at(1));
        CHECK_FALSE(blocked.scores[1]->usable);
        CHECK(blocked.selected == 0);
    }
    SECTION("pending, missing ETA or a different goal") {
        auto stale = paths;
        stale.pending = true;
        CHECK(compare_routes(scene, order, 1, stale).selected == 0);
        stale.pending = false;
        stale.paths[0].nodes.back() = base.nodes.front();
        CHECK(compare_routes(scene, order, 1, stale).selected == 0);
        auto unknown = order;
        unknown[0].to_boundary.reset();
        CHECK(compare_routes(scene, unknown, 1, paths).selected == 0);
    }
}

TEST_CASE("A slow neighbour cannot hide an expensive detour", "[route-evaluation]") {
    const RouteScore direct{.finish=90'000, .wait=10'000, .drive=20'000};
    RouteScore other{.finish=90'000, .wait=8'000, .drive=30'000};
    CHECK_FALSE(other.pays_off(direct));
    other.drive = 21'000;
    CHECK(other.pays_off(direct));
    other.penalty = 1'000;
    CHECK_FALSE(other.pays_off(direct));
}

TEST_CASE("Compare direct and both alternatives without releasing a live base",
          "[route-evaluation][decision-replay]") {
    run_saved_route_test(false);
}

TEST_CASE("Use the active departure order before granting the direct route",
          "[turn-routes][decision-replay]") {
    run_saved_route_test(true);
}

TEST_CASE("v10 lets the first visitor clear the common entrance before the next arrives",
          "[service-turn][decision-replay]") {
    std::ifstream in(std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_service_turn.json");
    REQUIRE(in.is_open());
    const auto data = json::parse(in);
    const auto g = read_map(data.at("map"));
    const auto speed = data.at("map").at("speed").get<double>();
    routing::Router router(g, speed);
    const GrantWindow window(g, speed);
    const auto id = [&](const char* name) { return g.node_index.at(name); };
    const auto& frames = data.at("cases");
    const auto path = frames.at(1).at("wanted").get<ProtectedRoute>();
    std::optional<ServiceTurn> saved;
    REQUIRE(frames.size() == 2);
    for (const auto& frame : frames) {
        CAPTURE(frame.at("frame"));
        const auto fleet = frame.at("occupants").get<std::vector<TrafficOccupant>>();
        const auto bases = frame.at("held").get<std::vector<ProtectedRoute>>();
        const auto claims = frame.at("claims").get<std::vector<std::uint32_t>>();
        const auto parked = frame.at("parked").get<std::vector<std::uint32_t>>();
        std::vector<ParkingContinuation> exits;
        for (const auto& e : frame.at("exits"))
            exits.push_back({e.at(0), e.at(1), false, e.at(2).get_ref<const std::string&>()});
        const ServiceDepartureLimits limits{window, parked, exits,
            [&](auto node) { return !std::ranges::contains(claims, node); }};
        if (frame.at("frame") == 1072) {
            // До въезда №2 ещё на n048. №11 ждёт у n071.
            std::map<std::string, ProtectedRoute> held;
            for (const auto& base : bases) held.emplace(base.robot, base);
            const auto entry = frame.at("wanted").get<ProtectedRoute>();
            REQUIRE(FixedRouteGate{}.check(g, fleet, bases, entry).granted);
            auto exit = service_departure_route(g, router, path, id("n009"), fleet, held, true, &limits);
            REQUIRE(exit);
            REQUIRE(exit->nodes == std::vector<std::uint32_t>{id("n060"),id("n009"),id("n048")});
            saved = ServiceTurn{path.key, exit->edges[1]};
            continue;
        }
        // После прибытия выдаём только два ребра. Дальняя цель остаётся в horizon.
        REQUIRE(frame.at("frame") == 1578);
        REQUIRE(saved);
        const auto via = service_turn(g, router, path, fleet, bases, limits, &*saved);
        REQUIRE(via);
        REQUIRE(via->released_edges == 2);
        CHECK(via->route.nodes.at(2) == id("n048"));
        CHECK(via->route.nodes.back() == id("n065"));
        auto next = *saved;
        next.key += "/other";
        CHECK_FALSE(service_turn(g, router, path, fleet, bases, limits, &next));

        // №11 не может въехать, пока №2 занимает общую полосу.
        const auto first = std::span(via->route.nodes).first(3);
        const std::array peer{id("n071"), id("n009"), id("n060")};
        const std::array pair{
            StoppedPassage{first, {}, opposing_edges_for<std::uint32_t>(first, peer), true},
            StoppedPassage{peer, {}, opposing_edges_for<std::uint32_t>(peer, first), true}};
        const auto pass = plan_opposing_passage(window, {}, pair, [&](auto i, auto end) {
            return limits.can_wait(pair[i].nodes[end]);
        });
        REQUIRE(pass);
        CHECK(pass->member == 0);
        CHECK(pass->edges == 2);
    }
}

TEST_CASE("Only confirmed travel counts as a return", "[confirmed-return]") {
    // A → B → A → C. Последние рёбра уже выданы, но робот ещё в B.
    ProtectedRoute base;
    base.nodes = {7, 0, 7, 8};
    base.edges = {2, 3, 4};
    base.reached = 1;
    CHECK_FALSE(replay::confirmed_return_via(base));
    base.reached = 2;
    CHECK(replay::confirmed_return_via(base) == 0u);
    base.reached = 3;
    CHECK_FALSE(replay::confirmed_return_via(base));
}

TEST_CASE("A branch opens after the first grant on v10", "[confirmed-return][decision-replay]") {
    std::ifstream in(std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_confirmed_return.json");
    REQUIRE(in.good());
    const auto data = json::parse(in);
    const auto graph = read_map(data.at("map"));
    const auto speed = data.at("map").at("speed").get<double>();
    TimedDetourPlanner planner(graph, speed);
    routing::Router router(graph, speed);
    const auto id = [&](const char* name) { return graph.node_index.at(name); };
    const auto play = [&](const char* key) {
        CAPTURE(key);
        return replay_frame(graph, router, planner, data.at(key));
    };
    const auto base_at = [&](const char* key) {
        const auto& frame = data.at(key);
        const auto held = frame.at("held").get<std::vector<ProtectedRoute>>();
        const auto who = frame.at("wanted").at("robot").get<std::string>();
        const auto it = std::ranges::find(held, who, &ProtectedRoute::robot);
        REQUIRE(it != held.end());
        return *it;
    };

    // 9в. Первый план ведёт дальше через n070. В base вошли два ребра.
    const auto first = play("1439");
    REQUIRE_FALSE(first.detour);
    CHECK(first.blocking_robot == "amr-06");
    REQUIRE(data.at("1439").at("window_edges") == 2);
    CHECK(data.at("1439").at("wanted").at("nodes").at(3) == id("n070"));
    const auto issued = base_at("1584");
    REQUIRE(issued.reached == 2);
    REQUIRE(issued.nodes.at(1) == id("n051"));
    REQUIRE(issued.nodes.at(2) == id("n069"));
    CHECK_FALSE(replay::confirmed_return_via(issued));

    // 9г даёт реальный путь через n017. Проверяем его на резервах 9в.
    // Возвращаем только физическую доступность, без разрешения на движение.
    const auto probe = [&](const char* key, ProtectedRoute path) {
        const auto& frame = data.at(key);
        const auto held = frame.at("held").get<std::vector<ProtectedRoute>>();
        const auto fleet = frame.at("occupants").get<std::vector<TrafficOccupant>>();
        path.reached = frame.at("wanted").at("reached").get<std::size_t>();
        return FixedRouteGate{}.plan_extension(graph, fleet, held, path, [](auto) { return false; });
    };
    REQUIRE(play("588").granted);
    const auto direct = data.at("588").at("wanted").get<ProtectedRoute>();
    REQUIRE(direct.nodes.at(2) == id("n017"));
    auto branch = data.at("1439").at("wanted").get<ProtectedRoute>();
    REQUIRE(branch.nodes.back() == direct.nodes.back());
    branch.nodes = direct.nodes;
    branch.edges = direct.edges;
    const auto blocked = probe("1439", branch);
    CHECK(blocked.blocking_robot == "amr-01");
    CHECK(branch.nodes.at(blocked.free_nodes) == id("n004"));

    // На ходу нельзя убрать уже выданное ребро n051 → n069.
    play("1501");
    play("1504");
    CHECK_THROWS_AS(probe("1504", branch), std::invalid_argument);
    const auto actual = data.at("1628").at("wanted").get<ProtectedRoute>();
    const auto before = probe("1501", actual);
    CHECK(actual.nodes.at(before.free_nodes) == id("n005"));
    const auto open = probe("1504", actual);
    REQUIRE(open.granted);
    CHECK(open.released_nodes == actual.nodes.size());

    // У границы base разрешён возврат. Следующий State подтверждает его.
    const auto turn = play("1584");
    REQUIRE(turn.detour);
    CHECK(turn.detour->nodes.at(0) == id("n069"));
    CHECK(turn.detour->nodes.at(1) == id("n051"));
    CHECK(turn.detour->nodes.at(2) == id("n017"));
    play("1628");
    const auto returned = base_at("1628");
    REQUIRE(returned.key == issued.key);
    CHECK(replay::confirmed_return_via(returned) == id("n069"));
}

TEST_CASE("Choose the exit before granting the turn on v10", "[branch-choice][decision-replay]") {
    std::ifstream in(std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_confirmed_return.json");
    REQUIRE(in.good());
    const auto data = json::parse(in);
    const auto graph = read_map(data.at("map"));
    const auto speed = data.at("map").at("speed").get<double>();
    TimedDetourPlanner planner(graph, speed);
    routing::Router router(graph, speed);
    const auto id = [&](const char* name) { return graph.node_index.at(name); };
    auto frame = data.at("1439");
    const auto& other = data.at("588");
    const auto wanted = frame.at("wanted").get<ProtectedRoute>();
    const auto held = frame.at("held").get<std::vector<ProtectedRoute>>();
    const auto fleet = frame.at("occupants").get<std::vector<TrafficOccupant>>();

    // В старом кадре нет этих запросов. Строки 468 и 471 журнала MQTT
    // подтверждают движение и остаток base. Прочие выезды считаем неизвестными.
    for (const auto& peer : held) frame["observations"][peer.robot] = replay::observation({});
    frame["observations"]["amr-06"] = replay::observation({
        .moving_order = DetourOrder{10, 1}, .confirmed_exit_edges = 8});
    frame["observations"]["amr-01"] = replay::observation({
        .moving_order = DetourOrder{10, 3}, .confirmed_exit_edges = 2});
    // Моделируем допуск n017 по кадру 588. Готовых встречных у входа нет.
    const auto out = std::to_string(id("n017"));
    frame["compare_branches"] = true;
    frame["can_wait"][out] = other.at("can_wait").at(out);
    frame["branch_stops"][out] = other.at("parking").at("2");
    frame["branch_stops"][std::to_string(id("n069"))] = frame.at("parking").at("2");
    frame["ready_opposing"] = json::array({
        {{"path", wanted.nodes}, {"queued", false}},
        {{"path", other.at("wanted").at("nodes")}, {"queued", false}}});
    const auto choice = replay_frame(graph, router, planner, frame, false);
    CAPTURE(choice.reason);
    REQUIRE(choice.detour);
    CHECK(choice.detour->nodes == other.at("wanted").at("nodes").get<std::vector<std::uint32_t>>());
    REQUIRE(choice.released_nodes == 3);
    const auto me = std::ranges::find(held, wanted.robot, &ProtectedRoute::robot);
    REQUIRE(me != held.end());
    CHECK(FixedRouteGate{}.detour_approach_clear(graph, fleet, held, *me, *choice.detour, 2,
        [&](auto v) { return v == id("n017"); }));
    // Дальняя часть ещё занята. Выдавать её целиком нельзя.
    auto full = wanted;
    full.nodes = choice.detour->nodes;
    full.edges = choice.detour->edges;
    CHECK_FALSE(FixedRouteGate{}.check(graph, fleet, held, full).granted);

    // Варианты допуска к остановке до следующего перекрёстка n012.
    const auto next = std::to_string(id("n084"));
    frame["branch_stops"][out] = false;
    frame["can_wait"][next] = true;
    frame["branch_stops"][next] = true;
    const auto later = replay_frame(graph, router, planner, frame, false);
    REQUIRE(later.detour);
    REQUIRE(later.released_nodes == 4);
    CHECK(later.detour->nodes.at(3) == id("n084"));
    frame["branch_stops"][next] = false;
    CHECK_FALSE(replay_frame(graph, router, planner, frame, false).detour);
}

TEST_CASE("Two occupied branches share one waiting budget", "[branch-choice]") {
    // P → X → B → U → G или P → X → D → V → G. Соседи уезжают из U и V.
    Graph g;
    g.map_id = "fork";
    g.version = 2;
    g.nodes = {{"P",0,0}, {"X",1,0}, {"B",2,1}, {"D",2,-1}, {"U",3,1},
               {"V",3,-1}, {"G",4,0}, {"W",3,3}, {"Z",3,-3}};
    for (std::uint32_t i = 0; i < g.nodes.size(); ++i) g.node_index.emplace(g.nodes[i].id, i);
    g.edges = {{"PX",0,1,1}, {"XB",1,2,1}, {"BU",2,4,1}, {"UG",4,6,1},
               {"XD",1,3,1}, {"DV",3,5,1}, {"VG",5,6,1}, {"UW",4,7,14}, {"VZ",5,8,14}};
    const ProtectedRoute path{"A","a","fork",2,{0,1,2,4,6},{0,1,2,3}};
    const std::vector<ProtectedRoute> held{{"A","a","fork",2,{0},{}},
        {"B","b","fork",2,{4,7},{7}}, {"C","c","fork",2,{5,8},{8}}};
    const std::vector<TrafficOccupant> fleet{{"A","fork","P",true,true},
        {"B","fork","U",false,true}, {"C","fork","V",false,true}};
    DetourObservation moving{.moving_order = DetourOrder{2, 1}, .confirmed_exit_edges = 1};
    auto neighbor = moving;
    bool denied = false, opposed = false, can_stay = true;
    bool hold = false, change = false;
    std::uint64_t elapsed = 0;
    SECTION("both roads are slow") { hold = true; }
    SECTION("repeated State cannot restart the wait") { elapsed = DetourTiming::max_exit_wait; }
    SECTION("do not wait on someone else's exit") { can_stay = false; }
    SECTION("short wait on the original route") { g.edges[7].length = 2; }
    SECTION("earlier exit on the other road") { g.edges[8].length = 2; change = true; }
    SECTION("the gain does not cover the extra cost") { g.edges[8].length = 2; g.edges[5].cost = 12; }
    SECTION("parked robot") { neighbor = {}; }
    SECTION("no confirmed departure") { neighbor.confirmed_exit_edges = 0; }
    SECTION("old map") { neighbor.moving_order->map_version = 1; }
    SECTION("no safe exit after X") { g.edges[8].length = 2; denied = true; }
    SECTION("the opposing queue has priority") { g.edges[8].length = 2; opposed = true; }

    routing::Router router(g, 1);
    TimedDetourPlanner planner(g, 1);
    // Второе сообщение на той же границе не даёт ещё десять секунд.
    GrantWait wait;
    const auto now = GrantWait::Clock::time_point{} + std::chrono::milliseconds(elapsed);
    wait.observe({0,1,0}, true, {});
    wait.observe({0,1,0}, true, now);
    DetourTiming timing{planner, [&](const ProtectedRoute& peer) {
        return peer.robot == "C" ? neighbor : moving;
    }, now};
    timing.branch.emplace(wait.rank(0, now).wait_ms, [&](auto n) { return !(denied && n == 3); });
    timing.ready_opposing = [&](auto nodes) { return opposed && nodes[2] == 3; };
    const auto decision = FixedRouteGate{}.plan_extension(g, fleet, held, path,
        [&](auto n) { return n != 0 || can_stay; }, &router, &timing, false, &planner.grant_window, true);
    CAPTURE(decision.reason);
    CHECK(decision.hold_before_fork(2, false) == hold);
    CHECK_FALSE(decision.hold_before_fork(2, true));
    CHECK_FALSE(decision.hold_before_fork(1, false));
    CHECK(decision.detour.has_value() == change);
    CHECK(decision.released_nodes == 3);
}

TEST_CASE("A new crossing owner must clear the node within the original wait",
          "[exit-handover][decision-replay]") {
    using namespace std::chrono_literals;
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto frames = json::parse(std::ifstream(dir / "v10_exit_handover.json"));
    const auto map = json::parse(std::ifstream(dir / "v10_detour_fork.json")).at("map");
    const auto graph = read_map(map);
    const auto speed = map.at("speed").get<double>();
    TimedDetourPlanner planner(graph, speed);
    routing::Router router(graph, speed);
    const auto start = Clock::time_point{};
    const auto plan = [&](json f, const DetourWait* prior = nullptr, std::chrono::milliseconds dt = 0ms) {
        // Следующий кадр получает решение нового кода и те же абсолютные сроки.
        if (prior) f["prior_wait"] = replay::wait_record(prior, start + dt);
        return replay_frame(graph, router, planner, f, false, start + dt);
    };
    const auto waiting = [](const GateResult& r, const char* owner) {
        CAPTURE(r.reason);
        REQUIRE_FALSE(r.granted);
        REQUIRE_FALSE(r.detour);
        REQUIRE(r.wait);
        CHECK(r.wait->blocker == owner);
        return *r.wait;
    };

    SECTION("11: accepted departure, then driving 75 ms later") {
        const auto first = waiting(plan(frames.at("118")), "amr-03");
        REQUIRE(first.review);
        CHECK(first.review->until == start + 1s);
        CHECK(first.continuation_deadline == start + 14351ms);
        const auto moving = waiting(plan(frames.at("121"), &first, 75ms), "amr-03");
        REQUIRE(moving.blocker_order);
        CHECK(moving.blocker_order->revision == 3);
        CHECK(moving.until <= start + 14351ms);
        CHECK(moving.until > start + 2087ms); // Старый короткий срок относился к AMR 06.
    }
    SECTION("a moving successor needs no second start window") {
        auto f = frames.at("121");
        f["prior_wait"] = frames.at("118").at("prior_wait");
        const auto moving = waiting(plan(f), "amr-03");
        REQUIRE(moving.blocker_order);
        CHECK_FALSE(moving.review);
        CHECK(moving.until == start + 14351ms);
    }
    SECTION("the old order belongs only to its own robot") {
        auto f = frames.at("118");
        f["prior_wait"]["blocker_order"] = {{"map_version", 10}, {"revision", 2}};
        const auto next = waiting(plan(f), "amr-03");
        CHECK_FALSE(next.blocker_order);
        CHECK_FALSE(next.continuation_deadline);
        CHECK(next.until == start + 2087ms);
    }
    SECTION("7: the old owner stopped beyond the crossing") {
        const auto boundary = waiting(plan(frames.at("630")), "amr-05");
        REQUIRE(boundary.review);
        auto f = frames.at("632");
        const auto next = waiting(plan(f, &boundary, 209ms), "amr-01");
        REQUIRE(next.review);
        CHECK(next.review->until == boundary.review->until);
        CHECK(next.until == boundary.until);
        // Проверяем также исходный остаток из журнала без пересчёта времени кадра.
        const auto recorded = waiting(plan(f), "amr-01");
        REQUIRE(recorded.review);
        CHECK(recorded.review->until == start + 794ms);
        // Следующий State из MQTT. Остальные резервы оставляем как в кадре 632.
        f["observations"]["amr-01"] = {{"fresh", true}, {"progress", nullptr},
            {"moving_order", {{"map_version", 10}, {"revision", 5}}}, {"confirmed_exit_edges", 2}};
        const auto moving = waiting(plan(f, &recorded, 83ms), "amr-01");
        REQUIRE(moving.blocker_order);
        CHECK(moving.until <= recorded.until);
    }
    SECTION("a reservation alone or an expired budget cannot justify waiting") {
        auto f = frames.at("118");
        SECTION("no exit") { f["observations"]["amr-03"]["confirmed_exit_edges"] = 1; }
        SECTION("no State") { f["observations"]["amr-03"].erase("departure_state_ms"); }
        SECTION("insufficient time") { f["prior_wait"]["continuation_left_ms"] = 6000; }
        SECTION("expired") { f["prior_wait"]["left_ms"] = 0; }
        SECTION("different attempt") { f["prior_wait"]["base"] = "other"; }
        SECTION("opposing request") { f["ready_opposing"][0]["queued"] = true; }
        REQUIRE(plan(f).detour);
    }
    SECTION("a repeated State cannot restart the timer or hide a lost exit") {
        auto f = frames.at("632");
        const auto first = waiting(plan(f), "amr-01");
        const auto repeated = waiting(plan(f, &first, 200ms), "amr-01");
        REQUIRE(repeated.review);
        CHECK(repeated.review->until == start + 794ms);
        CHECK(plan(f, &repeated, 794ms).detour);
        auto paused = f;
        paused["observations"]["amr-01"].erase("departure_state_ms");
        CHECK(plan(paused, &repeated, 250ms).detour);
        f["observations"]["amr-01"]["confirmed_exit_edges"] = 1;
        CHECK(plan(f, &repeated, 250ms).detour);
        auto moving = frames.at("121");
        const auto pending = waiting(plan(frames.at("118")), "amr-03");
        SECTION("stale") { moving["observations"]["amr-03"]["fresh"] = false; }
        SECTION("other map") { moving["observations"]["amr-03"]["moving_order"]["map_version"] = 11; }
        REQUIRE(plan(moving, &pending, 75ms).detour);
    }
}

TEST_CASE("The same saving can justify one return edge but not three",
          "[return-cost][decision-replay]") {
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto map = json::parse(std::ifstream(dir / "v10_detour_fork.json")).at("map");
    const auto data = json::parse(std::ifstream(dir / "v10_exit_handover.json"));
    const auto id = GENERATE(121, 632);
    const auto gain = GENERATE(7., 11.);
    CAPTURE(id, gain);
    const auto& f = data.at(std::to_string(id));
    const auto plan = f.at("wanted").get<ProtectedRoute>();
    auto base = plan;
    base.edges.resize(plan.reached);
    base.nodes.resize(plan.reached + 1);
    const auto back = f.at("gate").at("detour").at("edges").get<std::vector<std::uint32_t>>();
    auto graph = read_map(map);
    const auto speed = map.at("speed").get<double>();

    // Контрольный опыт на путях из журнала. Оставляем два свободных
    // варианта и меняем только цену первого ребра прямого пути.
    for (std::uint32_t i = 0; i < graph.edges.size(); ++i)
        if (!std::ranges::contains(plan.edges, i) && !std::ranges::contains(back, i))
            graph.edges[i].max_speed = 0;
    const routing::Router original(graph, speed);
    const auto direct = std::span(plan.edges).subspan(plan.reached);
    graph.edges[direct.front()].cost += original.path_seconds(back) - original.path_seconds(direct) + gain;
    routing::Router router(graph, speed);
    const TrafficOccupant self{plan.robot, plan.map, graph.nodes[base.nodes.back()].id, true, true};
    const auto choice = FixedRouteGate{}.plan_extension(graph, std::span(&self, 1), std::span(&base, 1),
        plan, [](auto) { return true; }, &router, nullptr, false, nullptr, false, {}, true);
    REQUIRE(choice.granted);
    // №11 возвращается 6,25 с. У №7 возврат 17,05 с, порог ограничен 10 с.
    REQUIRE(choice.detour.has_value() == (id == 121 || gain > 10.));
    if (choice.detour) CHECK(choice.detour->edges == back);
}

TEST_CASE("A shorter shared grant clears a peer's next step without reserving it",
          "[joint-exit][decision-replay]") {
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto map = json::parse(std::ifstream(dir / "v10_detour_fork.json")).at("map");
    const auto data = json::parse(std::ifstream(dir / "v10_joint_choice.json"));
    const auto& f = data.at("decision");
    auto graph = read_map(map);
    const auto speed = map.at("speed").get<double>();
    const auto id = [&](const char* name) { return graph.node_index.at(name); };
    const auto plan = f.at("wanted").get<ProtectedRoute>();
    const auto held = f.at("held").get<std::vector<ProtectedRoute>>();
    auto fleet = f.at("occupants").get<std::vector<TrafficOccupant>>();
    TurnRoutes::Bases bases;
    for (const auto& b : held) bases.emplace(b.robot, b);
    auto base = bases.at(plan.robot);
    const auto end = f.at("window_edges").get<std::size_t>();
    const GrantWindow::PassageEdges mask{f.at("shared_edges").get<unsigned long long>()};
    REQUIRE(f.at("group_stop").at("first") == true);
    REQUIRE_FALSE(f.contains("planned_order"));
    REQUIRE(plan.nodes.at(end) == id("n043"));
    const auto names = [&](const json& nodes) {
        std::vector<std::string> ids;
        for (auto v : nodes) ids.push_back(graph.nodes.at(v.get<std::uint32_t>()).id);
        return ids;
    };
    routing::Router original(graph, speed);
    std::vector<TurnRoutes::Preview> peers;
    TrafficPassages claims;
    for (const auto& row : data.at("peers")) {
        const auto& b = bases.at(row.at("robot").get<std::string>());
        const auto path = names(row.at("nodes"));
        std::vector<std::string> next;
        if (row.contains("next")) {
            // На момент решения известна цель №8. Более поздний кадр только проверяет путь.
            const auto goal = id("n068");
            const auto route = original.route(id("n065"), std::span(&goal, 1));
            REQUIRE(route);
            REQUIRE(route->nodes == row.at("next").at("nodes").get<std::vector<std::uint32_t>>());
            for (auto v : route->nodes) next.push_back(graph.nodes[v].id);
            auto stale = b;
            ++stale.version;
            CHECK_FALSE(TurnRoutes::preview(graph, stale, path, next));
            auto invalid = next;
            invalid[1] = "unknown";
            const auto checked = TurnRoutes::preview(graph, b, path, invalid);
            REQUIRE(checked);
            CHECK(checked->next.empty());
        }
        auto p = TurnRoutes::preview(graph, b, path, next);
        REQUIRE(p);
        for (auto v : p->current)
            claims.add(b.map, graph.nodes[v].id, b.robot, TrafficPassages::Part::UnreleasedTail);
        peers.push_back(std::move(*p));
    }
    auto budget = RouteAlternatives::limit;
    const auto choose = [&] {
        routing::Router router(graph, speed);
        const GrantWindow window(graph, speed);
        const auto admitted = [&](const routing::Route& path, std::size_t count) {
            auto trial = base;
            trial.nodes = path.nodes;
            trial.edges = path.edges;
            if (!claims.can_wait(base.map, graph.nodes[path.nodes[count]].id, base.robot) ||
                !FixedRouteGate{}.check(graph, fleet, held, trial).granted) return false;
            trial.nodes.resize(count + 1);
            trial.edges.resize(count);
            return !joint_base_issue(graph, router, fleet, bases, std::span(&trial, 1), {});
        };
        return TurnRoutes::joint_exit({graph, router, base, plan, mask}, window, fleet,
                                       end, peers, budget, admitted);
    };
    SECTION("621: keep the approach, leave the lane at the fork") {
        const auto exit = choose();
        REQUIRE(exit);
        REQUIRE(exit->count == 5);
        CHECK(exit->path.nodes.at(4) == id("n007"));
        CHECK(exit->path.nodes.at(5) == id("n027"));
        CHECK(exit->shared.to_ulong() == 12);
        CHECK(exit->path.nodes.back() == plan.nodes.back());
        CHECK_FALSE(std::ranges::contains(exit->path.nodes, id("n043")));
        const auto extra = exit->path.seconds - original.path_seconds(plan.edges);
        CHECK(extra > 0.25);
        CHECK(extra < 0.26);
        // Повторяем проверку границы перед постановкой команды в журнал.
        const GrantWindow window(graph, speed);
        const auto granted = std::span(exit->path.nodes).first(exit->count + 1);
        CHECK(window.junction_end(base.nodes, granted, exit->count, false,
            [&](auto i) { return i == exit->count; }, exit->shared) == exit->count);
        const DepartureGeometry scene{graph, fleet};
        const StoppedPassage old{.nodes = std::span(plan.nodes).first(end + 1),
            .edges = std::span(plan.edges).first(end), .robot = plan.robot};
        const StoppedPassage now{.nodes = granted,
            .edges = std::span(exit->path.edges).first(exit->count), .robot = plan.robot};
        const auto eight = std::ranges::find(peers, "amr-02", &TurnRoutes::Preview::robot);
        const auto eleven = std::ranges::find(peers, "amr-05", &TurnRoutes::Preview::robot);
        REQUIRE(eight != peers.end());
        REQUIRE(eleven != peers.end());
        // Старая остановка закрывала проезд №8. Новая не пересекает её следующий шаг.
        CHECK(departure_release(window, scene, old, eight->robot, eight->next) == kForever);
        CHECK(departure_release(window, scene, now, eight->robot, eight->next) == 0);
        const auto saved = departure_release(window, scene, old, eleven->robot, eleven->current)
                         - departure_release(window, scene, now, eleven->robot, eleven->current);
        CHECK(saved == 6'262);
        CHECK(base.nodes.size() == 1);
        CHECK(bases.at("amr-02").nodes.back() == id("n084"));
        std::ranges::reverse(peers);
        const auto again = choose();
        REQUIRE(again);
        CHECK(again->path.edges == exit->path.edges);
    }
    SECTION("no future counterflow, no search") {
        for (auto& p : peers) std::ranges::reverse(p.next);
        CHECK_FALSE(choose());
        CHECK(budget == RouteAlternatives::limit);
    }
    SECTION("a future step alone cannot justify a change") {
        std::erase_if(peers, [](const auto& p) { return p.robot == "amr-05"; });
        CHECK_FALSE(choose());
    }
    SECTION("another robot needs the proposed stop") {
        claims.add(base.map, "n027", "other", TrafficPassages::Part::Retained);
        CHECK_FALSE(choose());
    }
    SECTION("the proposed exit is physically occupied") {
        fleet.push_back({"parked", base.map, "n027", true, false, 0.55});
        CHECK_FALSE(choose());
    }
    SECTION("no changes to an issued prefix") {
        base.edges.push_back(plan.edges.front());
        base.nodes.push_back(plan.nodes[1]);
        CHECK_FALSE(choose());
        CHECK(budget == RouteAlternatives::limit);
    }
    SECTION("the alternative would block a different approach") {
        peers.push_back({"amr-01", {id("n074"), id("n027"), id("n007")}, {}});
        CHECK_FALSE(choose());
    }
    SECTION("do not buy a long detour") {
        for (auto& e : graph.edges) if (e.from == id("n007") && e.to == id("n027")) e.cost += 2;
        CHECK_FALSE(choose());
    }
    SECTION("a partial search does not delay the approved grant") {
        budget = 1;
        CHECK_FALSE(choose());
        CHECK(budget == 0);
    }
}

TEST_CASE("A confirmed start survives repeated planning before a costly reversal",
          "[opposing-departure][opposing-live][decision-replay]") {
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto data = json::parse(std::ifstream(dir / "opposing_departure.json"));
    const auto graph = read_map(data.at("map"));
    const auto speed = data.at("map").at("speed").get<double>();
    routing::Router router(graph, speed);
    const TimedDetourPlanner planner(graph, speed);
    const auto start = data.at("accepted").at("at_ms").get<Time>();
    const auto plan = [&](json f, const DetourWait* prior = nullptr) {
        const auto now = Clock::time_point{} + std::chrono::milliseconds(f.at("at_ms").get<Time>() - start);
        // Новый расчёт получает решение предыдущего такта, включая его исходный срок.
        if (prior) f["prior_wait"] = replay::wait_record(prior, now);
        return replay_frame(graph, router, planner, f, false, now);
    };
    const auto hold = [](const GateResult& r) {
        CAPTURE(r.reason);
        REQUIRE_FALSE(r.detour);
        REQUIRE_FALSE(r.granted);
        REQUIRE(r.wait);
        return *r.wait;
    };

    // №9 приняла команду в B. Только следующий State подтвердил движение.
    const auto accepted = hold(plan(data.at("accepted")));
    REQUIRE(accepted.review);
    REQUIRE_FALSE(accepted.blocker_order);
    REQUIRE(accepted.continuation_deadline);
    const auto moving = hold(plan(data.at("moving"), &accepted));
    const DetourOrder order{graph.version, 2};
    CHECK(moving.blocker_order == order);
    CHECK(moving.until == accepted.until);
    CHECK(moving.continuation_deadline == accepted.continuation_deadline);

    // Через 1414 мс старый код выдавал №7 разворот через A0, D и E.
    auto f = data.at("repeated");
    REQUIRE(f.at("gate").at("detour").at("seconds").get<double>() > 34.);
    auto& motion = f["observations"].at(moving.blocker);
    SECTION("same State, same deadline, no release") {
        const auto same = hold(plan(f, &moving));
        CHECK(same.blocker_order == order);
        CHECK(same.until == accepted.until);
        CHECK(same.continuation_deadline == accepted.continuation_deadline);
        // Проходит ещё один такт. Затем устаревает позиция, но команда та же.
        f["at_ms"] = f.at("at_ms").get<Time>() + 200;
        auto& observed = motion["progress"]["observed_at"];
        observed = observed.get<Time>() - 200;
        const auto repeated = hold(plan(f, &same));
        CHECK(repeated.until == accepted.until);
        f["at_ms"] = start + 2400;
        motion["progress"] = nullptr;
        motion["fresh"] = false;
        const auto stale = hold(plan(f, &repeated));
        CHECK(stale.until == accepted.until);
        f["at_ms"] = start + DetourTiming::max_exit_wait;
        CHECK(plan(f, &stale).detour);
    }
    SECTION("a change invalidates the previous estimate") {
        SECTION("paused") { motion = replay::observation({}); }
        SECTION("different order") { motion["moving_order"]["revision"] = 3; }
        SECTION("different map") { motion["moving_order"]["map_version"] = graph.version + 1; }
        SECTION("another attempt") { f["held"][1]["key"] = "nine/1/s0"; }
        SECTION("no confirmed exit") { motion["confirmed_exit_edges"] = 2; }
        SECTION("a newer State still shows the whole edge") {
            motion["progress"]["observed_at"] = DetourTiming::now;
        }
        const auto changed = plan(f, &moving);
        CHECK_FALSE(changed.wait);
        CHECK(changed.detour);
    }
    SECTION("only measured progress can use the original allowance for a final State") {
        auto wait = hold(plan(f, &moving));
        auto& base = f["held"].at(1);
        auto& robot = f["occupants"].at(1);
        REQUIRE(base.at("robot") == wait.blocker);
        REQUIRE(robot.at("robot") == wait.blocker);
        const auto edges = base.at("edges").get<std::vector<std::uint32_t>>();
        // №7 остаётся в A. Дальнейшие положения №9 взяты из журнала MQTT.
        for (const auto& s : data.at("states")) {
            const auto dt = s.at("ms").get<Time>();
            const auto reached = s.at("seq").get<std::size_t>() / 2;
            CAPTURE(dt, reached);
            f["at_ms"] = start + dt;
            robot["node"] = s.at("node");
            robot["pose"] = ObservedTrafficPose{s.at("x"), s.at("y"), "nine-s0", s.at("seq")};
            base["reached"] = reached;
            DetourObservation obs{.confirmed_exit_edges = edges.size() - reached};
            if (s.at("driving").get<bool>()) {
                obs.fresh = true;
                obs.moving_order = order;
                obs.progress = planner.forecast.progress_at(graph, std::span(edges).first(reached + 1), reached,
                    {DetourTiming::now, s.at("x"), s.at("y"), s.at("theta")}, kOnNodeTolerance);
                REQUIRE(obs.progress);
                obs.progress->confirmed_edges = obs.confirmed_exit_edges;
            } else if (reached < edges.size()) {
                // У H робот уже остановился, но последний подтверждённый узел пока X.
                obs.arrival = DetourObservation::Arrival{start + dt, order};
            }
            motion = replay::observation(obs);
            if (reached == edges.size()) {
                const auto open = plan(f, &wait);
                REQUIRE(open.granted);
                CHECK_FALSE(open.detour);
                CHECK(open.released_nodes == f.at("wanted").at("nodes").size());
            } else {
                if (obs.fresh && robot.at("node") == "X") {
                    // Другая команда на том же узле не получает дополнительное время.
                    auto other = f;
                    other["observations"][wait.blocker]["moving_order"]["revision"] = 3;
                    const auto changed = plan(other, &wait);
                    CHECK_FALSE(changed.granted);
                    CHECK_FALSE((changed.wait && changed.wait->until > wait.until));
                }
                wait = hold(plan(f, &wait));
                CHECK(wait.blocker_order == order);
                CHECK(wait.continuation_deadline == accepted.continuation_deadline);
                CHECK(wait.until <= *accepted.continuation_deadline);
                if (robot.at("node") == "Y") CHECK(wait.until == accepted.until);
                if (robot.at("node") == "X") CHECK(wait.until > accepted.until);
                CHECK(hold(plan(f, &wait)).until == wait.until);
            }
        }
        CHECK(robot.at("node") == "H");
    }
}

TEST_CASE("Protect the next departure and wait for an issued opposing order",
          "[opposing-handoff][opposing-live][decision-replay]") {
    using namespace std::chrono_literals;
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto data = json::parse(std::ifstream(dir / "opposing_handoff.json"));
    const bool guard = GENERATE(true, false);
    CAPTURE(guard);
    const auto& row = data.at(guard ? "guard" : "ninefirst");
    const auto& f = row.at("first");
    const auto& other = row.at("second");
    const auto& after = row.at("after");
    const auto graph = read_map(row.at("map"));
    const auto speed = row.at("map").at("speed").get<double>();
    routing::Router router(graph, speed);
    const TimedDetourPlanner planner(graph, speed);
    const auto ready = [](const json& v) {
        return ReadyPassage{v.at("wanted").get<ProtectedRoute>(),
                            {v.at("rank").get<unsigned>(), v.at("wait_ms").get<unsigned>()}};
    };
    const auto a = ready(f), b = ready(other);
    std::map<std::string, ProtectedRoute> held;
    for (const auto& r : f.at("held").get<std::vector<ProtectedRoute>>()) held.emplace(r.robot, r);
    const auto fleet = f.at("occupants").get<std::vector<TrafficOccupant>>();
    std::vector<RequiredDeparture> exits;
    if (guard) exits.push_back({"eight/0/s0", row.at("departure").get<ProtectedRoute>(),
                                true, {planner.grant_window, {}, {}, {}}});
    const RouteScene scene{graph, router, planner.grant_window, fleet, held, exits,
                            [](const auto&, auto, auto) { return true; }};
    const DetourTiming timing{planner, [&](const auto& base) { return read_motion(f, base); }, {}};
    auto turn = opposing_turn(scene, a, b, replay_frame(graph, router, planner, f), timing);
    REQUIRE(turn);
    const auto now = timing.tick + std::chrono::milliseconds(
        after.at("at_ms").get<Time>() - f.at("at_ms").get<Time>());
    REQUIRE(now < turn->until);
    auto bases = after.at("held").get<std::vector<ProtectedRoute>>();
    auto robots = after.at("occupants").get<std::vector<TrafficOccupant>>();
    // Старый расчёт уже нашёл длинный объезд. Перед его выдачей нужны новые данные.
    REQUIRE(replay_frame(graph, router, planner, after).detour);
    if (guard) {
        using Next = GroupTurn::Next;
        const auto initial = turn->until;
        auto& owner = *std::ranges::find(bases, turn->leader, &ProtectedRoute::robot);
        const auto advance = [&](auto at) {
            return turn->advance(graph, robots, bases, {}, at, [](auto&, auto&) {
                FAIL("A forecast cannot grant the crossing");
                return false;
            });
        };
        // Робот уже сообщил T. В control ещё остался резерв X → T.
        CHECK(turn->review(graph, robots, bases, {}, now) == Next::Hold);
        owner.reached = turn->leave;
        CHECK(turn->review(graph, robots, bases, {}, now) == Next::Hold);
        // Новый заказ разрешает только T. Соседи ещё не получили команд.
        owner = row.at("base").get<ProtectedRoute>();
        *std::ranges::find(robots, owner.robot, &TrafficOccupant::robot) =
            row.at("robot").get<TrafficOccupant>();
        for (const auto& r : bases) held.at(r.robot) = r;
        auto crossing = b.path;
        std::vector<std::string> keys;
        CHECK_FALSE(joint_base_issue(graph, router, robots, held, {}, exits));
        CHECK(joint_base_issue(graph, router, robots, held, std::span(&crossing, 1), exits) ==
              JointBaseIssue{JointBaseIssue::NoExit, owner.robot});
        CHECK_FALSE(fit_joint_grant(graph, router, robots, held, exits, crossing, {}, keys));
        // Свободная ветка A → A0 → D не занимает X. Она остаётся доступной.
        auto side = held.at(a.path.robot);
        for (const auto* id : {"A_A0", "A0_D"}) {
            const auto e = graph.edge_index.at(id);
            side.edges.push_back(e);
            side.nodes.push_back(graph.edges.at(e).to);
        }
        REQUIRE(fit_joint_grant(graph, router, robots, held, exits, side, {}, keys));
        CHECK(keys == std::vector<std::string>{exits.front().arrival_key});
        // Повторная проверка команды после записи в журнал видит тот же выезд.
        held.at(side.robot) = side;
        CHECK(joint_grant_clear(graph, router, robots, held, exits, keys));
        held.at(crossing.robot) = crossing;
        CHECK_FALSE(joint_grant_clear(graph, router, robots, held, exits, keys));
        CHECK(turn->review(graph, robots, bases, {}, now + 250ms) == Next::Hold);
        // Запись финала посторонней миссии не даёт recovery обойти очередь.
        std::map<std::string, ProtectedRoute> paused;
        for (const auto& r : bases) paused.emplace(r.robot, r);
        paused.emplace("parked", ProtectedRoute{"parked", "done/0/s0", graph.map_id,
                                                graph.version, {graph.node_index.at("G")}, {}});
        std::map<std::string, fms::v1::MissionStatus> reports;
        auto& report = reports["done"];
        report.set_mission_id("done");
        report.set_robot_id("parked");
        report.set_state(fms::v1::MISSION_STATE_COMPLETED);
        auto* last = report.add_steps();
        last->set_node_id("s0");
        last->set_state(fms::v1::STEP_STATE_COMPLETED);
        std::map<std::string, GroupTurn> turns{{"seven", *turn}};
        GroupTurnPause::Orders orders;
        const GroupTurnPause pause{reports, paused, turn->epoch, now + 250ms};
        const std::map<std::string, int> jobs{{"done", 1}};
        CHECK(pause.hold(turns, orders, true, jobs, [](auto&) { return 0u; }, [](auto&) { return true; })
              == std::set<std::string>{a.path.key, b.path.key});
        owner.key += "/other";
        CHECK(turn->review(graph, robots, bases, {}, now + 250ms) == Next::Replan);
        owner = exits.front().next;
        CHECK(turn->review(graph, robots, bases, {.moving_order = DetourOrder{graph.version, 1}},
                           now + 300ms) == Next::Replan);
        CHECK_FALSE(FixedRouteGate{}.check(graph, robots, bases, crossing).granted);
        // Сам приход на X не открывает его для встречного. Ждём W.
        auto& leaving = *std::ranges::find(robots, owner.robot, &TrafficOccupant::robot);
        for (std::size_t i = 1; i < owner.nodes.size(); ++i) {
            owner.reached = i;
            const auto& node = graph.nodes.at(owner.nodes[i]);
            leaving.node = node.id;
            leaving.pose = ObservedTrafficPose{node.x, node.y, "eight-s1", std::uint32_t(2 * i)};
            CHECK(FixedRouteGate{}.check(graph, robots, bases, crossing).granted == (node.id == "W"));
        }
        owner = row.at("base").get<ProtectedRoute>();
        leaving = row.at("robot").get<TrafficOccupant>();
        CHECK(advance(initial - 1ms) == Next::Hold);
        CHECK(turn->until == initial);
        CHECK(advance(initial) == Next::Replan);
        return;
    }

    // №9 получила B → Y → X → H. Фактический State ещё содержит старую ревизию.
    REQUIRE(turn->peer);
    const auto& issued = *std::ranges::find(bases, b.path.robot, &ProtectedRoute::robot);
    REQUIRE(clear_after_exit(graph, robots, bases, a.path, issued));
    fms::v1::MoveProgress progress;
    progress.set_last_node_index(issued.reached);
    progress.set_last_node_id("B");
    progress.set_revision(1);
    progress.set_confirmed_revision(1);
    progress.set_released_nodes(issued.reached + 1);
    progress.set_total_nodes(issued.nodes.size());
    fms::dispatch::v1::ExtendMissionRequest req;
    req.set_mission_id("nine");
    req.set_move_node_id("s0");
    req.set_revision(2);
    req.set_released_nodes(issued.nodes.size());
    ExtensionCommand command(req, progress);
    const auto track = [&](const auto& path, auto at) {
        return ExitConfirmation::opposing(*turn, at, 1, path, command, 0, 1);
    };
    auto changed = issued;
    ++changed.edges.back();
    CHECK_FALSE(track(changed, now));
    CHECK_FALSE(track(issued, turn->until));
    const auto saved = track(issued, now);
    REQUIRE(saved);
    CHECK(saved->queued_exit);
    CHECK(saved->until <= turn->until);
    CHECK(saved->until <= now + 1s);
    namespace fm = fms::v1;
    fm::RobotStatus state;
    state.set_robot_id(issued.robot);
    state.set_mission_id("nine");
    state.set_connection(fm::CONNECTION_STATE_ONLINE);
    state.set_operating_mode(fm::OPERATING_MODE_AUTOMATIC);
    state.mutable_safety()->set_emergency_stop(fm::EMERGENCY_STOP_NONE);
    state.set_last_node_id("B");
    auto* order = state.mutable_observed_order();
    order->set_order_id("nine-s0");
    order->set_node_sequence(2 * issued.reached);
    order->set_update_id(1);
    using Result = ExitConfirmation::Result;
    const auto check = [&](auto at) {
        return saved->check(at, held.at(a.path.robot), 1, turn->epoch, issued, 1, progress, &command, state);
    };
    CHECK(check(now) == Result::Pending);
    CHECK(check(saved->until) == Result::Expired);
    progress.set_revision(2);
    progress.set_released_nodes(issued.nodes.size());
    progress.set_confirmed_revision(2);
    CHECK(check(now + 50ms) == Result::Pending);
    order->set_update_id(2);
    state.set_driving(true);
    REQUIRE(check(now + 100ms) == Result::Confirmed);
    // После State штатный шлюз сравнивает свободный объезд с подтверждённым выездом.
    DetourTiming moving{planner, [&](const auto& base) {
        if (base.robot != issued.robot) return DetourObservation{};
        return DetourObservation{.fresh = true, .moving_order = DetourOrder{graph.version, 2},
            .confirmed_exit_edges = issued.edges.size() - issued.reached};
    }, now + 100ms};
    const auto plan = FixedRouteGate{}.plan_extension(graph, robots, bases, a.path,
        [](auto) { return true; }, &router, &moving, false, &planner.grant_window);
    REQUIRE(plan.wait);
    CHECK_FALSE(plan.detour);
    CHECK_FALSE(plan.granted);
    state.set_paused(true);
    CHECK(check(now + 150ms) == Result::Replan);
}

TEST_CASE("Both opposing orders preserve the issued bases and the protected departure",
          "[opposing-live][opposing-orders][opposing-choice][decision-replay]") {
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto map = json::parse(std::ifstream(dir / "v10_detour_fork.json")).at("map");
    const auto data = json::parse(std::ifstream(dir / "v10_opposing_orders.json"));
    const auto id = GENERATE(790, 1113);
    const auto& pair = data.at(std::to_string(id));
    const auto& f = pair.at("first");
    const auto& peer = pair.at("second");
    CAPTURE(id);
    // В каждой паре решения относятся к одному такту. Оба робота уже ждут.
    REQUIRE(f.at("at_ms") == peer.at("at_ms"));
    REQUIRE(f.at("held") == peer.at("held"));
    REQUIRE(f.at("occupants") == peer.at("occupants"));
    for (const auto* frame : {&f, &peer}) {
        REQUIRE(frame->at("base_request").get<bool>());
        REQUIRE(frame->at("remaining") == 0);
    }
    const auto graph = read_map(map);
    const auto speed = map.at("speed").get<double>();
    routing::Router router(graph, speed);
    const TimedDetourPlanner planner(graph, speed);
    auto a = f.at("wanted").get<ProtectedRoute>();
    auto b = peer.at("wanted").get<ProtectedRoute>();
    const auto owner = pair.at("owner").get<std::string>();
    const auto issued = f.at("held").get<std::vector<ProtectedRoute>>();
    auto fleet = f.at("occupants").get<std::vector<TrafficOccupant>>();
    std::map<std::string, ProtectedRoute> held;
    TrafficPassages passages;
    std::vector<std::uint32_t> parked;
    std::vector<ParkingContinuation> paths;
    for (const auto& base : issued) {
        const auto& robot = held.emplace(base.robot, base).first->first;
        if (base.terminal_parking) parked.push_back(base.nodes.back());
        // Текущие шаги остальных роботов восстановлены по последней заявке
        // с тем же ключом и выданным префиксом. Будущих шагов здесь нет.
        const auto claim = [&](auto node, auto part) {
            passages.add(graph.map_id, graph.nodes.at(node).id, robot, part);
        };
        for (auto v : std::span(base.nodes).subspan(base.reached)) claim(v, TrafficPassages::Part::Retained);
        std::vector<std::uint32_t> tail;
        if (robot == a.robot || robot == b.robot) {
            const auto& plan = robot == a.robot ? a : b;
            tail.assign(plan.nodes.begin() + base.nodes.size(), plan.nodes.end());
        } else {
            const auto& row = pair.at("claims").at(robot);
            REQUIRE(row.at("key") == base.key);
            row.at("tail").get_to(tail);
        }
        for (auto v : tail) claim(v, TrafficPassages::Part::UnreleasedTail);
        if (robot != owner && !tail.empty()) paths.push_back({base.nodes.back(), tail.back(), false, robot});
    }
    auto motion = read_motion(f, held.at(owner));
    DetourTiming timing{planner, [&](const auto& base) {
        REQUIRE(base == held.at(owner));
        return motion;
    }, {}};
    RouteScene scene{graph, router, planner.grant_window, fleet, held, {},
        [&](const auto& plan, auto at, auto replaced) {
            return at == plan.edges.size() ||
                passages.can_wait(graph.map_id, graph.nodes.at(plan.nodes.at(at)).id, plan.robot, replaced);
        }};
    const auto preview = [&] { return preview_opposing_orders(scene, a, b, owner, timing); };
    using Pick = OpposingChoice::Pick;
    const auto rank = [](const json& row) {
        return GrantRank{row.at("rank").get<unsigned>(), row.at("wait_ms").get<unsigned>()};
    };
    const auto& d = f.at("gate").at("detour");
    routing::Route via{d.at("nodes").get<std::vector<std::uint32_t>>(),
                       d.at("edges").get<std::vector<std::uint32_t>>(), d.at("seconds").get<double>()};
    const auto choose = [&] {
        return compare_opposing_routes(scene, {a, rank(f)}, {b, rank(peer)}, owner, timing, via);
    };
    const auto append = [&](ProtectedRoute& path, const char* name) {
        const auto to = graph.node_index.at(name);
        const auto e = std::ranges::find_if(graph.edges, [&](const auto& edge) {
            return edge.from == path.nodes.back() && edge.to == to;
        });
        REQUIRE(e != graph.edges.end());
        path.edges.push_back(e - graph.edges.begin());
        path.nodes.push_back(to);
    };

    // Используем результат настоящего шлюза, включая индекс занятого узла.
    // В журнале у свободного объезда поле blocker пустое.
    const auto live = [&](const DetourWait* other = nullptr) {
        const auto gate = replay_frame(graph, router, planner, f);
        REQUIRE(gate.bypassed_node);
        return opposing_turn(scene, {a, rank(f)}, {b, rank(peer)}, gate, timing, other);
    };
    using Next = GroupTurn::Next;
    using namespace std::chrono_literals;
    auto bases = issued;
    const auto advance_owner = [&](std::size_t index) {
        auto& base = *std::ranges::find(bases, owner, &ProtectedRoute::robot);
        base.reached = index;
        auto& r = *std::ranges::find(fleet, owner, &TrafficOccupant::robot);
        const auto& at = graph.nodes.at(base.nodes.at(index));
        REQUIRE(r.pose);
        r.node = at.id;
        r.pose = ObservedTrafficPose{at.x, at.y, r.pose->order, std::uint32_t(2 * index)};
        motion.confirmed_exit_edges = base.edges.size() - index;
    };

    SECTION("the forecast never issues a base and only the selected entry can proceed") {
        auto turn = live();
        REQUIRE(turn);
        REQUIRE(turn->pair);
        CHECK_FALSE(turn->pair->review_only());
        CHECK(turn->first().key == (id == 790 ? b.key : a.key));
        CHECK(turn->yielding == std::vector<std::string>{b.key});
        CHECK(turn->shared.any());
        const auto until = turn->until;
        int calls = 0;
        const auto submit = [&](const auto& route, const auto& shared) {
            ++calls;
            CHECK(route == turn->first());
            CHECK(shared == turn->shared);
            CHECK(FixedRouteGate{}.check(graph, fleet, bases, route).granted);
            return calls == 2; // При первой попытке журнал ещё занят.
        };
        // Повторный State и истечение прогнозного времени не дают права ехать.
        for (auto elapsed : {0ms, 8000ms}) {
            REQUIRE(turn->advance(graph, fleet, bases, motion, timing.tick + elapsed, submit) == Next::Hold);
            CHECK(turn->until == until);
        }
        if (id == 1113) {
            advance_owner(turn->leave - 1); // n012 ещё занят. Ждём n084.
            REQUIRE(turn->advance(graph, fleet, bases, motion, until - 3ms, submit) == Next::Hold);
        }
        // State уже сообщает о прибытии, но control ещё держит последнее ребро.
        DetourObservation arrived;
        arrived.arrival = DetourObservation::Arrival{123, *motion.moving_order};
        REQUIRE(turn->advance(graph, fleet, bases, arrived, until - 3ms, submit) == Next::Hold);
        CHECK(turn->until == until);
        CHECK(calls == 0);
        advance_owner(turn->leave);
        CHECK(turn->advance(graph, fleet, bases, {}, until - 2ms, submit) == Next::Hold);
        CHECK(turn->until == until);
        CHECK(turn->advance(graph, fleet, bases, {}, until - 1ms, submit) == Next::Grant);
        CHECK(turn->advance(graph, fleet, bases, {}, until - 1ms, submit) == Next::Replan);
        CHECK(calls == 2);
    }

    SECTION("a shorter existing deadline on either side wins") {
        DetourWait prior{.route_key = b.key, .until = timing.tick + 500ms};
        auto turn = live(&prior);
        REQUIRE(turn);
        CHECK(turn->until == prior.until);
        CHECK(turn->review(graph, fleet, bases, motion, prior.until) == Next::Replan);
        prior.route_key = a.key;
        timing.waiting = &prior;
        timing.tick += 250ms;
        auto reused = live();
        REQUIRE(reused);
        CHECK(reused->until == prior.until);
        timing.tick = prior.until;
        CHECK_FALSE(live());
    }

    SECTION("a changed plan or a third entry needs a new group decision") {
        auto turn = live();
        REQUIRE(turn);
        REQUIRE(turn->pair);
        std::vector<ReadyPassage> ready{{b, rank(peer)}};
        ++ready[0].rank.wait_ms; // Возраст заявки не меняет согласованный порядок.
        CHECK(turn->pair->matches(a, ready));
        auto changed = a;
        changed.nodes.pop_back();
        changed.edges.pop_back();
        CHECK_FALSE(turn->pair->matches(changed, ready));
        ready.push_back({held.at(owner), {}});
        CHECK_FALSE(turn->pair->matches(a, ready));
        ready.clear();
        CHECK_FALSE(turn->pair->matches(a, ready));
    }

    SECTION("journal close of another mission preserves both entries only until the deadline") {
        auto turn = live();
        REQUIRE(turn);
        const auto until = turn->until;
        std::map<std::string, GroupTurn> turns{{a.key, *turn}};
        GroupTurnPause::Orders orders;
        auto closing = held.at(owner);
        closing.robot = "unrelated";
        closing.key = "done/0/s0";
        held.emplace(closing.robot, closing);
        const std::map<std::string, int> jobs{{"done", 1}};
        std::map<std::string, fms::v1::MissionStatus> reports;
        auto& report = reports["done"];
        report.set_mission_id("done");
        report.set_robot_id(closing.robot);
        report.set_state(fms::v1::MISSION_STATE_COMPLETED);
        auto* last = report.add_steps();
        last->set_node_id("s0");
        last->set_state(fms::v1::STEP_STATE_COMPLETED);
        const auto pause = [&](auto time) {
            return GroupTurnPause{reports, held, turn->epoch, time}.hold(turns, orders, true, jobs,
                [](const auto&) { return 0u; }, [](const auto&) { return true; });
        };
        CHECK(pause(until - 1ms) == std::set<std::string>{a.key, b.key});
        CHECK(turns.at(a.key).until == until);
        CHECK(pause(until).empty());
    }

    SECTION("the pair cannot start a second wait after the group budget is spent") {
        const auto gate = replay_frame(graph, router, planner, f);
        ReadyPassage other{b, {1, GroupTurn::max_wait - 1}};
        const auto turn = opposing_turn(scene, {a, rank(f)}, other, gate, timing);
        REQUIRE(turn);
        CHECK(turn->until == timing.tick + 1ms);
        ++other.rank.wait_ms;
        CHECK_FALSE(opposing_turn(scene, {a, rank(f)}, other, gate, timing));
    }

    SECTION("advancing the reservation alone is not proof of departure") {
        const auto turn = live();
        REQUIRE(turn);
        advance_owner(turn->leave);
        // Без подтверждения того же заказа пройденные рёбра остаются занятыми.
        std::ranges::find(fleet, owner, &TrafficOccupant::robot)->pose.reset();
        CHECK(turn->review(graph, fleet, bases, {}, timing.tick) == Next::Replan);
    }

    SECTION("a different reservation, owner or missing State cancels the forecast") {
        const auto turn = live();
        REQUIRE(turn);
        CHECK(turn->review(graph, fleet, bases, {}, timing.tick) == Next::Replan);
        auto& front = *std::ranges::find(bases, owner, &ProtectedRoute::robot);
        ++front.edges.back();
        CHECK(turn->review(graph, fleet, bases, motion, timing.tick) == Next::Replan);
        bases = issued;
        auto& other = *std::ranges::find(bases, b.robot, &ProtectedRoute::robot);
        other.key += "/retry";
        CHECK(turn->review(graph, fleet, bases, motion, timing.tick) == Next::Replan);
        motion.moving_order.reset();
        CHECK_FALSE(live());
    }

    SECTION("a new occupant at the selected exit invalidates the plan") {
        const auto turn = live();
        REQUIRE(turn);
        const auto stop = graph.nodes.at(turn->first().nodes.back()).id;
        fleet.push_back({"parked", graph.map_id, stop, true, false, 0.55});
        CHECK(turn->review(graph, fleet, bases, motion, timing.tick) == Next::Replan);
    }

    SECTION("geometry alone permits both orders only after the owner clears the passage") {
        REQUIRE(replay_frame(graph, router, planner, f).detour);
        REQUIRE(f.at("ready_opposing").at(0).at("queued") == true);
        REQUIRE_FALSE(FixedRouteGate{}.check(graph, fleet, issued, a).granted);
        REQUIRE_FALSE(FixedRouteGate{}.check(graph, fleet, issued, b).granted);
        const auto before = held;
        const auto positions = fleet;
        const auto orders = preview();
        REQUIRE(orders);
        CHECK(orders->can_lead(0));
        CHECK(orders->can_lead(1));
        const auto node = [&](const auto& plan, auto index) { return graph.nodes.at(plan.nodes.at(index)).id; };
        CHECK(node(held.at(owner), orders->clear_at) == (id == 790 ? "n065" : "n084"));
        CHECK(node(a, orders->exit_at[0]) == (id == 790 ? "n066" : "n065"));
        CHECK(node(b, orders->exit_at[1]) == (id == 790 ? "n086" : "n066"));
        // Прогноз не освобождает участок и не создаёт новый State.
        CHECK(held == before);
        CHECK(fleet == positions);
        CHECK(joint_base_issue(graph, router, fleet, held, std::span(&a, 1), {}).has_value());
    }
    SECTION("compare the same two goals without a protected next step") {
        const auto before = held;
        const auto positions = fleet;
        const auto result = choose();
        REQUIRE(result.first[0]);
        REQUIRE(result.first[1]);
        REQUIRE(result.detour);
        const auto& ab = *result.first[0];
        const auto& ba = *result.first[1];
        const auto& around = *result.detour;
        if (id == 790) {
            // Контрольный расчёт без защиты выезда №8. В журнале он нужен.
            CHECK(result.release == 3893);
            CHECK(ab.finish == 38271);
            CHECK(ba.finish == 32298);
            CHECK(result.selected == Pick::BFirst);
            CHECK(around.waits == std::vector<Time>{1710, 3893});
            CHECK(around.finish == 46605);
            CHECK(std::abs(result.extra_metres - 32.7534) < 0.001);
        } else {
            // Финиш одинаков. Разница простоев меньше секунды. №2 ждала дольше.
            CHECK(result.release == 7781);
            CHECK(ab.waits == std::vector<Time>{7781, 23504});
            CHECK(ba.waits == std::vector<Time>{22920, 7781});
            CHECK(ab.finish == 35643);
            CHECK(ba.finish == ab.finish);
            CHECK(result.selected == Pick::AFirst);
            CHECK(around.waits == std::vector<Time>{0, 7781});
            CHECK(around.finish == 56757);
            CHECK(std::abs(result.extra_metres - 44.0275) < 0.001);
        }
        CHECK(held == before);
        CHECK(fleet == positions);
    }
    SECTION("790: neither full crossing can close the departure of mission 8") {
        if (id != 790) return;
        // №2 уже направляется к n065. У №8 должен остаться выезд к n068.
        // Путь строим по цели из задания. Кадр 807 служит только для сверки.
        const auto& row = pair.at("protected_exit");
        const auto& arrival = held.at(owner);
        REQUIRE(std::ranges::contains(paths, arrival.nodes.back(), &ParkingContinuation::goal));
        const auto goal = row.at("goal").get<std::uint32_t>();
        const auto route = router.route(arrival.nodes.back(), std::span(&goal, 1));
        REQUIRE(route);
        REQUIRE(route->nodes == row.at("check_path").get<std::vector<std::uint32_t>>());
        const auto goals = row.at("other_goals").get<std::vector<std::uint32_t>>();
        const auto wait = [&](auto v) {
            return !std::ranges::contains(goals, v) && passages.can_wait(graph.map_id, graph.nodes[v].id, owner);
        };
        const RequiredDeparture guard{arrival.key,
            {owner, row.at("key").get<std::string>(), graph.map_id, graph.version, route->nodes, route->edges},
            true, {planner.grant_window, parked, paths, wait}};
        scene.exits = std::span(&guard, 1);
        REQUIRE_FALSE(joint_base_issue(graph, router, fleet, held, {}, scene.exits));
        const auto orders = preview();
        REQUIRE(orders);
        for (const auto& why : orders->blocked)
            CHECK(why == JointBaseIssue{JointBaseIssue::NoExit, owner});
        // Объезд №7 тоже не даёт №9 права перекрыть выезд №8 через n019.
        const auto result = choose();
        REQUIRE(result.orders);
        CHECK(result.orders->blocked == orders->blocked);
        CHECK_FALSE(result.first[0]);
        CHECK_FALSE(result.first[1]);
        CHECK_FALSE(result.detour);
        CHECK(result.selected == Pick::Recheck);
        // Даже после n065 нельзя выдать заранее выбранную base поверх выезда №8.
        auto turn = live();
        REQUIRE(turn);
        REQUIRE(turn->pair);
        REQUIRE(turn->pair->review_only());
        int calls = 0;
        const auto submit = [&](const auto&, const auto&) { ++calls; return true; };
        CHECK(turn->advance(graph, fleet, bases, motion, timing.tick, submit) == Next::Hold);
        advance_owner(turn->leave);
        CHECK(turn->advance(graph, fleet, bases, {}, timing.tick + 4s, submit) == Next::Hold);
        CHECK(turn->advance(graph, fleet, bases, {}, turn->until, submit) == Next::Replan);
        CHECK(calls == 0);
    }
    SECTION("a fast branch can win even if it must wait at the merge") {
        if (id != 1113) return;
        // Контрольный опыт. Меняем скорость только до возврата к n019.
        auto fast = graph;
        for (auto e : std::span(via.edges).first(via.edges.size() - 2))
            fast.edges.at(e).max_speed = 5.;
        const auto run = [&] {
            routing::Router local(fast, speed);
            TimedDetourPlanner travel(fast, speed);
            RouteScene test{fast, local, travel.grant_window, fleet, held, {}, scene.can_stop};
            return compare_opposing_routes(test, {a, rank(f)}, {b, rank(peer)}, owner,
                DetourTiming{travel, timing.observe, {}}, via);
        };
        const auto result = run();
        REQUIRE(result.detour);
        REQUIRE(result.first[0]);
        CHECK(result.selected == Pick::Detour);
        // Выгодная ветка остаётся в штатной очереди проверки объезда.
        routing::Router local(fast, speed);
        TimedDetourPlanner travel(fast, speed);
        RouteScene test{fast, local, travel.grant_window, fleet, held, {}, scene.can_stop};
        CHECK_FALSE(opposing_turn(test, {a, rank(f)}, {b, rank(peer)},
            replay_frame(graph, router, planner, f), DetourTiming{travel, timing.observe, {}}));
        // №7 проходит n042 → n019 → n085 за 5507 мс. Часть этого
        // времени №2 уже едет. Стоянку считаем от прибытия к n086.
        const auto arrive = result.detour->drive - 3267 - 3393;
        const auto clear = result.release + 5507 + passage_margin;
        REQUIRE(clear > arrive);
        CHECK(result.detour->waits[0] == clear - arrive);
        CHECK(result.detour->waits[1] == result.release);
        CHECK(result.detour->finish == clear + 3267 + 3393);
        // Штраф карты меняет выбор, но не время освобождения участка.
        fast.edges.at(via.edges.front()).cost += 30.;
        const auto expensive = run();
        REQUIRE(expensive.detour);
        CHECK(expensive.detour->waits == result.detour->waits);
        CHECK(expensive.detour->finish == result.detour->finish);
        CHECK(expensive.selected == Pick::AFirst);
    }
    SECTION("invalid or occupied detour cannot replace a valid direct order") {
        via.seconds = 0; // Берём время из графа, даже если в заявке другое значение.
        const auto valid = choose();
        REQUIRE(valid.detour);
        CHECK(valid.detour->drive > 0);
        const auto saved = via;
        via.nodes.back() = b.nodes.back();
        CHECK_FALSE(choose().detour);
        via = saved;
        via.edges.front() = graph.edges.size();
        CHECK_FALSE(choose().detour);
        via = saved;
        fleet.push_back({"parked", graph.map_id, graph.nodes.at(via.nodes[1]).id, true, false, 0.55});
        scene.fleet = fleet;
        const auto occupied = choose();
        CHECK_FALSE(occupied.detour);
        CHECK(occupied.selected == valid.selected);
    }
    SECTION("the owner has not confirmed the last edge or has stopped") {
        const auto saved = motion;
        --motion.confirmed_exit_edges;
        CHECK_FALSE(preview());
        CHECK(choose().selected == Pick::Recheck);
        motion = saved;
        motion.moving_order.reset();
        CHECK_FALSE(preview());
        CHECK(choose().selected == Pick::Recheck);
        motion = saved;
        ++motion.moving_order->map_version;
        CHECK_FALSE(preview());
        motion = saved;
        std::ranges::find(fleet, owner, &TrafficOccupant::robot)->stationary = true;
        CHECK_FALSE(preview());
    }
    SECTION("a changed prefix or a different attempt invalidates the pair") {
        const auto saved = a;
        a.edges.front() = b.edges.front();
        CHECK_FALSE(preview());
        a = saved;
        a.key += "/other";
        CHECK_FALSE(preview());
        a = saved;
        --a.reached;
        CHECK_FALSE(preview());
    }
    SECTION("waiting or leaving would block another approach") {
        scene.can_stop = [&](const auto& plan, auto at, auto) { return plan.robot != b.robot || at != b.reached; };
        CHECK_FALSE(preview());
        scene.can_stop = [&](const auto& plan, auto at, auto) { return plan.robot != a.robot || at == a.reached; };
        CHECK_FALSE(preview());
    }
    SECTION("a parked robot at the exit invalidates both complete orders") {
        fleet.push_back({"parked", graph.map_id, graph.nodes.at(a.nodes.back()).id, true, false, 0.55});
        scene.fleet = fleet;
        const auto orders = preview();
        REQUIRE(orders);
        CHECK_FALSE(orders->can_lead(0));
        CHECK_FALSE(orders->can_lead(1));
    }
    SECTION("the owner keeps the remaining base beyond the last conflict") {
        if (id != 1113) return;
        auto& base = held.at(owner);
        append(base, "n017");
        // Если выбросить участок n084 → n017, следующий выезд потеряет начало.
        ProtectedRoute next{owner, "next", graph.map_id, graph.version, {base.nodes.back()}};
        append(next, "n051");
        const RequiredDeparture guard{base.key, next, false, {planner.grant_window, {}, {}, {}}};
        scene.exits = std::span(&guard, 1);
        const auto orders = preview();
        REQUIRE(orders);
        CHECK(orders->clear_at + 1 == base.edges.size());
        CHECK(orders->can_lead(0));
        CHECK(orders->can_lead(1));
    }
    SECTION("the second approach needs the first robot to vacate its starting node") {
        if (id != 1113) return;
        // Меняем только выезд №7. Теперь он проходит через место ожидания №2.
        b.nodes.pop_back();
        b.edges.pop_back();
        append(b, "n041");
        append(b, "n074");
        const auto orders = preview();
        REQUIRE(orders);
        CHECK(orders->can_lead(0));
        CHECK_FALSE(orders->can_lead(1));
        const auto reversed = preview_opposing_orders(scene, b, a, owner, timing);
        REQUIRE(reversed);
        CHECK_FALSE(reversed->can_lead(0));
        CHECK(reversed->can_lead(1));
    }
}

TEST_CASE("An independent branch saves time and the order is stable on a tie",
          "[opposing-choice]") {
    // A → X → Y → D и B → Y → X → E. C уже едет X → P.
    // Дуга A → H → D длиннее на 2 м и не касается встречной полосы.
    const auto g = read_map(json::parse(R"({
        "schema":1,"map":"crossing","version":1,
        "nodes":[["A",0,0],["X",1,0],["Y",2,0],["D",3,0],
                 ["B",2,1],["E",1,1],["P",1,-1],["H",1.5,-2]],
        "edges":[["AX",0,1,1,0,null],["XY",1,2,1,0,null],["YD",2,3,1,0,null],
                 ["BY",4,2,1,0,null],["YX",2,1,1,0,null],["XE",1,5,1,0,null],
                 ["XP",1,6,1,0,null],["AH",0,7,2.5,0,null],["HD",7,3,2.5,0,null],
                 ["HA",7,0,2.5,0,null]]
    })"));
    routing::Router router(g, 1.);
    const TimedDetourPlanner travel(g, 1.);
    const ReadyPassage a{{"a", "ma", g.map_id, 1, {0,1,2,3}, {0,1,2}}, {1,0}};
    const ReadyPassage b{{"b", "mb", g.map_id, 1, {4,2,1,5}, {3,4,5}}, {1,0}};
    const std::map<std::string, ProtectedRoute> held{
        {"a", {"a", "ma", g.map_id, 1, {0}}},
        {"b", {"b", "mb", g.map_id, 1, {4}}},
        {"c", {"c", "mc", g.map_id, 1, {1,6}, {6}}}};
    const std::vector<TrafficOccupant> fleet{
        {"a", g.map_id, "A", false, true, 0.05},
        {"b", g.map_id, "B", false, true, 0.05},
        {"c", g.map_id, "X", false, true, 0.05}};
    const RouteScene scene{g, router, travel.grant_window, fleet, held, {},
                           [](const auto&, auto, auto) { return true; }};
    const DetourTiming timing{travel, [](const auto&) {
        return DetourObservation{.moving_order=DetourOrder{1,1}, .confirmed_exit_edges=1};
    }, {}};
    using Pick = OpposingChoice::Pick;
    const auto fast = compare_opposing_routes(scene, a, b, "c", timing, {{0,7,3}, {7,8}});
    REQUIRE(fast.first[0]);
    REQUIRE(fast.detour);
    CHECK(fast.first[0]->finish == 10500);
    CHECK(fast.detour->waits == std::vector<Time>{0, 1500});
    CHECK(fast.detour->finish == 5000);
    CHECK(fast.extra_metres == 2.);
    CHECK(fast.selected == Pick::Detour);

    // Петля недопустима. При полной ничьей в обоих вызовах первым остаётся a.
    const routing::Route loop{{0,7,0,7,3}, {7,9,7,8}};
    const auto direct = compare_opposing_routes(scene, a, b, "c", timing, loop);
    CHECK_FALSE(direct.detour);
    CHECK(direct.selected == Pick::AFirst);
    CHECK(compare_opposing_routes(scene, b, a, "c", timing, {}).selected == Pick::BFirst);
}

TEST_CASE("A confirmed pass changes the next safe order at both recorded entrances",
          "[passage-priority][decision-replay]") {
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto map = json::parse(std::ifstream(dir / "v10_detour_fork.json")).at("map");
    const auto data = json::parse(std::ifstream(dir / "v10_passage_priority.json"));
    const auto name = GENERATE(std::string("n005"), std::string("n006"));
    const auto& pair = data.at(name);
    const auto& f = pair.at("first");
    const auto& peer = pair.at("second");
    CAPTURE(name, f.at("n"), peer.at("n"));
    REQUIRE(f.at("at_ms") == peer.at("at_ms"));
    REQUIRE(f.at("held") == peer.at("held"));
    REQUIRE(f.at("occupants") == peer.at("occupants"));
    const auto graph = read_map(map);
    const auto speed = map.at("speed").get<double>();
    routing::Router router(graph, speed);
    const TimedDetourPlanner planner(graph, speed);
    const auto& window = planner.grant_window;
    const auto a = f.at("wanted").get<ProtectedRoute>();
    const auto b = peer.at("wanted").get<ProtectedRoute>();
    const auto issued = f.at("held").get<std::vector<ProtectedRoute>>();
    const auto fleet = f.at("occupants").get<std::vector<TrafficOccupant>>();
    std::map<std::string, ProtectedRoute> held;
    TrafficPassages passages;
    // У n067 выезд нужен №11, у n059 — №10. На обе точки уже есть другая заявка.
    const auto future = pair.at("future").get<ProtectedRoute>();
    std::vector<std::uint32_t> parked, goals;
    std::vector<ParkingContinuation> paths;
    for (const auto& id : pair.at("goals")) {
        const auto nodes = graph.arrival_nodes(graph.node_index.at(id.get<std::string>()));
        goals.insert(goals.end(), nodes.begin(), nodes.end());
    }
    for (const auto& base : issued) {
        const auto& robot = held.emplace(base.robot, base).first->first;
        for (auto v : std::span(base.nodes).subspan(base.reached))
            passages.add(graph.map_id, graph.nodes.at(v).id, robot, TrafficPassages::Part::Retained);
        const auto tail = pair.at("tails").at(robot).get<std::vector<unsigned>>();
        for (auto v : tail)
            passages.add(graph.map_id, graph.nodes.at(v).id, robot, TrafficPassages::Part::UnreleasedTail);
        if (base.terminal_parking) parked.push_back(base.nodes.back());
        if (robot != future.robot && !tail.empty())
            paths.push_back({base.nodes.back(), tail.back(), false, robot});
    }
    const auto& arrival = held.at(future.robot);
    REQUIRE(arrival.nodes.back() == future.nodes.front());
    const std::array exits{RequiredDeparture{arrival.key, future, true,
        {window, parked, paths, [&](auto node) {
            return !std::ranges::contains(goals, node) &&
                passages.can_wait(graph.map_id, graph.nodes.at(node).id, future.robot);
        }}}};
    REQUIRE_FALSE(joint_base_issue(graph, router, fleet, held, {}, exits));
    // Берём сведения о проезде из предыдущих State. Один только
    // факт наличия чужой base в итоговом кадре не даёт приоритета.
    std::map<std::string, GrantWait> waits;
    for (const auto& row : pair.at("history")) {
        const auto path = row.at("wanted").get<ProtectedRoute>();
        const auto front = row.at("base").get<ProtectedRoute>();
        REQUIRE(row.at("at_ms") < f.at("at_ms"));
        REQUIRE(row.at("blocker") == front.robot);
        REQUIRE(row.at("state").at("node") == graph.nodes.at(front.nodes.at(front.reached)).id);
        auto& wait = waits[path.robot];
        wait.observe({0,1,static_cast<std::uint32_t>(path.reached)}, true, {});
        wait.confirm_passage(std::map<std::string,ProtectedRoute>{{front.robot,front}});
        wait.observe_blocker(path, front);
    }
    for (auto& [id, wait] : waits) wait.confirm_passage(held);
    const auto rank = [](const json& frame) {
        return GrantRank{frame.at("rank").get<unsigned>(), frame.at("wait_ms").get<unsigned>()};
    };
    const auto gate = replay_frame(graph, router, planner, f);
    replay_frame(graph, router, planner, peer);
    if (name == "n006") {
        // Кадры 958 и 959. №7 ещё на общем участке. Сравнение
        // очередей не даёт №4 права ехать до подтверждения выезда №7.
        const auto& owner = held.at("amr-03");
        REQUIRE(waits[b.robot].passed(owner.robot));
        REQUIRE_FALSE(waits[a.robot].passed(owner.robot));
        const auto motion = read_motion(f, owner);
        const DetourTiming timing{planner, [&](const auto&) { return motion; }, {}};
        const RouteScene scene{graph, router, window, fleet, held, exits,
            [&](const auto& plan, auto at, auto replaced) {
                return at == plan.edges.size() ||
                    passages.can_wait(graph.map_id, graph.nodes.at(plan.nodes.at(at)).id, plan.robot, replaced);
            }};
        ReadyPassage two{a, rank(f), waits[a.robot].credit(1)};
        ReadyPassage four{b, rank(peer), waits[b.robot].credit(1)};
        REQUIRE(gate.detour);
        REQUIRE(f.at("opposing_turn").at("first") == a.key);
        const auto choice = compare_opposing_routes(scene, two, four, owner.robot, timing, *gate.detour);
        REQUIRE(choice.orders);
        REQUIRE(choice.first[0]);
        REQUIRE(choice.first[1]);
        CHECK(choice.selected == OpposingChoice::Pick::BFirst);
        CHECK(choice.first[0]->finish == 48436);
        CHECK(choice.first[1]->finish == 55252);
        CHECK(choice.first[0]->waits[1] - choice.first[1]->waits[1] == 16230);
        const auto turn = opposing_turn(scene, two, four, gate, timing);
        REQUIRE(turn);
        CHECK(turn->first().key == b.key);
        CHECK(turn->leave == f.at("opposing_turn").at("leave").get<std::size_t>());
        CHECK(turn->leave > owner.reached);
        CHECK_FALSE(FixedRouteGate{}.check(graph, fleet, issued, b).granted);
        // Без подтверждённого пропуска сохраняем исходный выбор.
        four.credit->passed = 0;
        const auto old = opposing_turn(scene, two, four, gate, timing);
        REQUIRE(old);
        CHECK(old->first().key == a.key);
    } else {
        // Кадры 259 и 260. №11 уже проехала. Её обратный путь
        // участвует в прогнозе, но выдать ей следующий шаг ещё нельзя.
        REQUIRE(f.at("group_stop").at("lead_robot") == b.robot);
        const std::array plans{a, b, future};
        std::array<PassageTiming,3> bids{};
        std::array<StoppedPassage,3> group{};
        for (std::size_t i = 0; i < plans.size(); ++i) {
            const auto& plan = plans[i];
            auto& m = group[i];
            m.nodes = std::span(plan.nodes).subspan(plan.reached);
            m.nodes = m.nodes.first(std::min(m.nodes.size(), GrantWindow::intersection_lookahead + 1));
            m.edges = std::span(plan.edges).subspan(plan.reached, m.nodes.size() - 1);
            m.ends_step = m.edges.size() + plan.reached == plan.edges.size();
            m.ready = i < 2;
            m.robot = plan.robot;
            m.rank = i == 0 ? rank(f) : i == 1 ? rank(peer) : GrantRank{1,0};
        }
        for (std::size_t i = 0; i < group.size(); ++i) {
            auto& m = group[i];
            m.first_common = m.nodes.size();
            for (const auto& other : group) if (other.robot != m.robot) {
                m.shared |= opposing_edges_for(m.nodes, other.nodes);
                const auto first = std::ranges::find_first_of(m.nodes, other.nodes);
                m.first_common = std::min(m.first_common, static_cast<std::size_t>(first - m.nodes.begin()));
            }
            bids[i] = {window.remaining_time(m.edges.first(m.first_common), {0,1.0}),
                       window.remaining_time(m.edges.subspan(m.first_common), {0,1.0}), m.rank,
                       m.ends_step && FixedRouteGate{}.check(graph, fleet, issued, plans[i]).granted};
            if (!m.ready) continue;
            const auto& wait = waits.at(plans[i].robot);
            bids[i].credit = wait.credit(1);
            bids[i].credit->returning = returning_at_entry(wait, future.robot, m.nodes, group[2].nodes);
            REQUIRE(bids[i].credit->returning);
            CHECK(bids[i].credit->passed == 1);
        }
        const auto stop = [&](std::size_t i, std::size_t end) {
            auto prefix = plans[i];
            prefix.edges.resize(prefix.reached + end);
            prefix.nodes.resize(prefix.edges.size() + 1);
            return (prefix.nodes.size() == plans[i].nodes.size() ||
                    passages.can_wait(graph.map_id, graph.nodes.at(prefix.nodes.back()).id, prefix.robot)) &&
                !joint_base_issue(graph, router, fleet, held, std::span(&prefix, 1), exits);
        };
        const auto pick = [&] {
            return plan_opposing_passage(window, bids, group, stop, {}, DepartureGeometry{graph, fleet});
        };
        REQUIRE(stop(0,group[0].edges.size()));
        const auto first = pick();
        REQUIRE(first);
        CHECK(first->member == 0);
        CHECK(graph.nodes.at(group[0].nodes[first->edges]).id == "n068");
        // До подтверждения выезда и при запрете конечной остановки №6
        // действуют прежние проверки. №7 может безопасно выйти в n078.
        bids[0].credit->passed = bids[1].credit->passed = 0;
        const auto previous = pick();
        REQUIRE(previous);
        CHECK(previous->member == 1);
        CHECK(graph.nodes.at(group[1].nodes[previous->edges]).id == "n078");
        bids[0].credit->passed = 1;
        bids[0].can_go_first = false;
        const auto blocked = pick();
        REQUIRE(blocked);
        CHECK(blocked->member == 1);
    }
    // Прогноз не меняет ни одного актуального разрешения.
    for (const auto& base : issued) CHECK(held.at(base.robot) == base);
}

TEST_CASE("A robot may leave a dead end behind a confirmed moving leader",
          "[safe-approach][junction-approach][decision-replay]") {
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto map = json::parse(std::ifstream(dir / "v10_detour_fork.json")).at("map");
    const auto graph = read_map(map);
    const auto speed = map.at("speed").get<double>();
    TimedDetourPlanner planner(graph, speed);
    routing::Router router(graph, speed);
    const auto frames = json::parse(std::ifstream(dir / "v10_safe_approach.json"));
    REQUIRE(frames.size() == 9);
    for (const auto& f : frames) {
        const auto fn = f.at("fn").get<int>();
        CAPTURE(fn, f.at("mission"));
        const auto gate = replay_frame(graph, router, planner, f);
        const auto wanted = f.at("wanted").get<ProtectedRoute>();
        const auto held = f.at("held").get<std::vector<ProtectedRoute>>();
        auto fleet = f.at("occupants").get<std::vector<TrafficOccupant>>();
        std::map<std::string, ProtectedRoute> bases;
        TrafficPassages claims;
        for (const auto& r : held) {
            bases.emplace(r.robot, r);
            for (auto v : std::span(r.nodes).subspan(r.reached))
                claims.add(r.map, graph.nodes[v].id, r.robot, TrafficPassages::Part::Retained);
            if (f.contains("horizons"))
                for (const auto& id : f.at("horizons").at(r.robot))
                    claims.add(r.map, id.get_ref<const std::string&>(), r.robot, TrafficPassages::Part::UnreleasedTail);
        }
        const auto& base = bases.at(wanted.robot);
        const auto n = base.nodes.size();
        const auto x = wanted.nodes.at(n), y = wanted.nodes.at(n + 1);
        DetourObservation state;
        const DetourTiming timing{planner, [&](const auto&) { return state; }, {}};
        const auto approach = [&](bool admitted = true) {
            return junction_approach(graph, planner.grant_window, claims, fleet, held,
                wanted, gate, timing, [&](auto node) { return admitted && node == x; });
        };
        if (fn != 381) {
            // №3 и №10 оставляют встречным выезд. №2 и №7 ждут чужую base.
            if (fn == 435 || fn == 548 || fn == 1419) {
                REQUIRE(f.at("opposing").at(0).at("to") == graph.nodes[x].id);
                REQUIRE(f.at("opposing").at(0).at("from") == graph.nodes[y].id);
            } else if (fn == 405) {
                CHECK(f.at("window_edges") == 2); // Обычное продление уже длиннее.
            } else {
                // Выбранный объезд может не содержать счётчика для прямого пути.
                auto direct = base;
                direct.nodes.push_back(x);
                direct.edges.push_back(wanted.edges.at(n - 1));
                CHECK_FALSE(FixedRouteGate{}.check(graph, fleet, held, direct).granted);
            }
            CHECK_FALSE(approach());
            continue;
        }

        // Кадр 381 не содержал наблюдения. Берём последний State №6 до решения.
        const auto& s = f.at("lead_state");
        const auto& lead = bases.at(gate.blocking_robot);
        REQUIRE(lead.key == "#6/0/s1");
        REQUIRE(s.at("orderId") == "#6-s1");
        REQUIRE(s.at("lastNodeId") == graph.nodes.at(lead.nodes.at(lead.reached)).id);
        REQUIRE(s.at("lastNodeSequenceId") == 2 * lead.reached);
        const auto age = f.at("at_ms").get<Time>() - s.at("at_ms").get<Time>();
        REQUIRE(age == 134);
        state.fresh = age <= DetourTiming::limits.max_sample_age;
        if (s.at("driving").get<bool>() && !s.at("paused").get<bool>())
            state.moving_order = DetourOrder{graph.version, s.at("orderUpdateId").get<std::uint32_t>()};
        for (const auto& edge : s.at("edgeStates")) {
            if (!edge.at("released").get<bool>()) break;
            const auto i = lead.reached + state.confirmed_exit_edges;
            REQUIRE(edge.at("sequenceId") == 2 * i + 1);
            REQUIRE(edge.at("edgeId") == graph.edges.at(lead.edges.at(i)).id);
            ++state.confirmed_exit_edges;
        }
        REQUIRE(state.confirmed_exit_edges == 2);
        REQUIRE(f.at("window_edges") == 0);
        auto next = approach();
        REQUIRE(next);
        CHECK(next->nodes == std::vector{graph.node_index.at("n063"), graph.node_index.at("n023")});
        CHECK(planner.grant_window.stage_before_group(base.nodes, next->nodes, 1, 1, [&](auto i) {
            return junction_access_clear(graph, planner.grant_window, claims, fleet,
                std::views::values(bases), base, next->nodes[i], y);
        }) == 1);
        CHECK_FALSE(joint_base_issue(graph, router, fleet, bases, std::span(&*next, 1), {}));
        // Следующая точка n080 остаётся за №6.
        next->nodes.push_back(y);
        next->edges.push_back(wanted.edges.at(n));
        CHECK_FALSE(FixedRouteGate{}.check(graph, fleet, held, *next).granted);

        const auto moving = state;
        state.fresh = false;
        CHECK_FALSE(approach());
        state = moving;
        state.moving_order.reset();
        CHECK_FALSE(approach());
        state = moving;
        --state.confirmed_exit_edges;
        CHECK_FALSE(approach());
        state = moving;
        CHECK_FALSE(approach(false));
        // Новая заявка или робот на боковом подъезде запрещает остановку.
        fleet.push_back({"parked", graph.map_id, "n024", true, false, 0.55});
        CHECK_FALSE(approach());
        fleet.pop_back();
        const auto initial = claims;
        for (auto node : {"n023", "n080", "n030", "n078"}) {
            CAPTURE(node);
            claims = initial;
            claims.add(graph.map_id, node, "third", TrafficPassages::Part::UnreleasedTail);
            CHECK_FALSE(approach());
        }
    }
}

TEST_CASE("A waiting departure can open the short route for a newly assigned mission",
          "[entry-order][group-passage][decision-replay]") {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_entry_order.json";
    const auto data = json::parse(std::ifstream(file));
    const auto g = read_map(data.at("map"));
    const auto speed = data.at("map").at("speed").get<double>();
    const TimedDetourPlanner planner(g, speed);
    const auto& window = planner.grant_window;
    routing::Router router(g, speed);
    const FixedRouteGate gate;
    const auto& a = data.at("waiting");
    const auto& b = data.at("assigned");
    const auto& sample = data.at("approaching");

    // B2. В 2651 проезд №7 свободен, но выдача нулевая. В том же такте
    // №11 готова выехать по длинному пути. В 2721 №7 уже пропускают.
    for (const auto* frame : {&a, &b, &data.at("later")})
        REQUIRE(replay_frame(g, router, planner, *frame).granted);
    REQUIRE(a.at("at_ms") == b.at("at_ms"));
    REQUIRE(a.at("held") == b.at("held"));
    REQUIRE(a.at("window_edges") == 0);
    REQUIRE(b.at("window_edges") == 2);
    REQUIRE(data.at("later").at("window_edges") == 4);
    auto held = a.at("held").get<std::vector<ProtectedRoute>>();
    auto fleet = a.at("occupants").get<std::vector<TrafficOccupant>>();
    const auto seven = a.at("wanted").get<ProtectedRoute>();
    const auto eleven = b.at("wanted").get<ProtectedRoute>();
    const auto peer = std::ranges::find(held, sample.at("robot").get<std::string>(), &ProtectedRoute::robot);
    REQUIRE(peer != held.end());
    const auto nine = *peer;
    const auto path = std::span(seven.nodes).subspan(seven.reached);
    const auto edges = std::span(seven.edges).subspan(seven.reached);
    std::vector<std::uint32_t> next;
    for (const auto& node : sample.at("next")) next.push_back(g.node_index.at(node.get<std::string>()));
    REQUIRE(nine.nodes.back() == next.front());
    REQUIRE(sample.at("driving").get<bool>());
    REQUIRE(sample.at("sequence") == nine.reached * 2);
    const auto& pose = sample.at("pose");
    const auto age = a.at("at_ms").get<Time>() - sample.at("at_ms").get<Time>();
    REQUIRE(age > DetourTiming::limits.max_sample_age);
    constexpr auto interval = DetourTiming::state_interval;
    auto motion = planner.forecast.progress_at(g, nine.edges, nine.reached, {interval - age,
        pose.at("x").get<double>(), pose.at("y").get<double>(), pose.at("theta").get<double>()}, 0.5);
    REQUIRE(motion);
    motion->confirmed_edges = sample.at("released").size();
    const auto observed = [&] {
        return OpposingApproachWindow::observed(window, 0, std::span(nine.edges).subspan(nine.reached),
                                                 *motion, interval, nine.nodes.back());
    };
    auto forecast = observed();
    REQUIRE(forecast);
    forecast->edges = edges;
    const auto mask = opposing_edges_for<std::uint32_t>(path, next);
    const GrantRank older{a.at("rank").get<std::uint64_t>(), a.at("wait_ms").get<std::uint64_t>()};
    const GrantRank fresh{b.at("rank").get<std::uint64_t>(), b.at("wait_ms").get<std::uint64_t>()};
    const std::array stopped{StoppedPassage{path, older, mask, true},
        StoppedPassage{next, {1, 0}, opposing_edges_for<std::uint32_t>(next, path), false}};
    const auto choose = [&] {
        return plan_opposing_passage(window, {}, stopped, [&](auto member, auto end) {
            REQUIRE(member == 0);
            return end == edges.size() && !std::ranges::contains(next, path[end]) &&
                gate.check(g, fleet, held, seven).granted;
        }, forecast);
    };
    const auto prefer = [&](GrantRank start, GrantRank waiting) {
        return prefer_start_after_exit(g, router, window, fleet, held, eleven, seven, start, waiting);
    };
    const auto id = [&](const char* name) { return g.node_index.at(name); };
    auto& owner = *std::ranges::find(held, seven.robot, &ProtectedRoute::robot);
    auto& start = *std::ranges::find(held, eleven.robot, &ProtectedRoute::robot);
    auto via = eleven;
    via.nodes.resize(3);
    via.edges.resize(2);

    SECTION("the next step starts far away, compare both orders independent of input order") {
        // Пока №7 стоит, новый поиск на тех же резервах не открывает короткий путь.
        auto reconsider = b;
        reconsider["recheck_clear_tail"] = true;
        const auto initial = replay_frame(g, router, planner, reconsider, false);
        REQUIRE(initial.granted);
        REQUIRE_FALSE(initial.detour);
        REQUIRE(initial.released_nodes == eleven.nodes.size());
        // Без расстояния от первой цели №9 до места встречи выезд не проходит.
        REQUIRE_FALSE(window.clears_before_arrival(edges, *forecast->peer_at_base_end));
        const auto first = choose();
        REQUIRE(first);
        REQUIRE(first->edges == 4);
        REQUIRE(first->shared == mask);
        REQUIRE(window.junction_end(path.first(1), path, edges.size(), true,
            [](auto i) { return i == 4; }, mask) == 4);
        const auto reverse = GENERATE(false, true);
        std::array bids{junction_bid(window, g.map_id, {via.nodes, via.edges, 0}, fresh, true),
                        junction_bid(window, g.map_id, {path, edges, 0}, older, true, true)};
        if (reverse) std::ranges::reverse(bids);
        const auto new_job = reverse ? 1U : 0U;
        REQUIRE(junction_order(bids).front() == new_job);
        const auto before = held;
        const auto order = junction_order(bids, [&](auto i, auto j) {
            return i == new_job && prefer(bids[i].rank, bids[j].rank);
        });
        CHECK(order.front() != new_job);
        CHECK(held == before);
        CHECK_FALSE(prefer({2, 0}, older));
        CHECK_FALSE(prefer(older, fresh));
    }
    SECTION("a near approach, stale State or unconfirmed base gives no extra time") {
        forecast->next_start = path[2];
        CHECK_FALSE(choose());
        forecast->peer_at_base_end = 0;
        CHECK_FALSE(choose());
        --motion->confirmed_edges;
        CHECK_FALSE(observed());
        ++motion->confirmed_edges;
        motion->observed_at = -1;
        CHECK_FALSE(observed());
    }
    SECTION("an occupied exit prevents the swap") {
        fleet.push_back({"parked", g.map_id, "n064", true, false, 0.55});
        CHECK_FALSE(choose());
        CHECK_FALSE(prefer(fresh, older));
    }
    SECTION("the issued entrance is immutable") {
        start = via;
        CHECK_FALSE(choose());
        CHECK_FALSE(prefer(fresh, older));
    }
    SECTION("a third robot still blocks the short route after departure") {
        fleet.push_back({"parked", g.map_id, "n012", true, false, 0.55});
        CHECK_FALSE(prefer(fresh, older));
    }
    SECTION("only confirmed clearance permits a shorter first base") {
        REQUIRE(choose());
        REQUIRE(prefer(fresh, older));
        const auto review = [&](bool recheck) {
            return gate.plan_extension(g, fleet, held, eleven, [](auto) { return true; },
                &router, nullptr, false, &window, true, {}, recheck, true);
        };
        owner = seven;
        REQUIRE_FALSE(gate.check(g, fleet, held, via).granted);
        REQUIRE_FALSE(review(true).granted);
        // Обновление резерва без нового State ещё не открывает проезд.
        owner.reached += 2;
        REQUIRE_FALSE(gate.check(g, fleet, held, via).granted);
        REQUIRE_FALSE(review(true).granted);
        auto& robot = *std::ranges::find(fleet, seven.robot, &TrafficOccupant::robot);
        const auto& at = g.nodes[owner.nodes[owner.reached]];
        REQUIRE(at.id == "n086");
        robot.node = at.id;
        robot.pose->x = at.x;
        robot.pose->y = at.y;
        robot.pose->sequence = 2 * owner.reached;
        REQUIRE_FALSE(review(false).detour);
        const auto choice = review(true);
        REQUIRE(choice.granted);
        REQUIRE(choice.shorter_tail);
        REQUIRE(choice.detour);
        CHECK(choice.detour->nodes == std::vector{id("n065"), id("n019"), id("n085"), id("n012"), id("n066")});
        CHECK(choice.detour->seconds < 13.);
        CHECK(router.path_seconds(eleven.edges) > 51.);
    }
}

TEST_CASE("Compare the full return with the safe approach at the last fork",
          "[fork-return][decision-replay]") {
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto header = json::parse(std::ifstream(dir / "v10_entry_order.json")).at("map");
    const auto data = json::parse(std::ifstream(dir / "v10_fork_return.json"));
    const auto graph = read_map(header);
    const auto speed = header.at("speed").get<double>();
    TimedDetourPlanner planner(graph, speed);
    routing::Router router(graph, speed);
    const auto id = [&](const std::string& name) { return graph.node_index.at(name); };
    const auto plan = [&](const json& f) { return replay_frame(graph, router, planner, f, false); };

    SECTION("B1: drive to the safe stop instead of returning over the last edge") {
        auto f = data.at("seven").at(0);
        const auto path = f.at("wanted").get<ProtectedRoute>();
        REQUIRE(f.at("gate").at("detour").at("nodes").at(1) == id("n009"));
        REQUIRE(f.at("opposing").empty());
        const auto stop = std::to_string(id("n050"));
        REQUIRE(f.at("can_wait").at(stop) == true);
        // Старый расчёт не спрашивал о допуске к выбранной остановке.
        // Отдельно проверяем оба ответа и появление встречной заявки.
        f["branch_stops"][stop] = true;
        f["ready_opposing"] = json::array({{{"path", std::vector(path.nodes.begin() + path.reached, path.nodes.end())},
                                             {"queued", false}}});
        SECTION("only the unoccupied prefix is offered") {
            const auto result = plan(f);
            REQUIRE(result.granted);
            REQUIRE_FALSE(result.detour);
            REQUIRE_FALSE(result.wait);
            REQUIRE(result.released_nodes == path.reached + 4);
            CHECK(path.nodes.at(result.released_nodes - 1) == id("n050"));
            CHECK(path.nodes.at(result.released_nodes) == id("n007"));
            auto prefix = path;
            prefix.nodes.resize(result.released_nodes);
            prefix.edges.resize(result.released_nodes - 1);
            const auto fleet = f.at("occupants").get<std::vector<TrafficOccupant>>();
            const auto held = f.at("held").get<std::vector<ProtectedRoute>>();
            CHECK(FixedRouteGate{}.check(graph, fleet, held, prefix).granted);
            CHECK_FALSE(FixedRouteGate{}.check(graph, fleet, held, path).granted);
        }
        SECTION("keep the alternative when stopping is forbidden") {
            f["branch_stops"][stop] = false;
            REQUIRE(plan(f).detour);
        }
        SECTION("do not override an opposing request") {
            f["ready_opposing"][0]["queued"] = true;
            REQUIRE(plan(f).detour);
        }
        SECTION("a horizon alone does not establish an exit") {
            auto& o = f["observations"]["amr-04"];
            // При отказе от остановки в коридоре проверяется предыдущий узел.
            f["can_wait"][std::to_string(id("n008"))] = true;
            o["confirmed_exit_edges"] = o["progress"]["confirmed_edges"] = 2;
            REQUIRE(plan(f).detour);
        }
    }

    SECTION("B2: preserve the alternate approach when the direct stop is taken") {
        const auto& f = data.at("seven").at(1);
        const auto choice = replay_frame(graph, router, planner, f);
        REQUIRE(choice.detour);
        CHECK(choice.detour->nodes.at(3) == id("n070"));
    }
    SECTION("B3: keep the original safe corridor approach") {
        const auto& f = data.at("seven").at(2);
        const auto choice = replay_frame(graph, router, planner, f);
        REQUIRE(choice.granted);
        CHECK_FALSE(choice.detour);
        CHECK(f.at("wanted").at("nodes").at(choice.released_nodes - 1) == id("n050"));
    }
    SECTION("B4: no new evidence for number eight at the expired deadline") {
        const auto& f = data.at("eight");
        REQUIRE_FALSE(f.at("opposing").empty());
        const auto result = replay_frame(graph, router, planner, f);
        REQUIRE(result.detour);
        CHECK(result.detour->nodes.at(1) == id("n001"));
        CHECK_FALSE(result.wait);
    }
}

TEST_CASE("Re-evaluate a confirmed departure once within the original cost limit",
          "[fork-return][decision-replay]") {
    using namespace std::chrono_literals;
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto header = json::parse(std::ifstream(dir / "v10_entry_order.json")).at("map");
    const auto data = json::parse(std::ifstream(dir / "v10_fork_return.json"));
    const auto graph = read_map(header);
    const auto speed = header.at("speed").get<double>();
    TimedDetourPlanner planner(graph, speed);
    routing::Router router(graph, speed);
    auto f = data.at("nine");
    const auto node = std::to_string(graph.node_index.at("n085"));
    // Решение до смены шага и разрешение ждать взяты из соседних кадров.
    // Допуск проверяем явно, отдельно моделируем отказ.
    f["can_wait"][node] = true;
    f["branch_stops"][node] = true;
    const auto plan = [&] { return replay_frame(graph, router, planner, f, false); };
    auto& motion = f["observations"]["amr-06"];
    const auto original = read_detour_wait(f, {});
    REQUIRE(original);
    REQUIRE(original->continuation_deadline);
    REQUIRE(original->until == Clock::time_point{} + 3741ms);
    const auto result = plan();
    REQUIRE(result.wait);
    REQUIRE(result.wait->fork_exit);
    REQUIRE_FALSE(result.granted);
    REQUIRE_FALSE(result.detour);
    CHECK(result.wait->until == Clock::time_point{} + 9264ms);
    CHECK(result.wait->until <= *original->continuation_deadline);
    CHECK(result.wait->continuation_deadline == original->continuation_deadline);
    const auto elapsed = [&](auto ms) {
        const auto tick = Clock::time_point{} + ms;
        f["prior_wait"] = replay::wait_record(&*result.wait, tick);
        f["wait_ms"] = data.at("nine").at("wait_ms").get<Time>() + ms.count();
        return replay_frame(graph, router, planner, f, false, tick);
    };
    const auto apply_peer = [&](const json& peer) {
        for (auto& r : f["held"]) if (r.at("robot") == "amr-06") r = peer.at("base");
        for (auto& r : f["occupants"]) if (r.at("robot") == "amr-06") r = peer.at("robot");
    };
    SECTION("B4: pass the former turn time, then wait for the real n041 report") {
        auto delta = [&](const json& sample) {
            return std::chrono::milliseconds(sample.at("at_ms").get<Time>() - f.at("at_ms").get<Time>());
        };
        motion["fresh"] = false;
        const auto& prior_turn = data.at("expired");
        REQUIRE(prior_turn.at("gate").at("detour").at("nodes").at(1) == graph.node_index.at("n019"));
        const auto kept = elapsed(delta(prior_turn));
        REQUIRE(kept.wait);
        CHECK_FALSE(kept.granted);
        CHECK(kept.wait->until == result.wait->until);
        apply_peer(data.at("crossing"));
        motion["confirmed_exit_edges"] = 1;
        motion["fresh"] = true;
        const auto passing = elapsed(delta(data.at("crossing")));
        REQUIRE(passing.wait);
        CHECK(passing.wait->until == result.wait->until);
        CHECK_FALSE(passing.granted);
        // State подтвердил продление после n012. Ранее выданные рёбра остались в base.
        apply_peer(data.at("left"));
        for (auto& r : f["held"])
            if (r.at("robot") == "amr-06") r["reached"] = 1;
        for (auto& r : f["occupants"])
            if (r.at("robot") == "amr-06") r = data.at("crossing").at("robot");
        motion["confirmed_exit_edges"] = 3;
        motion["moving_order"]["revision"] = 2;
        const auto extended = elapsed(5800ms);
        REQUIRE(extended.wait);
        CHECK(extended.wait->until == result.wait->until);
        apply_peer(data.at("left"));
        const auto open = elapsed(delta(data.at("left")));
        REQUIRE(open.granted);
        CHECK_FALSE(open.wait);
        CHECK_FALSE(open.detour);
        CHECK(open.released_nodes == f.at("wanted").at("nodes").size());
    }
    SECTION("no restart on duplicate State or an expired review") {
        const auto repeated = elapsed(500ms);
        REQUIRE(repeated.wait);
        CHECK(repeated.wait->until == result.wait->until);
        motion["fresh"] = false;
        const auto end = elapsed(9264ms);
        CHECK_FALSE(end.wait);
        REQUIRE(end.detour);
    }
    SECTION("loss of movement ends this review") {
        motion.erase("moving_order");
        motion["confirmed_exit_edges"] = 0;
        const auto stopped = elapsed(500ms);
        CHECK_FALSE(stopped.wait);
        REQUIRE(stopped.detour);
    }
    SECTION("the original cost limit cannot be renewed") {
        f["prior_wait"]["continuation_left_ms"] = 4500;
        const auto short_limit = plan();
        REQUIRE(short_limit.wait);
        CHECK(short_limit.wait->until == original->until);
        CHECK_FALSE(short_limit.wait->fork_exit);
    }
    SECTION("a stale or incomplete report cannot buy extra time") {
        SECTION("stale") { motion["fresh"] = false; }
        SECTION("no exit") { motion["confirmed_exit_edges"] = 1; }
        SECTION("wrong map") { motion["moving_order"]["map_version"] = 9; }
        SECTION("no safe waiting point") { f["branch_stops"][node] = false; }
        const auto other = plan();
        if (other.wait) {
            CHECK(other.wait->until <= original->until);
            CHECK_FALSE(other.wait->fork_exit);
        }
    }
}

TEST_CASE("A fork wait keeps the direct route until the last State or the existing deadline",
          "[fork-final-state][fork-return][decision-replay]") {
    using namespace std::chrono_literals;
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto header = json::parse(std::ifstream(dir / "v10_entry_order.json")).at("map");
    const auto graph = read_map(header);
    const auto speed = header.at("speed").get<double>();
    TimedDetourPlanner planner(graph, speed);
    routing::Router router(graph, speed);
    auto f = json::parse(std::ifstream(dir / "v10_fork_final_state.json")).at("frame");
    const auto plan = [&](auto elapsed) {
        return replay_frame(graph, router, planner, f, false, Clock::time_point{} + elapsed);
    };
    const auto prior = read_detour_wait(f, {});
    REQUIRE(prior);
    REQUIRE(prior->fork_exit);
    REQUIRE(prior->until == Clock::time_point{} + 1242ms);
    auto& state = f.at("observations").at(prior->blocker);
    const auto& original = f.at("gate").at("detour");
    REQUIRE(original.at("seconds").get<double>() > 95.0);

    SECTION("B12 line 2343: the final State follows the proposed turn by 93 ms") {
        const auto held = plan(0ms);
        REQUIRE(held.wait);
        REQUIRE(held.wait->review);
        CHECK(held.wait->review->awaiting_arrival);
        CHECK(held.wait->review->until == Clock::time_point{} + 1s);
        CHECK(held.wait->fork_exit);
        CHECK(held.wait->blocker_order == prior->blocker_order);
        CHECK(held.wait->until == prior->until);
        CHECK(held.wait->continuation_deadline == prior->continuation_deadline);
        CHECK_FALSE(held.granted);
        CHECK_FALSE(held.detour);
        CHECK(held.released_nodes == f.at("wanted").at("reached").get<std::size_t>() + 1);

        // Сначала обновилось наблюдение, но резерв ещё закрывает проезд.
        f["prior_wait"] = replay::wait_record(&*held.wait, Clock::time_point{} + 100ms);
        state = {{"fresh", false}, {"progress", nullptr}};
        const auto pending = plan(100ms);
        REQUIRE(pending.wait);
        CHECK(pending.wait->review == held.wait->review);
        CHECK_FALSE(pending.granted);
        CHECK_FALSE(pending.detour);

        // Моделируем снятие резерва после подтверждения n063.
        auto& bases = f.at("held");
        const auto owner = std::ranges::find_if(bases, [&](const auto& r) {
            return r.at("robot") == prior->blocker;
        });
        REQUIRE(owner != bases.end());
        bases.erase(owner);
        for (auto& o : f.at("occupants")) if (o.at("robot") == prior->blocker) {
            o["node"] = "n063";
            o["stationary"] = true;
            o["has_mission"] = false;
            o["pose"]["sequence"] = 22;
        }
        f["can_wait"][std::to_string(graph.node_index.at("n080"))] = true;
        f["prior_wait"] = replay::wait_record(&*pending.wait, Clock::time_point{} + 110ms);
        const auto clear = plan(110ms);
        REQUIRE(clear.granted);
        CHECK_FALSE(clear.wait);
        CHECK_FALSE(clear.detour);
        CHECK(clear.released_nodes == f.at("wanted").at("nodes").size());
    }
    SECTION("less than one second left: repeated reports cannot extend the wait") {
        f["prior_wait"]["left_ms"] = 120;
        const auto held = plan(0ms);
        REQUIRE(held.wait);
        REQUIRE(held.wait->review);
        CHECK(held.wait->review->until == Clock::time_point{} + 120ms);
        f["prior_wait"] = replay::wait_record(&*held.wait, Clock::time_point{} + 119ms);
        const auto repeat = plan(119ms);
        REQUIRE(repeat.wait);
        CHECK(repeat.wait->review == held.wait->review);
        f["prior_wait"] = replay::wait_record(&*repeat.wait, Clock::time_point{} + 120ms);
        const auto expired = plan(120ms);
        CHECK_FALSE(expired.wait);
        REQUIRE(expired.detour);
        CHECK(expired.detour->edges == original.at("edges").get<std::vector<std::uint32_t>>());
    }
    SECTION("a fork cannot start a second wait without matching final arrival evidence") {
        SECTION("stop without arrival") { state.erase("arrival"); }
        SECTION("start report only") { state.erase("arrival"); state["departure_state_ms"] = 1; }
        SECTION("other order") { state["arrival"]["order"]["revision"] = 6; }
        SECTION("unconfirmed exit") { state["confirmed_exit_edges"] = 0; }
        SECTION("not the last confirmed edge") { state["confirmed_exit_edges"] = 2; }
        SECTION("wrong step") { f["prior_wait"]["base"] = "other/0/s1"; }
        SECTION("expired before arrival") { f["prior_wait"]["left_ms"] = 0; }
        const auto choice = plan(0ms);
        CHECK_FALSE(choice.wait);
        REQUIRE(choice.detour);
        CHECK(choice.detour->edges == original.at("edges").get<std::vector<std::uint32_t>>());
    }
}

TEST_CASE("A separate acceptance State does not lose the fork wait across a step change",
          "[fork-return][fork-step-start][decision-replay]") {
    using namespace std::chrono_literals;
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_fork_return.json";
    const auto data = json::parse(std::ifstream(file)).at("step_change");
    const auto graph = read_map(data.at("map"));
    const auto speed = data.at("map").at("speed").get<double>();
    TimedDetourPlanner planner(graph, speed);
    routing::Router router(graph, speed);
    auto accepted = data.at("accepted");
    const auto start = accepted.at("at_ms").get<Time>();
    const auto tick = [&](const json& f) {
        return Clock::time_point{} + std::chrono::milliseconds(f.at("at_ms").get<Time>() - start);
    };
    const auto plan = [&](json f, const DetourWait* previous = nullptr) {
        const auto now = tick(f);
        // Передаём реальное решение прошлого такта через формат журнала.
        if (previous) f["prior_wait"] = replay::wait_record(previous, now);
        return replay_frame(graph, router, planner, f, false, now);
    };
    const auto hold = [](const GateResult& r) {
        CAPTURE(r.reason);
        REQUIRE_FALSE(r.granted);
        REQUIRE_FALSE(r.detour);
        REQUIRE(r.wait);
        return *r.wait;
    };
    const auto update = [&](std::size_t i) {
        auto frame = accepted;
        frame.update(data.at("updates").at(i));
        // Исходная версия уходила в объезд до проверки остановки.
        // Оба ответа взяты из успешного заезда с той же картой и резервами.
        frame.update(data.at("stop_checks"));
        return frame;
    };
    const auto original = read_detour_wait(accepted, {});
    REQUIRE(original);
    REQUIRE(original->continuation_deadline);
    const auto peer = original->blocker;
    auto moving = update(0);
    REQUIRE(data.at("old_detour").at("nodes").at(1) == graph.node_index.at("n019"));

    SECTION("State before driving, then the original failed frames 76, 77 and 79") {
        const auto pending = hold(plan(accepted));
        REQUIRE(pending.review);
        CHECK(pending.review->awaiting_step_start);
        CHECK_FALSE(pending.fork_exit);
        CHECK(pending.until == original->until);
        CHECK(pending.continuation_deadline == original->continuation_deadline);
        CHECK(pending.review->until == Clock::time_point{} + 1s);
        auto duplicate = accepted;
        duplicate["at_ms"] = start + 50;
        const auto repeated = hold(plan(duplicate, &pending));
        CHECK(repeated == pending);
        auto& stamp = duplicate["observations"][peer]["departure_state_ms"];
        stamp = stamp.get<Time>() + 50;
        const auto still_starting = hold(plan(duplicate, &repeated));
        CHECK(still_starting == pending);

        const auto confirmed = hold(plan(moving, &still_starting));
        REQUIRE(confirmed.fork_exit);
        // Результат одинаков при одном и при нескольких тактах между State.
        const auto together = hold(plan(moving, &*original));
        CHECK(confirmed == together);
        CHECK_FALSE(confirmed.review);
        CHECK(confirmed.blocker_order == (DetourOrder{graph.version, 1}));
        CHECK(confirmed.until == tick(moving) + 9264ms);
        CHECK(confirmed.continuation_deadline == original->continuation_deadline);
        CHECK(confirmed.until <= *original->continuation_deadline);
        auto prior = confirmed;
        for (auto i : {1u, 2u}) {
            prior = hold(plan(update(i), &prior));
            CHECK(prior.until == confirmed.until);
            CHECK(prior.continuation_deadline == confirmed.continuation_deadline);
        }
        // Даже после исходных 7182 мс n012 остаётся закрытым до State с n041.
        moving["at_ms"] = start + 7300;
        moving["observations"][peer]["fresh"] = false;
        prior = hold(plan(moving, &prior));
        CHECK(prior.until == confirmed.until);
        const auto& clear = data.at("clear");
        moving["at_ms"] = data.at("updates").at(0).at("at_ms").get<Time>() + clear.at("elapsed").get<Time>();
        moving["held"] = clear.at("held");
        moving["occupants"] = clear.at("occupants");
        const auto direct = plan(moving, &prior);
        REQUIRE(direct.granted);
        CHECK_FALSE(direct.detour);
        CHECK_FALSE(direct.wait);
        CHECK(direct.released_nodes == moving.at("wanted").at("nodes").size());
    }

    SECTION("no new allowance for a different mission or attempt") {
        SECTION("another mission") { accepted["prior_wait"]["base"] = "other/0/s0"; }
        SECTION("another attempt") { accepted["prior_wait"]["base"] = "peer11/1/s0"; }
        SECTION("unrelated step") { accepted["prior_wait"]["base"] = "peer11/0/s3"; }
        const auto pending = hold(plan(accepted));
        CHECK_FALSE(pending.continuation_deadline);
        const auto result = plan(moving, &pending);
        CHECK_FALSE((result.granted && !result.detour));
        if (result.wait) CHECK_FALSE(result.wait->fork_exit);
    }

    SECTION("an acceptance alone cannot extend the wait") {
        SECTION("old allowance too short") { accepted["prior_wait"]["continuation_left_ms"] = 8000; }
        SECTION("stale observation") { moving["observations"][peer]["fresh"] = false; }
        SECTION("different map") { moving["observations"][peer]["moving_order"]["map_version"] = 2; }
        SECTION("incomplete exit") { moving["observations"][peer]["confirmed_exit_edges"] = 1; }
        SECTION("review expired") { moving["at_ms"] = start + 1000; }
        SECTION("the waiting point is unsafe") { moving["branch_stops"][std::to_string(graph.node_index.at("n085"))] = false; }
        SECTION("a competing robot is ready") {
            moving["ready_opposing"][0]["queued"] = true;
            moving["ready_opposing"].push_back({{"path", data.at("old_detour").at("nodes")}, {"queued", false}});
        }
        SECTION("the peer stopped") { moving["observations"][peer] = replay::observation({}); }
        SECTION("the peer changed again") { moving["held"][1]["key"] = "peer11/0/s2"; }
        const auto pending = hold(plan(accepted));
        const auto result = plan(moving, &pending);
        CHECK_FALSE((result.granted && !result.detour));
        if (result.wait) {
            CHECK_FALSE(result.wait->fork_exit);
            CHECK(result.wait->until <= original->until);
        }
    }

    SECTION("pause after the confirmed start immediately allows only the free bypass") {
        const auto pending = hold(plan(accepted));
        const auto confirmed = hold(plan(moving, &pending));
        REQUIRE(confirmed.fork_exit);
        auto stopped = update(1);
        stopped["observations"][peer] = replay::observation({});
        const auto turn = plan(stopped, &confirmed);
        REQUIRE(turn.detour);
        CHECK_FALSE(turn.wait);
        CHECK(turn.detour->nodes == data.at("old_detour").at("nodes").get<std::vector<std::uint32_t>>());
    }
}

TEST_CASE("Compare the ready exit with the planned departure at a step boundary",
          "[step-intent][decision-replay]") {
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto map = json::parse(std::ifstream(dir / "v10_entry_order.json")).at("map");
    const auto cases = json::parse(std::ifstream(dir / "v10_step_intent.json"));
    const auto index = GENERATE(0, 1);
    const auto& f = cases.at(index);
    CAPTURE(f.at("source"), f.at("line"), f.at("plan_line"));
    auto graph = read_map(map);
    const auto speed = map.at("speed").get<double>();
    auto fleet = f.at("occupants").get<std::vector<TrafficOccupant>>();
    auto held = f.at("held").get<std::vector<ProtectedRoute>>();
    const auto before = held;
    const auto ready = f.at("ready").get<ProtectedRoute>();
    auto nodes = f.at("nodes").get<std::vector<std::string>>();
    auto edges = f.at("edges").get<std::vector<std::string>>();
    const auto peer = std::ranges::find(held, f.at("peer").get<std::string>(), &ProtectedRoute::robot);
    REQUIRE(peer != held.end());
    REQUIRE(peer->nodes.size() == 1);
    REQUIRE(graph.nodes[peer->nodes.back()].id == "n059");
    // В B1 подставляем уже проверенный в 16б вариант до n050. В B5 он был выдан.
    // Из первого кадра s1 берём только геометрию плана. Резервы и State остаются из s0.
    REQUIRE(graph.nodes[ready.nodes.back()].id == "n050");
    REQUIRE(FixedRouteGate{}.check(graph, fleet, held, ready).granted);
    bool stop = true;
    const auto compare = [&](Time eta = 0) {
        return preview_step(graph, GrantWindow(graph, speed), fleet, held, ready, *peer,
            eta, nodes, edges, [&](auto node, bool final) {
                CHECK(graph.nodes[node].id == "n058");
                CHECK_FALSE(final);
                return stop;
            });
    };
    SECTION("same decision on either side of the assignment acknowledgement") {
        const auto cost = compare();
        REQUIRE(cost);
        CHECK(cost->ready_first == 14160);
        // n070 подтверждает выезд из n008. Ещё одно ребро до n058 уже не общее.
        CHECK(cost->peer_first == 13213);
        CHECK(cost->review_ms() == 0);
        const GrantRank waiting{1, 5884}, arriving{1, 0};
        CHECK_FALSE(cost->prefer_peer(waiting, arriving));
        CHECK(StepOrder{cost->peer_first, cost->ready_first}.prefer_peer(arriving, waiting));
        CHECK(held == before);
        peer->key.back() = '1';
        REQUIRE(compare());
        CHECK(compare()->review_ms() == 0);
    }
    SECTION("a shorter departure can repay waiting but a distant one cannot") {
        graph.edges.at(graph.edge_index.at(edges[2])).length = 1.0;
        const auto close = compare(200);
        REQUIRE(close);
        CHECK(close->ready_first == 13960);
        CHECK(close->peer_first == 9409);
        CHECK(close->review_ms() == 3551);
        CHECK(close->prefer_peer({1, 6000}, {1, 0}));
        CHECK_FALSE(close->prefer_peer({2, 30000}, {1, 0}));
        REQUIRE(compare(3000));
        CHECK(compare(3000)->review_ms() == 0);
        CHECK_FALSE(compare(GrantWindow::renew_before + 1));
        CHECK_FALSE(compare(-1));
        CHECK(held == before);
    }
    SECTION("no forecast on a forbidden stop, invalid edge or discontinuity") {
        stop = false;
        CHECK_FALSE(compare());
        stop = true;
        std::swap(edges[1], edges[2]);
        CHECK_FALSE(compare());
        std::swap(edges[1], edges[2]);
        nodes.front() = "n071";
        CHECK_FALSE(compare());
        nodes.front() = "n059";
        nodes[1] = "n070";
        CHECK_FALSE(compare());
        CHECK(held == before);
    }
    SECTION("a new reservation wins over the preview") {
        const auto owner = std::ranges::find(held, ready.robot, &ProtectedRoute::robot);
        REQUIRE(owner != held.end());
        *owner = ready;
        CHECK_FALSE(compare());
        CHECK(*owner == ready);
    }
    SECTION("the waiting point must be reachable and free") {
        fleet.push_back({"parked", graph.map_id, "n058", true, false, 0.55});
        CHECK_FALSE(compare());
        CHECK(held == before);
    }
    SECTION("arrival on a previous base is not a departure if this is the last step") {
        peer->terminal_parking = true;
        CHECK_FALSE(compare());
        peer->terminal_parking = false;
        ++peer->version;
        CHECK_FALSE(compare());
    }
    SECTION("different starts cannot stop on their shared prefix or intersect twice") {
        const GrantWindow window(graph, speed);
        const auto a = IntersectionApproach{std::span(ready.nodes).subspan(ready.reached),
            std::span(ready.edges).subspan(ready.reached), 0};
        const auto other = f.at("nodes").get<std::vector<std::string>>();
        std::vector<std::uint32_t> path, lanes;
        for (const auto& n : other) path.push_back(graph.node_index.at(n));
        for (const auto& e : edges) lanes.push_back(graph.edge_index.at(e));
        const auto stop = [&](std::size_t n) {
            return step_order(window, a, {std::span(path).first(n + 1), std::span(lanes).first(n), 0});
        };
        CHECK_FALSE(stop(2));
        CHECK(stop(4));
        CHECK_FALSE(stop(7));
    }
}

TEST_CASE("The forecast cannot extend a wait at the same confirmed node", "[step-intent][grant-wait]") {
    using namespace std::chrono_literals;
    GrantWait wait;
    const auto t = GrantWait::Clock::time_point{};
    const GrantWait::Position here{1, 1, 7};
    CHECK_FALSE(wait.review_step(t, 5s));
    wait.observe(here, true, t);
    CHECK_FALSE(wait.review_step(t, 0ms));
    CHECK(wait.review_step(t, 3s) == t + 3s);
    wait.observe(here, true, t + 100ms);
    CHECK(wait.review_step(t + 100ms, 5s) == t + 3s);
    CHECK(wait.review_step(t + 200ms, 1s) == t + 1200ms);
    CHECK_FALSE(wait.review_step(t + 1200ms, 5s));
    wait.observe(here, true, t + 2s);
    CHECK_FALSE(wait.review_step(t + 2s, 5s));
    wait.observe({1, 1, 8}, true, t + 3s);
    CHECK(wait.review_step(t + 3s, 1s) == t + 4s);
    CHECK(StepOrder{25000, 50}.review_ms() == GrantWindow::renew_before);
    CHECK(StepOrder{4000, 3000}.review_ms() == 0);
}

TEST_CASE("A stopped group leader can clear the opposing lane immediately after a junction",
          "[junction-lane][group-passage][decision-replay]") {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_junction_lane.json";
    std::ifstream input(file);
    REQUIRE(input.good());
    const auto data = json::parse(input);
    const auto& frame = data.at("frame");
    const auto graph = read_map(data.at("map"));
    const TimedDetourPlanner planner(graph, data.at("map").at("speed").get<double>());
    const auto& window = planner.grant_window;
    routing::Router router(graph, 1);
    const auto wanted = frame.at("wanted").get<ProtectedRoute>();
    const auto held = frame.at("held").get<std::vector<ProtectedRoute>>();
    auto fleet = frame.at("occupants").get<std::vector<TrafficOccupant>>();
    const auto self = std::ranges::find(held, wanted.robot, &ProtectedRoute::robot);
    REQUIRE(self != held.end());
    REQUIRE(self->reached == self->edges.size());
    const auto issued = std::span(self->nodes).subspan(self->reached);
    const auto path = std::span(wanted.nodes).subspan(self->reached);
    const auto edges = std::span(wanted.edges).subspan(self->reached);
    REQUIRE(frame.at("group_stop").at("first") == true);
    REQUIRE(frame.at("window_edges") == 0);
    REQUIRE(replay_frame(graph, router, planner, frame, false).granted);
    REQUIRE(graph.nodes[path.front()].id == "n083");

    // Старый расчёт не дошёл до n024. Восстанавливаем заявки из выданных
    // заказов и проверяем выезды соседей независимо от старого результата.
    TrafficPassages claims;
    std::vector<ParkingContinuation> departures;
    for (const auto& peer : held) {
        REQUIRE_FALSE(peer.terminal_parking);
        if (peer.robot == self->robot) continue;
        for (auto v : std::span(peer.nodes).subspan(peer.reached))
            claims.add(peer.map, graph.nodes[v].id, peer.robot, TrafficPassages::Part::Retained);
        const auto& tail = data.at("tails").at(peer.robot);
        for (const auto& id : tail)
            claims.add(peer.map, id.get_ref<const std::string&>(), peer.robot, TrafficPassages::Part::UnreleasedTail);
        if (!tail.empty())
            departures.push_back({peer.nodes.back(), graph.node_index.at(tail.back().get<std::string>())});
    }
    GrantWindow::PassageEdges shared;
    for (const auto& claim : frame.at("opposing")) shared.set(claim.at("edge_index").get<std::size_t>());
    REQUIRE(shared.to_ullong() == frame.at("shared_edges"));
    const auto prefix = [&](std::size_t count) {
        auto route = wanted;
        route.edges.resize(self->reached + count);
        route.nodes.resize(route.edges.size() + 1);
        return route;
    };
    const auto safe = [&](std::size_t end) {
        const auto node = path[end];
        return claims.can_wait(self->map, graph.nodes[node].id, self->robot) &&
            FixedRouteGate{}.check(graph, fleet, held, prefix(end)).granted &&
            !parking_blocks_exit(router, node, {}, departures);
    };
    REQUIRE_FALSE(safe(2)); // n082 нужна соседям.
    REQUIRE(safe(6));
    REQUIRE(graph.nodes[path[6]].id == "n024");
    const auto clear = edges.size();
    CHECK(window.junction_end(issued, path, clear, true, safe) == 0); // Без решения очереди.

    SECTION("the selected exit survives the final check on the truncated base") {
        const std::array stopped{StoppedPassage{path, {}, shared, true, false, edges, 1}};
        const std::array scores{PassageTiming{0, 0, {}, true}};
        const auto choice = plan_opposing_passage(window, scores, stopped,
            [&](auto, auto end) { return safe(end); });
        REQUIRE(choice);
        REQUIRE(choice->edges == 6);
        REQUIRE(choice->shared == shared);
        const auto count = choice->edges;
        CHECK(window.junction_end(issued, path, clear, true, safe, shared) == count);
        CHECK(window.junction_end(issued, path.first(count + 1), count, false,
            [&](auto i) { return i == count; }, shared) == count);
        // Новый резерв посередине не позволяет сократить выдачу до встречного ребра.
        CHECK(window.junction_end(issued, path, count - 1, true, safe, shared) == 0);
    }
    SECTION("a parked robot at the exit prevents the entire passage") {
        fleet.push_back({"parked", graph.map_id, "n024", true, false, 0.55});
        REQUIRE_FALSE(safe(6));
        CHECK(window.junction_end(issued, path, clear, true, safe, shared) == 0);
    }
    SECTION("a second independent conflict stays outside the grant") {
        claims.add(self->map, "n024", "waiting", TrafficPassages::Part::UnreleasedTail);
        CHECK(window.shared_exit(path, clear, shared, safe) == 7); // n078 до второй полосы.
        claims.add(self->map, "n078", "waiting", TrafficPassages::Part::UnreleasedTail);
        CHECK(window.shared_exit(path, clear, shared, safe) == 0);
    }
}

TEST_CASE("A single opponent can leave a long detour without taking another approach",
          "[opposing-exit][joint-passage][decision-replay]") {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_joint_crossing.json";
    const auto data = json::parse(std::ifstream(file));
    const auto& sample = data.at("cases").at(GENERATE(0, 1));
    const auto& f = sample.at("frame");
    const auto g = read_map(data.at("map"));
    const auto speed = data.at("map").at("speed").get<double>();
    routing::Router router(g, speed);
    const TimedDetourPlanner planner(g, speed);
    const auto& window = planner.grant_window;
    const auto replayed = replay_frame(g, router, planner, f, false);
    REQUIRE(replayed.granted);
    REQUIRE(replayed.detour);
    const auto& route = *replayed.detour;
    const auto grant = f.at("window_edges").get<std::size_t>();
    const auto issued = sample.at("issued").get<ProtectedRoute>();
    REQUIRE(grant == 10);
    REQUIRE(std::ranges::equal(issued.nodes, std::span(route.nodes).first(grant + 1)));
    const auto wanted = sample.at("near").get<ProtectedRoute>();
    auto people = f.at("occupants").get<std::vector<TrafficOccupant>>();
    const auto original = f.at("held").get<std::vector<ProtectedRoute>>();
    auto held = original;
    const auto base = [](auto& rows, const auto& id) -> auto& {
        const auto it = std::ranges::find(rows, id, &ProtectedRoute::robot);
        REQUIRE(it != rows.end());
        return *it;
    };
    const auto& far = base(original, issued.robot);
    const auto& near = base(original, wanted.robot);
    std::vector<std::string> planned;
    for (auto e : wanted.edges) planned.push_back(g.edges[e].id);
    TrafficPassages claims;
    // Восстанавливаем выданные участки и horizon шести роботов до замены.
    std::map<std::string, std::vector<std::uint32_t>> paths;
    for (const auto& owner : original) {
        auto& path = paths[owner.robot];
        path.push_back(owner.nodes.back());
        for (auto v : std::span(owner.nodes).subspan(owner.reached))
            claims.add(g.map_id, g.nodes[v].id, owner.robot, TrafficPassages::Part::Retained);
        for (const auto& node : sample.at("tails").at(owner.robot))
            path.push_back(g.node_index.at(node.get<std::string>()));
        for (std::size_t i = 1; i < path.size(); ++i) {
            TrafficPassages::Direction direction{};
            if (i + 1 < path.size()) direction = {g.nodes[path[i-1]].id, g.nodes[path[i+1]].id};
            claims.add(g.map_id, g.nodes[path[i]].id, owner.robot,
                       TrafficPassages::Part::UnreleasedTail, direction);
        }
    }
    REQUIRE(paths.at(near.robot) == wanted.nodes);
    paths.at(far.robot) = route.nodes;
    const auto actor = std::ranges::find(people, near.robot, &TrafficOccupant::robot);
    REQUIRE(actor != people.end());
    REQUIRE(actor->pose);
    const bool ready = actor->pose->order.ends_with("-4-s1");
    REQUIRE(ready == (sample.at("run") == 6));
    // На B7 предыдущий заказ уже завершён, но первый State нового шага ещё в пути.
    std::vector<StoppedPassage> group;
    for (const auto& id : {far.robot, near.robot, std::string{"amr-04"}, std::string{"amr-05"}}) {
        const auto nodes = std::span<const std::uint32_t>(paths.at(id));
        const auto count = std::min(nodes.size(), GrantWindow::intersection_lookahead + 1);
        group.push_back({nodes.first(count), {}, {}, id == far.robot || (id == near.robot && ready)});
        group.back().robot = base(original, id).robot;
    }
    for (auto& owner : group)
        for (const auto& other : group)
            if (&owner != &other) owner.shared |= opposing_edges_for(owner.nodes, other.nodes);
    REQUIRE(group.front().shared.to_ullong() == f.at("shared_edges").get<unsigned long long>());
    const auto can_stop = [&](auto i, auto end) {
        const auto node = group[i].nodes[end];
        return claims.can_wait(g.map_id, g.nodes.at(node).id, group[i].robot) &&
            std::ranges::none_of(group, [&](const auto& other) {
                return other.robot != group[i].robot && std::ranges::contains(other.nodes, node);
            });
    };
    // Даже при мгновенном State №4 не может первой освободить исходную полосу.
    auto reverse = group;
    reverse[0].ready = false;
    reverse[1].ready = true;
    CHECK_FALSE(first_stopped_exit(window, reverse, can_stop));
    const auto first = first_stopped_exit(window, group, can_stop);
    REQUIRE(first);
    REQUIRE(first->member == 0);
    REQUIRE(first->edges == grant);
    REQUIRE(FixedRouteGate{}.check(g, people, held, issued).granted);
    REQUIRE(joint_opponent(group, *first) == 1);
    auto swapped = group;
    std::ranges::swap(swapped.front(), swapped.back());
    CHECK(joint_opponent(swapped, {3, grant, first->shared}) == 1);
    auto ambiguous = group;
    ambiguous.push_back(group[1]);
    CHECK_FALSE(joint_opponent(ambiguous, *first));
    ambiguous.pop_back();
    ambiguous[2].rank.score++;
    CHECK_FALSE(joint_opponent(ambiguous, *first));
    CHECK_FALSE(joint_opponent(group, {0, grant, GrantWindow::PassageEdges{2}}));
    CHECK_FALSE(joint_opponent(group, {group.size(), grant, first->shared}));
    REQUIRE_FALSE(claims.can_wait(g.map_id, "n023", far.robot, near.robot));
    REQUIRE_FALSE(claims.can_wait(g.map_id, "n005", far.robot, near.robot));
    const auto choose = [&] {
        return replay_joint_passage(g, router, window, people, held, claims, far, route, grant, near, planned);
    };
    const auto pair = choose();
    REQUIRE(pair);
    REQUIRE(pair->approach == 2);
    CHECK(g.nodes.at(route.nodes.at(pair->approach)).id == "n030");
    CHECK(g.nodes.at(pair->side.nodes.at(1)).id == "n001");
    CHECK(g.nodes.at(pair->side.nodes.at(2)).id == "n052");
    CHECK(pair->side.nodes.back() == wanted.nodes.back());
    CHECK_FALSE(std::ranges::contains(pair->side.nodes, g.node_index.at("n086")));
    CHECK_FALSE(std::ranges::contains(pair->side.nodes, g.node_index.at("n023")));
    const auto lane = std::span(route.nodes).first(grant + 1);
    const auto side = std::span(pair->side.nodes);
    CHECK(opposing_edges_for(lane, side).none());
    CHECK(opposing_edges_for(side, lane).none());
    const auto arrival = window.remaining_time(std::span(route.edges).first(9), {0, 1.0});
    const auto exit_time = window.remaining_time(std::span(pair->side.edges).first(2), {0, 1.0});
    const auto approach_time = window.remaining_time(std::span(route.edges).first(2), {0, 1.0});
    const auto extra = (pair->side.seconds - router.path_seconds(wanted.edges)) * 1000;
    CAPTURE(arrival, exit_time, approach_time, extra);
    CHECK(extra > 0);
    CHECK(extra + std::max(exit_time, approach_time) + passage_margin < arrival);
    CHECK(held == original);
    SECTION("no command without confirmation of the correct revision") {
        const JointBoundary owner{far.key, far.version, 0};
        JointBoundary postponed;
        if (!ready) {
            REQUIRE(postponed.defer_once(owner));
            CHECK_FALSE(postponed.defer_once(owner));
        }
        const JointApproach hint{owner, 5, "near", near.key, 1, {route, pair->approach}};
        CHECK_FALSE(hint.matches(owner, 5, near, 0));
        CHECK_FALSE(hint.matches(owner, 6, near, 1));
        CHECK(hint.matches(owner, 5, near, 1));
    }
    SECTION("an issued long base cannot be replaced") {
        base(held, far.robot) = issued;
        CHECK_FALSE(choose());
    }
    SECTION("a new near reservation invalidates the plan") {
        base(held, near.robot).key += "-retry";
        CHECK_FALSE(choose());
    }
    SECTION("another robot has reserved the entrance") {
        claims.add(g.map_id, "n001", "other", TrafficPassages::Part::UnreleasedTail);
        CHECK_FALSE(choose());
    }
    SECTION("a reserved crossing is not an unissued transit") {
        claims.add(g.map_id, "n023", "other", TrafficPassages::Part::Retained);
        CHECK_FALSE(choose());
    }
    SECTION("a destination on the crossing prevents the shortcut") {
        claims.add(g.map_id, "n005", "other", TrafficPassages::Part::UnreleasedTail);
        CHECK_FALSE(choose());
    }
    SECTION("a turn is not a crossing") {
        claims.add(g.map_id, "n005", "other", TrafficPassages::Part::UnreleasedTail, {"P","P"});
        CHECK_FALSE(choose());
    }
    SECTION("a parked robot blocks the side exit") {
        people.push_back({"park", g.map_id, "n052", true, false, 0.55});
        CHECK_FALSE(choose());
    }
    SECTION("a parked robot blocks the approach") {
        people.push_back({"park", g.map_id, "n023", true, false, 0.55});
        CHECK_FALSE(choose());
    }
    SECTION("neither approach can reserve the other exit") {
        auto& next = base(held, near.robot);
        next.nodes.assign(side.begin(), side.begin() + 3);
        next.edges.assign(pair->side.edges.begin(), pair->side.edges.begin() + 2);
        const auto clear = [&](std::size_t n) {
            return FixedRouteGate{}.detour_approach_clear(g, people, held, far, route, n,
                [&](auto v) { return claims.can_wait(g.map_id, g.nodes[v].id, far.robot, near.robot); });
        };
        CHECK(clear(pair->approach));
        CHECK_FALSE(clear(grant));
        CHECK_FALSE(clear(1));

        // Освобождение n023 учитываем только после State о прибытии в n030.
        auto& main = base(held, far.robot);
        main.nodes.assign(lane.begin(), lane.begin() + 3);
        main.edges.assign(route.edges.begin(), route.edges.begin() + 2);
        auto third = base(held, "amr-04");
        const auto& approach = paths.at(third.robot);
        REQUIRE(g.nodes.at(approach.front()).id == "n083");
        for (std::size_t i = 1; i <= 6; ++i) {
            const auto it = std::ranges::find_if(g.edges, [&](const auto& e) {
                return e.from == approach[i - 1] && e.to == approach[i];
            });
            REQUIRE(it != g.edges.end());
            third.nodes.push_back(it->to);
            third.edges.push_back(static_cast<std::uint32_t>(it - g.edges.begin()));
        }
        REQUIRE(g.nodes.at(third.nodes.back()).id == "n024");
        const auto robot = std::ranges::find(people, far.robot, &TrafficOccupant::robot);
        REQUIRE(robot != people.end());
        REQUIRE(robot->pose);
        for (auto reached : {0u, 1u, 2u}) {
            main.reached = reached;
            const auto& pos = g.nodes.at(main.nodes.at(reached));
            robot->node = pos.id;
            robot->pose = ObservedTrafficPose{pos.x, pos.y, robot->pose->order, reached * 2};
            const auto permit = FixedRouteGate{}.check(g, people, held, third);
            CAPTURE(reached, permit.blocking_robot);
            CHECK(permit.granted == (reached == 2));
        }
    }
}

TEST_CASE("A pending joint approach keeps the intersection clear for one decision", "[joint-cycle][joint-passage]") {
    const auto input = std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_joint_cycle.json";
    const auto data = json::parse(std::ifstream(input));
    const auto& row = data.at("cases").at(GENERATE(0, 1));
    const auto g = read_map(data.at("map"));
    const auto& first = row.at("decision");
    const auto& third = row.at("third");
    const auto& later = row.at("later");
    CAPTURE(row.at("name"), row.at("line"));
    const bool ready = row.at("name") == "free";
    REQUIRE(first.contains(ready ? "joint_exit" : "await_step"));
    REQUIRE(first.at("at_ms") == third.at("at_ms"));
    REQUIRE(first.at("at_ms") < later.at("at_ms"));
    const auto before = first.at("held").get<std::vector<ProtectedRoute>>();
    const auto held = third.at("held").get<std::vector<ProtectedRoute>>();
    const auto people = third.at("occupants").get<std::vector<TrafficOccupant>>();
    const auto wanted = third.at("wanted").get<ProtectedRoute>();
    const auto base = [](auto& rows, const auto& id) -> auto& {
        const auto it = std::ranges::find(rows, id, &ProtectedRoute::robot);
        REQUIRE(it != rows.end());
        return *it;
    };
    const auto& far = base(before, "amr-01");
    const auto& near = base(before, "amr-02");
    const auto& moving = base(held, wanted.robot);
    const auto speed = data.at("map").at("speed").get<double>();
    routing::Router router(g, speed);
    const TimedDetourPlanner planner(g, speed);
    const auto choice = replay_frame(g, router, planner, first, false);
    REQUIRE(choice.granted);
    REQUIRE(choice.detour);
    const auto& path = *choice.detour;
    CHECK(path.nodes == first.at("gate").at("detour").at("nodes").get<std::vector<std::uint32_t>>());
    REQUIRE(replay_frame(g, router, planner, third, false).granted);
    std::vector<std::string> planned;
    const auto ids = row.at("planned").get<std::vector<std::string>>();
    for (std::size_t i = 1; i < ids.size(); ++i) planned.push_back(ids[i-1] + "_" + ids[i]);
    // Возвращаем обе заявки на Y. У ближнего B ещё входит в исходный horizon.
    const std::vector<std::vector<std::string>> initial{ids};
    std::vector<std::vector<std::string>> crossing(1);
    for (auto v : wanted.nodes) crossing[0].push_back(g.nodes[v].id);
    TrafficPassages claims;
    claims.add_active_step(g.map_id, wanted.robot, crossing, {0, moving.reached, moving.nodes.size(), true});
    claims.add_active_step(g.map_id, near.robot, initial, {0, near.reached, near.nodes.size(), true});
    REQUIRE_FALSE(claims.can_wait(g.map_id, "B", far.robot));
    const auto pair = replay_joint_passage(g, router, GrantWindow(g, speed), people, before, claims,
        far, path, first.at("window_edges").get<std::size_t>(), near, planned);
    REQUIRE(pair);
    REQUIRE(pair->approach == 2);
    REQUIRE(g.nodes[path.nodes.at(pair->approach)].id == "B");
    REQUIRE(g.nodes[pair->side.nodes.at(pair->exit_edges)].id == "P");
    const auto& exit = base(held, near.robot);
    REQUIRE(exit.edges.size() == (ready ? pair->exit_edges : 0));
    const FixedRouteGate gate;
    // Без временной защиты третья команда допустима на обоих исходных кадрах.
    REQUIRE(gate.check(g, people, held, wanted).granted);
    const DepartureGeometry geometry{g, people};
    JointCycle cycle;
    const auto permits = [&](const DepartureGeometry& geo, const ProtectedRoute& from, const ProtectedRoute& to) {
        return !cycle.blocker(geo, from.robot, std::span(to.nodes).subspan(from.nodes.size() - 1));
    };
    REQUIRE(permits(geometry, moving, wanted));
    cycle.hold(far, std::span(path.nodes).first(pair->approach + 1));
    CHECK_FALSE(permits(geometry, moving, wanted));
    CHECK(held == third.at("held").get<std::vector<ProtectedRoute>>());
    // До H можно проехать. Продлевать до Y ещё нельзя.
    auto shorter = wanted;
    shorter.nodes.resize(3);
    shorter.edges.resize(2);
    REQUIRE(g.nodes[shorter.nodes.back()].id == "H");
    CHECK(permits(geometry, moving, shorter));
    shorter.nodes.push_back(wanted.nodes[3]);
    shorter.edges.push_back(wanted.edges[2]);
    CHECK_FALSE(permits(geometry, moving, shorter));
    const auto* blocker = cycle.blocker(geometry, moving.robot, std::span(wanted.nodes).subspan(1));
    REQUIRE(blocker);
    CHECK(*blocker == far.robot);
    CHECK_FALSE(cycle.blocker(geometry, far.robot, path.nodes));
    // V, X и Z за пределами выбранного подъезда. Соседний проезд свободен.
    CHECK_FALSE(cycle.blocker(geometry, moving.robot, std::span(path.nodes).subspan(3, 3)));
    auto tight = people;
    const auto wide = std::ranges::find(tight, moving.robot, &TrafficOccupant::robot);
    REQUIRE(wide != tight.end());
    wide->radius = 1.6; // До H два метра. Вместе с корпусом у Y места уже нет.
    CHECK(cycle.blocker({g, tight}, moving.robot, std::span(wanted.nodes).subspan(1, 2)));
    // Тот же номер узла на другой карте не создаёт конфликт.
    auto elsewhere = g;
    elsewhere.map_id += "-other";
    CHECK(permits({elsewhere, people}, moving, wanted));
    elsewhere.map_id = g.map_id;
    ++elsewhere.version;
    CHECK(permits({elsewhere, people}, moving, wanted));
    // Конец прохода снимает запрет, даже если State не пришёл.
    REQUIRE_FALSE(cycle.empty());
    cycle.clear();
    REQUIRE(cycle.empty());
    CHECK(permits(geometry, moving, wanted));

    // В журнале Y уже занят. Изменяем только несостоявшуюся выдачу третьему.
    auto next = later.at("held").get<std::vector<ProtectedRoute>>();
    auto fleet = later.at("occupants").get<std::vector<TrafficOccupant>>();
    REQUIRE_FALSE(gate.detour_approach_clear(g, fleet, next, far, path, pair->approach,
                                            [](auto) { return true; }));
    auto& cross = base(next, wanted.robot);
    REQUIRE(cross.nodes == wanted.nodes);
    cross = moving;
    std::vector<std::vector<std::string>> side(1);
    for (auto v : pair->side.nodes) side[0].push_back(g.nodes[v].id);
    TrafficPassages current;
    current.add_active_step(g.map_id, wanted.robot, crossing, {0, moving.reached, moving.nodes.size(), true});
    current.add_active_step(g.map_id, near.robot, ready ? side : initial, {0, exit.reached, exit.nodes.size(), true});
    const auto allow = [&](auto v) { return current.can_wait(g.map_id, g.nodes.at(v).id, far.robot); };
    REQUIRE(allow(path.nodes[pair->approach]) == ready);
    // В исходном кадре поиск остановился на занятом Y. Для повторного расчёта
    // восстанавливаем наблюдения о движении и пересчитываем допустимые остановки.
    auto retry = later;
    retry["held"] = next;
    for (auto v : path.nodes) retry["can_wait"][std::to_string(v)] = allow(v);
    retry["observations"] = first.at("observations");
    if (ready) {
        retry["observations"][near.robot] = {{"fresh", false}, {"progress", nullptr},
            {"confirmed_exit_edges", exit.edges.size()}, {"moving_order", {{"map_version", g.version}, {"revision", 1}}}};
    }
    const auto again = replay_frame(g, router, planner, retry, false);
    REQUIRE_FALSE(again.wait);
    JointBoundary at{far.key, far.version, first.at("revision").get<std::uint32_t>()};
    if (ready) {
        REQUIRE((!again.granted || again.detour.has_value()));
        if (again.detour) CHECK(again.detour->seconds >= path.seconds);
        const JointApproach hint{at, 1, "b-near", near.key, 1, {path, pair->approach}};
        CHECK_FALSE(hint.matches(at, 1, exit, 0));
        CHECK_FALSE(hint.matches(at, 2, exit, 1));
        REQUIRE(hint.matches(at, 1, exit, 1));
        CHECK_FALSE(gate.detour_approach_clear(g, fleet, next, far, path, pair->approach,
                                               [](auto) { return false; }));
    } else {
        REQUIRE(again.granted);
        REQUIRE(again.detour);
        CHECK(again.detour->nodes == path.nodes);
        JointBoundary deferred;
        REQUIRE(deferred.defer_once(at));
        REQUIRE_FALSE(deferred.defer_once(at));
    }
    const auto count = ready ? pair->approach : first.at("window_edges").get<std::size_t>();
    REQUIRE(gate.detour_approach_clear(g, fleet, next, far, path, count, allow));
    auto issued = far;
    issued.nodes.insert(issued.nodes.end(), path.nodes.begin() + 1, path.nodes.begin() + count + 1);
    issued.edges.insert(issued.edges.end(), path.edges.begin(), path.edges.begin() + count);
    REQUIRE(g.nodes[issued.nodes.back()].id == (ready ? "B" : "Z"));
    auto& owner = base(next, far.robot);
    owner = issued;
    // После реальной выдачи запрет держит сама base до подтверждения B.
    CHECK_FALSE(gate.check(g, fleet, next, wanted).granted);
    owner.reached = far.reached + 1;
    CHECK_FALSE(gate.check(g, fleet, next, wanted).granted);
    ++owner.reached;
    CHECK_FALSE(gate.check(g, fleet, next, wanted).granted);
    const auto actor = std::ranges::find(fleet, far.robot, &TrafficOccupant::robot);
    REQUIRE(actor != fleet.end());
    auto& observed = *actor;
    REQUIRE(observed.pose);
    const auto& stop = g.nodes.at(owner.nodes[owner.reached]);
    observed.node = stop.id;
    observed.pose->sequence = owner.reached * 2;
    observed.pose->x = stop.x;
    observed.pose->y = stop.y;
    CHECK(gate.check(g, fleet, next, wanted).granted);
}

TEST_CASE("A following horizon must not force a detour past the fork", "[fork-followers][decision-replay]") {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/v10_fork_followers.json";
    const auto snapshot = json::parse(std::ifstream(file));
    const auto& map = snapshot.at("map");
    const auto g = read_map(map);
    const auto speed = map.at("speed").get<double>();
    TimedDetourPlanner planner(g, speed);
    routing::Router router(g, speed);
    const auto& b7 = snapshot.at("B7");
    for (auto line : {"1400", "1401"})
        REQUIRE(replay_frame(g, router, planner, b7.at(line)).hold_before_fork(2, false));
    auto frame = b7.at("1407");
    // В B7 старое решение выдало два ребра до n044. Позднее пришлось вернуться.
    REQUIRE_FALSE(replay_frame(g, router, planner, frame).review_at_fork);
    const auto id = [&](const char* name) { return g.node_index.at(name); };
    const auto back = replay_frame(g, router, planner, b7.at("1525"));
    REQUIRE(back.detour);
    CHECK(back.detour->nodes.at(1) == id("n006"));
    // В B8 короткая ветка уже в заказе. Продление на ходу должно сохраниться.
    const auto& b8 = snapshot.at("B8").at("1651");
    REQUIRE(b8.at("window_edges") == 2);
    CHECK_FALSE(replay_frame(g, router, planner, b8).review_at_fork);

    auto wanted = frame.at("wanted").get<ProtectedRoute>();
    auto held = frame.at("held").get<std::vector<ProtectedRoute>>();
    held.reserve(held.size() + 1); // Вариант с новым резервом сохраняет ссылки TrafficPassages.
    auto fleet = frame.at("occupants").get<std::vector<TrafficOccupant>>();
    auto own = std::ranges::find(held, wanted.robot, &ProtectedRoute::robot);
    REQUIRE(own != held.end());
    const auto p = own->nodes.back();
    REQUIRE(p == id("n018"));
    REQUIRE(wanted.nodes.at(own->nodes.size()) == id("n006"));

    // Восстанавливаем все заявки из base и последних order, включая дальнюю №10.
    TrafficPassages claims;
    std::vector<std::vector<std::string>> routes;
    routes.reserve(held.size());
    std::vector<std::uint32_t> parked;
    std::vector<ParkingContinuation> exits;
    for (const auto& peer : held) {
        auto& route = routes.emplace_back();
        for (auto v : peer.nodes) route.push_back(g.nodes[v].id);
        for (const auto& node : b7.at("tails").at(peer.robot)) route.push_back(node.get<std::string>());
        claims.add_active_step(g.map_id, peer.robot, std::span(&route, 1),
                               {0, peer.reached, peer.nodes.size(), true});
        if (peer.terminal_parking) parked.push_back(peer.nodes.back());
        else if (peer.robot != wanted.robot) exits.push_back({peer.nodes.back(), g.node_index.at(route.back())});
    }
    const auto can_wait = [&](auto v) { return claims.can_wait(g.map_id, g.nodes[v].id, wanted.robot); };
    const auto followers = [&](auto from, auto at, auto x) {
        return claims.followers_to_fork(g.map_id, wanted.robot, g.nodes[from].id, g.nodes[at].id, g.nodes[x].id);
    };
    REQUIRE_FALSE(can_wait(p));
    REQUIRE(followers(id("n007"), p, id("n006")));
    REQUIRE_FALSE(parking_blocks_exit(router, p, parked, exits));
    REQUIRE(can_wait(id("n055")));
    // В этом кадре старая версия не запрашивала допуск в P. Добавляем только
    // результаты восстановленных проверок и ожидаем нулевую выдачу.
    frame["fork_followers"] = followers(id("n007"), p, id("n006"));
    frame["fork_stops"][std::to_string(p)] = !parking_blocks_exit(router, p, parked, exits);
    frame.erase("check_departure_loop");
    frame["window_edges"] = 0;
    frame["hold_before_fork"] = true;
    const auto choice = replay_frame(g, router, planner, frame);
    CHECK(choice.hold_before_fork(2, false));
    CHECK_FALSE(choice.hold_before_fork(2, true));
    CHECK_FALSE(choice.hold_before_fork(1, false));
    CHECK_FALSE(choice.detour);

    bool opposed = false;
    std::optional<std::uint32_t> denied;
    DetourTiming timing{planner, [](const auto&) { return DetourObservation{}; }, {}};
    timing.ready_opposing = [&](auto) { return opposed; };
    timing.fork.emplace(router, [&](auto node, bool) {
        return node != denied && !parking_blocks_exit(router, node, parked, exits);
    }, followers);
    const auto decide = [&](bool confirmed) {
        return FixedRouteGate{}.plan_extension(g, fleet, held, wanted, can_wait,
            confirmed ? &router : nullptr, &timing, false, &planner.grant_window, false, {}, confirmed);
    };
    REQUIRE(decide(false).hold_before_fork(2, false));
    SECTION("the approach must still leave a usable exit for others") {
        denied = p;
        CHECK_FALSE(decide(false).review_at_fork);
    }
    SECTION("cannot wait on the exit of the shorter branch") {
        denied = id("n055");
        CHECK_FALSE(decide(false).review_at_fork);
    }
    SECTION("ready opposing traffic") {
        opposed = true;
        CHECK_FALSE(decide(false).review_at_fork);
    }
    SECTION("the alternative exit is occupied") {
        fleet.push_back({"parked", g.map_id, "n055", true, false});
        CHECK_FALSE(decide(false).review_at_fork);
    }
    SECTION("a third robot already owns the exit") {
        held.push_back({"other", "other/0/s0", g.map_id, g.version, {id("n055")}, {}});
        fleet.push_back({"other", g.map_id, "n055", true, true});
        CHECK_FALSE(decide(false).review_at_fork);
    }
    SECTION("after the stop recheck the branch from the same base") {
        // Моделируем State без преждевременной выдачи B7. Резервы соседей сохраняем.
        auto me = std::ranges::find(fleet, wanted.robot, &TrafficOccupant::robot);
        REQUIRE(me != fleet.end());
        REQUIRE(me->pose);
        wanted.reached = own->reached = own->edges.size();
        me->stationary = true;
        me->node = g.nodes[p].id;
        me->pose->x = g.nodes[p].x;
        me->pose->y = g.nodes[p].y;
        me->pose->sequence = 2 * own->reached;
        const auto next = decide(true);
        REQUIRE(next.granted);
        REQUIRE(next.detour);
        REQUIRE(next.shorter_tail);
        const auto& route = next.detour->nodes;
        REQUIRE(route.size() >= 3);
        CHECK(route[0] == p);
        CHECK(route[1] == id("n006"));
        CHECK(route[2] == id("n055"));
        CHECK_FALSE(std::ranges::contains(route, id("n044")));
        CHECK(route.back() == wanted.nodes.back());
        const auto exit = planner.grant_window.junction_end(std::span(own->nodes).last(1), route,
            next.released_nodes - own->nodes.size(), true, [&](auto i) {
                return can_wait(route[i]) && !parking_blocks_exit(router, route[i], parked, exits);
            });
        REQUIRE(exit);
        REQUIRE(*exit == 2);
        CHECK(FixedRouteGate{}.detour_approach_clear(g, fleet, held, *own, *next.detour, *exit, can_wait));
    }
}

TEST_CASE("Only followers may share the approach during fork review", "[fork-followers]") {
    using Part = TrafficPassages::Part;
    TrafficPassages claims;
    const auto accepts = [&] { return claims.followers_to_fork("m", "lead", "A", "P", "X"); };
    claims.add("m", "P", "lead", Part::Retained);
    claims.add("m", "X", "lead", Part::UnreleasedTail, {"P","D"});
    for (auto robot : {"one", "two", "three", "four"}) {
        claims.add("m", "P", robot, Part::UnreleasedTail, {"A","X"});
        claims.add("m", "X", robot, Part::UnreleasedTail, {"P","Z"});
        REQUIRE(accepts());
    }
    claims.add("elsewhere", "X", "other", Part::Retained);
    REQUIRE(accepts());
    const auto [node, part, from, to] = GENERATE(table<std::string_view, Part, std::string_view, std::string_view>({
        {"X", Part::UnreleasedTail, "D", "Z"}, // Боковой проезд.
        {"P", Part::UnreleasedTail, "X", "A"}, // Встречное движение.
        {"P", Part::UnreleasedTail, "", ""},   // Конец пути или неизвестное направление.
        {"P", Part::UnreleasedTail, "A", "A"}, // Разворот.
        {"X", Part::Retained, "", ""},
        {"P", Part::Retained, "", ""}
    }));
    CAPTURE(node, from, to);
    claims.add("m", node, "extra", part, {from, to});
    CHECK_FALSE(accepts());
}


TEST_CASE("Linked passages keep the issued exit separate from a planned encounter in B9",
          "[linked-passages][decision-replay]") {
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto data = json::parse(std::ifstream(dir / "v10_linked_passages.json"));
    const auto graph = read_map(json::parse(std::ifstream(dir / "v10_fork_followers.json")).at("map"));
    REQUIRE(graph.map_id == data.at("map").get<std::string>());
    REQUIRE(graph.version == data.at("version").get<std::uint32_t>());

    // Снимки control и последние известные order. В строке 1245 control уже
    // зарезервировал продолжение, которое ещё не появилось в опубликованном order.
    const auto replay = [&](const char* line) {
        const auto& frame = data.at("frames").at(line);
        LinkedFrame saved(graph, frame);
        const auto routes = saved.routes();
        const auto result = linked_passages(graph, routes);
        REQUIRE(result);
        REQUIRE(result->size() == 6);
        return *result;
    };
    const auto initial = replay("768");
    const auto& start = initial.at("amr-05").sections.at(0);
    CHECK(start.first == 1);
    // В n021 одновременно видны фактический резерв №4 и намерение №3.
    CHECK(std::ranges::contains(start.contacts, PassageContact{"amr-01", 2, 5, false, true, true, false}));
    CHECK(std::ranges::contains(start.contacts, PassageContact{"amr-04", 2, 12, false, false, false, false}));

    const auto a = replay("855"), b = replay("856");
    const auto& five = a.at("amr-05");
    const auto& three = b.at("amr-04");
    CHECK(five.sections == b.at("amr-05").sections);
    CHECK(five.approach_edges == 0);
    CHECK(three.approach_edges == 0);
    REQUIRE(five.sections.size() == 2);
    REQUIRE(three.sections.size() == 1);
    CHECK(five.sections[0].first == 1); // n031 → n021
    CHECK(five.sections[0].last == 2);
    CHECK(three.sections[0].first == 11);
    CHECK(three.sections[0].last == 12); // n053 за участком у №3 свободен от других маршрутов.
    CHECK(five.sections[1].first == 3); // n054 → n005 уже занимает №4.
    CHECK(five.sections[1].last == 4);
    CHECK(std::ranges::all_of(five.sections[1].contacts, [](const auto& c) {
        return c.peer == "amr-01" && c.peer_held;
    }));
    // Встречный следующий шаг №6 известен в 855. №7 ещё не назначена.
    CHECK(five.future == std::vector<FutureOpposition>{
        {"amr-06", 6}, {"amr-06", 7}, {"amr-06", 8}, {"amr-06", 9}});
    CHECK(data.at("frames").at("856").at("window") == 4);

    const auto issued = replay("865");
    CHECK(issued.at("amr-05").sections[0].contacts.at(0).peer_held);
    const auto partial = replay("1036");
    const auto& wait = partial.at("amr-05");
    CHECK(wait.sections.at(0).first == 2); // №3 освободила n031, но ещё занимает n021.
    CHECK(wait.sections.at(0).last == 2);
    CHECK(wait.approach_edges == 1); // Одно ребро до входа. Окно выдачи всё ещё нулевое.
    CHECK(data.at("frames").at("1036").at("window") == 0);
    CHECK(wait.future.empty());
    const auto clear = replay("1057");
    const auto& onward = clear.at("amr-05");
    CHECK(onward.approach_edges == 3); // До n054.
    CHECK(onward.approach_edges == data.at("frames").at("1057").at("window").get<std::size_t>());
    REQUIRE(onward.sections.size() == 1);
    const auto& lane = onward.sections.front();
    CHECK(lane.first == 4);
    CHECK(lane.last == 10);
    // У n006 сходятся две встречные полосы. №7 видна в horizon, №6 уже владеет base.
    CHECK(std::ranges::contains(lane.contacts, PassageContact{"amr-03", 5, 5, false, false, false, true}));
    CHECK(std::ranges::contains(lane.contacts, PassageContact{"amr-06", 6, 5, false, true, false, true}));

    const auto handoff = replay("1245");
    const auto& row = data.at("frames").at("1245").at("routes").at(4);
    REQUIRE(row.at("robot") == "amr-05");
    CHECK(row.at("published_nodes") == 4);
    CHECK(row.at("base_nodes") == 8);
    CHECK(std::ranges::contains(handoff.at("amr-03").sections.at(0).contacts,
        PassageContact{"amr-05", 4, 6, false, true, false, true}));
}

TEST_CASE("B9 compares both merge orders and the independent approach on one snapshot",
          "[linked-order][linked-live][decision-replay]") {
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto data = json::parse(std::ifstream(dir / "v10_linked_passages.json"));
    const auto map = json::parse(std::ifstream(dir / "v10_fork_followers.json")).at("map");
    const auto graph = read_map(map);
    const auto speed = map.at("speed").get<double>();
    GrantWindow window(graph, speed);
    routing::Router router(graph, speed);
    const auto compare = [&](const char* line, bool both_waited = false) {
        const auto& frame = data.at("frames").at(line);
        LinkedFrame saved(graph, frame);
        if (both_waited) {
            // Отдельная гипотеза. В 855 обе заявки ещё ждут. Меняем только
            // подтверждённое положение №4 по 909. Реальный резерв №3 в 909 не отзываем.
            LinkedFrame later(graph, data.at("frames").at("909"));
            REQUIRE(saved.bases.at(0).edges == later.bases.at(0).edges);
            REQUIRE(later.fleet.at(0).node == "n005");
            saved.bases.at(0) = later.bases.at(0);
            saved.plans.at(0).reached = later.plans.at(0).reached;
            saved.fleet.at(0) = later.fleet.at(0);
        }
        auto routes = saved.routes();
        REQUIRE(routes.at(4).base.key.ends_with("-5/0/s1"));
        const bool at_next = frame.at("requested") == "amr-03";
        const auto peer = at_next ? 2 : 3;
        REQUIRE(routes.at(peer).base.key.ends_with(at_next ? "-7/0/s1" : "-3/0/s1"));
        const std::array ordered{routes[4],routes[peer],routes[0],routes[1],routes[at_next ? 3 : 2],routes[5]};
        std::map<std::string, ProtectedRoute> held;
        TrafficPassages requests;
        for (const auto& [base, plan, next] : routes) {
            held.emplace(base.robot, base);
            for (auto k = base.reached; k < plan.nodes.size(); ++k)
                requests.add(graph.map_id, graph.nodes[plan.nodes[k]].id, plan.robot,
                    k < base.nodes.size() ? TrafficPassages::Part::Retained : TrafficPassages::Part::UnreleasedTail);
        }
        const RouteScene scene{graph, router, window, saved.fleet, held, {},
            [&](const ProtectedRoute& plan, auto k, auto) {
                return k == plan.edges.size() ||
                    requests.can_wait(graph.map_id, graph.nodes[plan.nodes[k]].id, plan.robot);
            }};
        const auto original = held;
        const auto fleet = saved.fleet;
        const auto result = compare_linked_orders(scene, ordered);
        // Тот же вход, что у MissionRunner. Порядок хранения резервов не задаёт очередь.
        const std::array ready{LinkedReady{ordered[0].base.robot,1,1},
                               LinkedReady{ordered[1].base.robot,1,1}};
        const auto turns = linked_turns(scene, routes, ready);
        if (result.selected == LinkedChoice::Recheck) {
            CHECK(turns.empty());
        } else {
            REQUIRE(turns.size() == 2);
            const auto& five = turns.at("amr-05");
            const auto& three = turns.at("amr-04");
            CHECK(five.peer == "amr-04");
            CHECK(three.peer == "amr-05");
            CHECK(five.entry == graph.node_index.at("n031"));
            CHECK(three.entry == five.entry);
            CHECK_FALSE(three.approach);
            CHECK(five.moves() == both_waited);
            CHECK(three.moves() == !both_waited);
            const auto& lead = both_waited ? five : three;
            CHECK(lead.limit.nodes.back() == graph.node_index.at(both_waited ? "n054" : "n067"));
            CHECK(lead.fits(ordered[both_waited ? 0 : 1].plan));
            CHECK(linked_preference(turns, ordered[0].plan, ordered[1].plan) == !both_waited);
            CHECK(linked_preference(turns, ordered[1].plan, ordered[0].plan) == both_waited);
            const auto& offer = lead.limit;
            CHECK_FALSE(joint_base_issue(graph, router, saved.fleet, held, std::span(&offer, 1), {}));
        }
        CHECK(held == original);
        CHECK(saved.fleet == fleet);
        return result;
    };
    using Pick = LinkedChoice::Pick;
    const auto closed = compare("768");
    CHECK(closed.selected == Pick::Recheck);
    for (const auto& option : closed.options) CHECK(option.edges == std::array<std::size_t,2>{0,0});
    for (const auto line : {"855","856"}) {
        const auto decision = compare(line);
        CAPTURE(line);
        CHECK(decision.selected == Pick::Reverse); // Первый кандидат №5. Только №3 может выехать.
        CHECK(decision.options[0].edges[0] == 0);
        CHECK(decision.options[1].edges[1] == 4);
        CHECK_FALSE(decision.options[1].cost); // Время выезда №5 неизвестно.
        CHECK(decision.options[2].edges == std::array<std::size_t,2>{0,0});
        CHECK(decision.downstream.contains("amr-01"));
        if (line == std::string_view("855")) CHECK(decision.downstream.contains("amr-06"));
    }
    // В 1245 уже выдана base №5. №7 не может вытеснить её из n006.
    for (const auto line : {"865","909","1036","1057","1245"}) {
        const auto decision = compare(line);
        CHECK(decision.selected == Pick::Recheck);
        for (const auto& v : decision.options) CHECK_FALSE(v.cost);
    }
    // Если пропустить одно решение и дождаться освобождения n054,
    // можно сравнить обе очереди. Никакого совместного подъезда здесь нет.
    const auto delayed = compare("855", true);
    REQUIRE(delayed.options[0].cost);
    REQUIRE(delayed.options[1].cost);
    CHECK(delayed.options[0].edges[0] == 3);
    CHECK(delayed.options[1].edges[1] == 4);
    CHECK_FALSE(delayed.options[2].cost);
    CHECK(delayed.downstream.contains("amr-06"));
    CHECK(delayed.selected == Pick::Original);
    // Только путь пары до n054 и n067 с действующим запасом passage_margin.
    // Это не время всего заезда. Время следующей выдачи для №6 здесь неизвестно.
    CHECK(delayed.options[0].cost->finish == 32'997);
    CHECK(delayed.options[0].cost->wait == 13'457);
    CHECK(delayed.options[1].cost->finish == 30'529);
    CHECK(delayed.options[1].cost->wait == 20'072);
}

TEST_CASE("A new job can start at the completed visit before through traffic clears",
          "[on-site-start][decision-replay][work-point]") {
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto map = json::parse(std::ifstream(dir / "v10_fork_followers.json")).at("map");
    const auto graph = read_map(map);
    const auto speed = map.at("speed").get<double>();
    routing::Router router(graph, speed);
    GrantWindow window(graph, speed);
    const auto node = [&](const std::string& id) { return graph.node_index.at(id); };
    const auto frames = json::parse(std::ifstream(dir / "v10_on_site.json"));
    REQUIRE(frames.size() == 9);
    const std::string us = "amr-02";
    const auto start = node("n058");
    const auto direct = router.route(start, graph.arrival_nodes(node("n068")));
    REQUIRE(direct);
    // Воспроизводим решение после закрытия №2. Для AMR 02 берём его
    // конечный State вместо служебной поездки. Остальные роботы из кадра.
    for (const auto& f : frames) {
        CAPTURE(f.at("run"), f.at("line"), f.at("dt"));
        const auto fleet = f.at("fleet").get<std::vector<TrafficOccupant>>();
        auto bases = f.at("held").get<std::vector<ProtectedRoute>>();
        std::map<std::string, ProtectedRoute> others;
        std::vector<ParkingContinuation> exits;
        std::vector<TransitPassage> passages;
        TrafficPassages claims;
        for (const auto& r : bases) {
            others.emplace(r.robot, r);
            for (auto v : std::span(r.nodes).subspan(r.reached))
                claims.add(graph.map_id, graph.nodes[v].id, r.robot, TrafficPassages::Part::Retained);
            for (auto e : std::span(r.edges).subspan(r.reached)) passages.push_back({r.robot, e});
            auto prev = r.nodes.back();
            for (const auto& target : f.at("claims").at(r.robot)) {
                const auto v = node(target.get<std::string>());
                claims.add(graph.map_id, graph.nodes[v].id, r.robot, TrafficPassages::Part::UnreleasedTail);
                const auto edge = std::ranges::find_if(graph.edges, [&](const auto& e) {
                    return e.from == prev && e.to == v;
                });
                REQUIRE(edge != graph.edges.end());
                passages.push_back({r.robot, static_cast<std::uint32_t>(edge - graph.edges.begin())});
                prev = v;
            }
            if (prev != r.nodes.back()) exits.push_back({r.nodes.back(), prev, false, r.robot});
        }
        const auto allowed = [&](auto v) { return claims.can_wait(graph.map_id, graph.nodes[v].id, us); };
        const auto goals = f.at("goals").get<std::vector<std::string>>();
        std::vector<std::uint32_t> stops;
        for (const auto& v : goals) stops.push_back(node(v));
        const work_point::DepartureTraffic scene{fleet, others, stops, exits};
        Mission job{.id="next", .map_id=graph.map_id, .steps={{"n058"},{"n068"}}, .created_at_ms=10};
        const work_point::Visit last{graph.map_id, "n058", 20};
        std::vector<Mission*> active{&job};
        REQUIRE(work_point::already_served(job, 0, &last, active));
        const auto& state = f.at("six");
        const auto before = state.at("at") == "n050";
        const work_point::OnSiteWait wait{active, passages, [&](const auto& peer) {
            REQUIRE(peer.robot == "amr-06");
            REQUIRE(graph.nodes.at(peer.nodes.at(peer.reached)).id == state.at("at").get<std::string>());
            REQUIRE(state.at("driving").get<bool>());
            return DetourObservation{.fresh=state.at("age").get<Time>() <= DetourTiming::state_interval,
                .moving_order=DetourOrder{graph.version, state.at("revision").get<std::uint32_t>()},
                .confirmed_exit_edges=state.at("confirmed").get<std::size_t>()};
        }};
        const auto plan = [&](const work_point::OnSiteWait* policy) {
            return work_point::follow_up_route(job, graph, router, window, start, us, scene, allowed, policy);
        };
        const auto saved = others;
        CHECK(plan(nullptr).has_value() == !before);
        if (before) {
            const work_point::NearbyExit nearby{passages};
            auto old = work_point::departure_with_traffic(graph, router, window, start, us, scene, {}, &nearby);
            REQUIRE(old);
            CHECK(old->nodes == std::vector{start, node("n070"), node("n069")});
        }
        const auto next = plan(&wait);
        REQUIRE(next);
        CHECK(next->nodes == direct->nodes);
        CHECK(next->edges == direct->edges);
        const AssignmentTraffic snapshot(graph, fleet, others);
        const auto approach = snapshot.assess(router, us, start, graph.arrival_nodes(start), true);
        REQUIRE(approach);
        CHECK(approach->clear);
        CHECK(approach->seconds == 0.0);
        // Повторная проверка перед отправкой, когда номер робота уже известен.
        job.state = "ASSIGNED";
        job.robot_id = us;
        std::erase(stops, start);
        const auto rechecked = work_point::follow_up_route(job, graph, router, window, start, us,
            {fleet, others, stops, exits}, allowed, &wait);
        REQUIRE(rechecked);
        CHECK(rechecked->edges == direct->edges);
        REQUIRE(others == saved);
        CHECK(fleet == f.at("fleet").get<std::vector<TrafficOccupant>>());

        // На живом снимке до State выезд через n008 всё ещё запрещён.
        ProtectedRoute path{us, "next/0/s1", graph.map_id, graph.version, next->nodes, next->edges};
        bases.push_back({us, path.key, graph.map_id, graph.version, {start}, {}});
        const auto gate = FixedRouteGate{}.plan_extension(graph, fleet, bases, path, allowed, nullptr,
            nullptr, false, &window, true);
        if (before) {
            CHECK(gate.blocking_robot == "amr-06");
            CHECK(gate.free_nodes == 2);
            CHECK(gate.released_nodes <= 2);
        } else {
            CHECK(state.at("at") == "n040");
            CHECK(gate.free_nodes >= 4);
        }
    }
}

TEST_CASE("B10 and B11 compare the first available group and the later start at n066",
          "[group-finish][decision-replay]") {
    using namespace assignment;
    using namespace std::chrono;
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto map = json::parse(std::ifstream(dir / "v10_fork_followers.json")).at("map");
    const auto graph = read_map(map);
    routing::Router router(graph, map.at("speed").get<double>());
    const auto frames = json::parse(std::ifstream(dir / "v10_group_finish.json"));
    REQUIRE(frames.size() == 2);
    for (const auto& frame : frames) {
        CAPTURE(frame.at("run"), frame.at("line5"), frame.at("line11"));
        const auto created = frame.at("arrival").get<std::vector<std::int64_t>>();
        const auto assigned = frame.at("assigned").get<std::vector<std::int64_t>>();
        const auto recorded = frame.at("robots").get<std::vector<std::string>>();
        REQUIRE(assigned.at(1) < created.at(4));
        REQUIRE(assigned.at(4) < created.at(10));
        auto make = [&](std::size_t i) {
            Mission m{.id = std::to_string(i + 1), .map_id = graph.map_id, .created_at_ms = created.at(i)};
            for (const auto& step : frame.at("targets").at(i)) m.steps.push_back({step.get<std::string>()});
            return m;
        };
        // Реконструкция альтернативы: №1 уже отправлена. №2–6 ещё можно
        // распределить. Разрешение №1 берём из order, старты — из начального State.
        const auto fleet = frame.at("ready").get<std::vector<TrafficOccupant>>();
        const auto base = frame.at("firstBase").get<ProtectedRoute>();
        REQUIRE(base.robot == recorded[0]);
        AssignmentTraffic snapshot(graph, fleet, {{base.robot, base}});
        std::vector<Start> starts;
        for (const auto& o : fleet) {
            if (!o.has_mission && o.stationary)
                starts.push_back({o.robot, graph.node_index.at(o.node)});
        }
        std::ranges::sort(starts, {}, &Start::robot);
        REQUIRE(starts.size() == 5);
        std::array jobs{make(1), make(2), make(3), make(4), make(5)};
        std::vector<Mission*> queue;
        StartBatches batches;
        const auto t = ReadyPairClock::time_point{};
        batches.started(make(0), t + milliseconds(assigned[0]), assigned[0]);
        for (auto& m : jobs) {
            queue.push_back(&m);
            REQUIRE(can_group(graph, queue, starts, ReadyTurns{}));
            const auto deadline = batches.until(*queue.front(), t + milliseconds(m.created_at_ms),
                                                queue.size(), starts.size());
            CHECK(deadline.has_value() == (queue.size() < starts.size()));
        }
        const auto approach = [&](std::size_t r, std::size_t j) {
            const auto v = graph.node_index.at(jobs.at(j).steps.front().node_id);
            const auto& start = starts.at(r);
            return snapshot.assess(router, start.robot, start.node, graph.arrival_nodes(v), false);
        };
        const auto allow = [](const Mission&, const Start&) { return true; };
        REQUIRE_FALSE(plan_group(graph, router, snapshot, queue, starts,
            [](const Mission& m, const Start&) { return m.id != "5"; }));
        const auto other = plan_group(graph, router, snapshot, queue, starts,
            [](const Mission& m, const Start& s) { return m.id != "5" || s.robot != "amr-02"; });
        REQUIRE(other);
        CHECK(starts.at(other->jobs.robot[3]).robot != "amr-02");
        const auto plan = plan_group(graph, router, snapshot, queue, starts, allow);
        REQUIRE(plan);
        const std::array expected{"amr-06", "amr-04", "amr-01", "amr-02", "amr-05"};
        double old_distance = 0, old_finish = 0;
        for (std::size_t j = 0; j < jobs.size(); ++j) {
            auto pos = std::ranges::find(starts, recorded.at(j + 1), &Start::robot);
            REQUIRE(pos != starts.end());
            const auto a = approach(pos - starts.begin(), j);
            REQUIRE(a);
            REQUIRE(a->clear);
            const auto leg = router.route(a->route.nodes.back(),
                graph.arrival_nodes(graph.node_index.at(jobs[j].steps.back().node_id)));
            REQUIRE(leg);
            old_distance += cost(graph, a->route).metres;
            old_finish = std::max(old_finish, a->route.seconds + leg->seconds);
        }
        CHECK(std::abs(old_finish - 97.319) < .001);
        CHECK(std::abs(old_distance - 143.641) < .001);
        CHECK(std::abs(plan->seconds - 74.009) < .001);
        CHECK(std::abs(plan->jobs.metres - 68.627) < .001);
        for (std::size_t j = 0; j < jobs.size(); ++j) {
            const auto r = plan->jobs.robot[j];
            REQUIRE(starts.at(r).robot == expected[j]);
            const auto a = approach(r, j);
            REQUIRE(a);
            REQUIRE(a->clear);
            if (j == 3) CHECK(std::abs(cost(graph, a->route).metres - 9.920) < .001);
            snapshot.note_intent(starts[r].robot, a->route, 1);
        }

        // Это уже фактическая очередь обоих заездов, без переноса прогноза
        // в будущее. №11 можно назначить только после закрытия №5.
        REQUIRE(frame.at("completed5").get<std::int64_t>() < assigned[10]);
        REQUIRE(recorded[4] == recorded[10]);
        const auto late = frame.at("idle").get<std::vector<TrafficOccupant>>();
        std::map<std::string, ProtectedRoute> others;
        for (const auto& peer : frame.at("others").get<std::vector<ProtectedRoute>>())
            others.emplace(peer.robot, peer);
        AssignmentTraffic final_snapshot(graph, late, others);
        std::vector<Start> idle;
        for (const auto& o : late)
            if (o.stationary && !o.has_mission) idle.push_back({o.robot, graph.node_index.at(o.node)});
        REQUIRE(idle.size() == 1);
        CHECK(idle[0].robot == "amr-05");
        const auto last = make(10);
        const auto at = graph.node_index.at(last.steps.front().node_id);
        REQUIRE(idle.front().node == at);
        CHECK(graph.nodes[at].id == "n066");
        const auto local = final_snapshot.assess(router, idle.front().robot, at, graph.arrival_nodes(at), false);
        REQUIRE(local);
        CHECK(local->clear);
        CHECK(local->route.edges.empty());
        CHECK_FALSE(batches.until(last, t + milliseconds(assigned[10]), 1, 1));
    }
}

TEST_CASE("B12 and B13 keep the n067 job queued until the confirmed local finish",
          "[arrival-wait][decision-replay]") {
    using namespace assignment;
    using namespace std::chrono;
    namespace v = fms::v1;
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto map = json::parse(std::ifstream(dir / "v10_fork_followers.json")).at("map");
    const auto graph = read_map(map);
    const auto speed = map.at("speed").get<double>();
    routing::Router router(graph, speed);
    GrantWindow window(graph, speed);
    const auto frames = json::parse(std::ifstream(dir / "v10_arrival_assignment.json"));
    REQUIRE(frames.size() == 2);
    const auto node = [&](const std::string& id) { return graph.node_index.at(id); };
    const auto point = [&](std::int64_t ms) { return ArrivalWait::Time{} + milliseconds(ms); };
    for (const auto& f : frames) {
        CAPTURE(f.at("run"), f.at("assignLine"), f.at("frame"), f.at("exitFrame"));
        const auto batch = f.at("batch").get<std::string>();
        const auto local = f.at("local").get<std::string>();
        const auto remote = f.at("remote").get<std::string>();
        const auto choice = f.at("choice").get<std::int64_t>();
        const auto finish = f.at("finished").get<std::int64_t>();
        Mission trip{.id=batch+"-3", .map_id=graph.map_id, .robot_id=local,
                     .state="RUNNING", .current_step=1};
        Mission job{.id=batch+"-9", .map_id=graph.map_id};
        for (const auto& t : f.at("prior")) trip.steps.push_back({t.get<std::string>()});
        for (const auto& t : f.at("targets")) job.steps.push_back({t.get<std::string>()});
        const auto goal = node(job.steps.at(0).node_id);
        REQUIRE(graph.nodes.at(goal).id == "n067");

        // Ближайший снимок после назначения. Убираем только выданный старт №9.
        // Остальные резервы берём из control, подтверждения — из MQTT.
        const auto fleet = f.at("fleet").get<std::vector<TrafficOccupant>>();
        std::map<std::string, ProtectedRoute> held;
        for (const auto& b : f.at("held").get<std::vector<ProtectedRoute>>()) held.emplace(b.robot, b);
        const auto saved = held;
        const auto start = std::ranges::find(fleet, remote, &TrafficOccupant::robot);
        REQUIRE(start != fleet.end());
        REQUIRE(start->stationary);
        REQUIRE_FALSE(start->has_mission);
        const AssignmentTraffic snapshot(graph, fleet, held);
        const auto path = snapshot.assess(router, remote, node(start->node), graph.arrival_nodes(goal));
        REQUIRE(path);
        REQUIRE_FALSE(path->clear);
        CHECK_FALSE(path->seconds);
        const double drive = path->route.seconds;
        CHECK(std::abs(drive - 33.223) < 0.001);
        CHECK(std::abs(cost(graph, path->route).metres - 33.223) < 0.001);
        auto base = held.at(local);
        REQUIRE(base.key == trip.id + "/0/s1");
        REQUIRE(base.nodes.back() == goal);
        const auto revision = f.at("revision").get<unsigned>();
        v::RobotStatus s;
        s.set_robot_id(local);
        s.set_mission_id(trip.id);
        s.set_connection(v::CONNECTION_STATE_ONLINE);
        s.set_operating_mode(v::OPERATING_MODE_AUTOMATIC);
        s.mutable_safety()->set_emergency_stop(v::EMERGENCY_STOP_NONE);
        s.mutable_pose()->set_map_id(graph.map_id);
        s.set_localized(true);
        s.mutable_observed_order()->set_order_id(trip.id + "-s1");
        s.mutable_observed_order()->set_update_id(revision);
        v::MoveProgress p;
        p.set_total_nodes(base.nodes.size());
        p.set_released_nodes(base.nodes.size());
        p.set_revision(revision);
        p.set_confirmed_revision(revision);
        std::optional<ArrivalWait> wait;
        REQUIRE(f.at("events").size() == 5);
        for (const auto& e : f.at("events")) {
            CAPTURE(e.at("line"), e.at("node"));
            const auto ms = e.at("ms").get<std::int64_t>();
            const auto now = point(std::max(choice, ms));
            const auto seq = e.at("seq").get<unsigned>();
            if (!wait) REQUIRE(base.reached * 2 == seq);
            base.reached = seq / 2;
            s.set_last_node_id(e.at("node").get<std::string>());
            s.mutable_observed_order()->set_node_sequence(seq);
            s.set_driving(e.at("driving").get<bool>());
            s.mutable_observed_order()->set_idle(base.reached == base.edges.size());
            p.set_last_node_index(base.reached);
            p.set_last_node_id(s.last_node_id());
            const bool moving = finishing_move(trip, graph, base, p, s, std::max<std::int64_t>(0, choice - ms));
            REQUIRE(moving == s.driving());
            if (!wait) {
                REQUIRE(moving);
                const double eta = remaining_seconds(base, router);
                CHECK(std::abs(eta - 11.732) < 0.001);
                wait = ArrivalWait::begin(graph, router, job, {local, goal, eta}, s, drive, now);
                REQUIRE(wait);
            }
            const auto review = wait->review(graph, s, moving, drive, now);
            REQUIRE(review);
            CHECK(wait->deadline == point(choice + 14'733));
            CHECK(*review <= wait->deadline);
            CHECK(*review > point(finish));
            CHECK(job.state == "QUEUED");
            CHECK(job.robot_id.empty());
            CHECK(held == saved);
        }
        REQUIRE(s.observed_order().idle());
        CHECK(finish - choice == (f.at("run") == "B12" ? 8'781 : 8'683));

        // Альтернативный снимок после IDLE и закрытия №3. AMR 01 остался
        // на старте, AMR 04 ещё не отправлен на служебный переезд.
        const auto after = f.at("atGoal").get<std::vector<TrafficOccupant>>();
        std::map<std::string, ProtectedRoute> others;
        std::vector<ParkingContinuation> exits;
        TrafficPassages claims;
        for (const auto& b : f.at("other").get<std::vector<ProtectedRoute>>()) {
            others.emplace(b.robot, b);
            for (auto v : std::span(b.nodes).subspan(b.reached))
                claims.add(graph.map_id, graph.nodes.at(v).id, b.robot, TrafficPassages::Part::Retained);
            const auto& tail = f.at("tails").at(b.robot);
            for (const auto& t : tail)
                claims.add(graph.map_id, t.get<std::string>(), b.robot, TrafficPassages::Part::UnreleasedTail);
            if (!tail.empty()) exits.push_back({b.nodes.back(), node(tail.back().get<std::string>()), false, b.robot});
        }
        std::vector<std::uint32_t> goals;
        for (const auto& t : f.at("goals")) goals.push_back(node(t.get<std::string>()));
        const auto route = work_point::follow_up_route(job, graph, router, window, goal, local,
            {after, others, goals, exits},
            [&](auto v) { return claims.can_wait(graph.map_id, graph.nodes[v].id, local); });
        REQUIRE(route);
        REQUIRE(route->nodes.size() >= 3);
        CHECK(route->nodes[1] == node("n053"));
        CHECK(route->nodes[2] == node("n079"));
        const AssignmentTraffic available(graph, after, others);
        const auto here = available.assess(router, local, goal, graph.arrival_nodes(goal));
        REQUIRE(here);
        CHECK(here->clear);
        CHECK(here->seconds == 0.0);
        CHECK(here->route.edges.empty());
    }
}

TEST_CASE("B12-B14 compare all four confirmed exits after n007 clears",
          "[opposing-order][group-passage][decision-replay]") {
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto map = json::parse(std::ifstream(dir / "v10_fork_followers.json")).at("map");
    const auto graph = read_map(map);
    const auto speed = map.at("speed").get<double>();
    const GrantWindow window(graph, speed);
    routing::Router router(graph, speed);
    const auto frames = json::parse(std::ifstream(dir / "v10_opposing_order.json"));
    REQUIRE(frames.size() == 3);
    const auto run = GENERATE(0, 1, 2);
    const auto& f = frames.at(run);
    const auto& group = f.at("group");
    CAPTURE(f.at("run"), group.at(1).at("line"));
    const auto fleet = f.at("occupants").get<std::vector<TrafficOccupant>>();
    const auto held = f.at("held").get<std::vector<ProtectedRoute>>();
    constexpr std::size_t one = 0, two = 1, three = 2, six = 3;
    constexpr std::array ids{1, 2, 3, 6};
    std::array<ProtectedRoute, 4> paths;
    std::array<StoppedPassage, 4> stops{};
    std::array<PassageTiming, 4> bids{};
    TrafficPassages claims;
    using Part = TrafficPassages::Part;
    std::map<std::string, ProtectedRoute> bases;
    std::map<std::string, std::uint32_t> goals;
    for (const auto& b : held) {
        bases.emplace(b.robot, b);
        for (auto v : std::span(b.nodes).subspan(b.reached))
            claims.add(b.map, graph.nodes.at(v).id, b.robot, Part::Retained);
    }
    for (const auto& row : f.at("other")) {
        const auto& id = row.at("robot").get_ref<const std::string&>();
        for (const auto& v : row.at("tail"))
            claims.add(graph.map_id, v.get_ref<const std::string&>(), id, Part::UnreleasedTail);
        goals[id] = graph.node_index.at(row.at("tail").back().get<std::string>());
    }
    for (std::size_t i = 0; i < paths.size(); ++i) {
        const auto& row = group.at(i);
        const auto& state = row.at("state");
        auto& r = paths[i];
        row.at("route").get_to(r);
        const auto& b = bases.at(r.robot);
        REQUIRE(row.at("mission") == ids[i]);
        REQUIRE(row.at("recorded").at("first") == (i == two));
        REQUIRE(b.edges.size() == r.reached);
        REQUIRE(b.reached == r.reached);
        const auto robot = std::ranges::find(fleet, r.robot, &TrafficOccupant::robot);
        REQUIRE(robot != fleet.end());
        REQUIRE(robot->pose);
        REQUIRE(state.at("order") == robot->pose->order);
        REQUIRE(state.at("sequence") == 2 * r.reached);
        REQUIRE(state.at("age_ms").get<Time>() < DetourTiming::state_interval);
        REQUIRE(state.at("driving") == false);
        REQUIRE(state.at("request") == true);
        goals[r.robot] = r.nodes.back();
        const auto tail = std::span(r.nodes).subspan(r.reached);
        for (auto v : tail.subspan(1))
            claims.add(r.map, graph.nodes.at(v).id, r.robot, Part::UnreleasedTail);
        const auto count = std::min(tail.size() - 1, GrantWindow::intersection_lookahead);
        const GrantRank rank{row.at("rank").get<unsigned>(), row.at("wait_ms").get<unsigned>()};
        stops[i] = {tail.first(count + 1), rank, {}, true, false,
                    std::span(r.edges).subspan(r.reached, count), count, count + 1 == tail.size(), r.robot};
    }
    const auto prefix = [&](std::size_t i, std::size_t end) {
        auto r = paths[i];
        r.edges.resize(r.reached + end);
        r.nodes.resize(r.edges.size() + 1);
        return r;
    };
    const auto safe = [&](std::size_t i, std::size_t end) {
        const auto r = prefix(i, end);
        const auto node = r.nodes.back();
        if (r.nodes.size() != paths[i].nodes.size() &&
            !claims.can_wait(r.map, graph.nodes[node].id, r.robot)) return false;
        std::vector<ParkingContinuation> exits;
        for (const auto& [id, b] : bases)
            if (id != r.robot) exits.push_back({b.nodes.back(), goals.at(id)});
        return !parking_blocks_exit(router, node, {}, exits) &&
               !joint_base_issue(graph, router, fleet, bases, std::span(&r, 1), {});
    };
    const DepartureGeometry scene{graph, fleet};
    auto checked = stops;
    constexpr std::array<std::size_t, 4> limits{10, 10, 7, 7};
    for (std::size_t i = 0; i < paths.size(); ++i) {
        auto& a = stops[i];
        for (const auto& b : stops) if (a.robot != b.robot) {
            a.shared |= opposing_edges_for(a.nodes, b.nodes);
            const auto v = std::ranges::find_first_of(a.nodes, b.nodes);
            a.first_common = std::min(a.first_common, std::size_t(v - a.nodes.begin()));
        }
        REQUIRE(a.shared.to_ulong() == group.at(i).at("mask"));
        bids[i] = {window.remaining_time(a.edges.first(a.first_common), {0, 1}),
                   window.remaining_time(a.edges.subspan(a.first_common), {0, 1}), a.rank,
                   a.ends_step && safe(i, a.edges.size()),
                   PassageCredit{1, group.at(i).at("passed").get<std::size_t>()}};
        CHECK(bids[i].can_go_first == (i != three)); // №4 ещё держит n005.
        const auto exit = window.shared_exit(a.nodes, a.edges.size(), a.shared,
            [&](auto end) { return safe(i, end); });
        REQUIRE(exit == limits[i]);
        checked[i] = a;
        checked[i].edges = a.edges.first(exit);
        checked[i].nodes = a.nodes.first(exit + 1);
    }
    REQUIRE(graph.nodes.at(checked[three].nodes.back()).id == "n055");
    REQUIRE_FALSE(safe(three, 8));
    // Ранний конец base №2 оставил бы робота на встречном участке.
    for (std::size_t n = 1; n < limits[two]; ++n)
        CHECK_FALSE(window.shared_exit(stops[two].nodes, n, stops[two].shared, [](auto) { return true; }));

    // Для каждого первого робота сравниваем все перестановки остальных.
    const auto schedule = departure_schedule(window, scene, checked);
    REQUIRE(schedule);
    std::array<PassageScore, 4> best;
    best.fill({kForever, kForever});
    std::array order{one, two, three, six};
    do {
        best[order[0]] = std::min(best[order[0]], (*schedule)(order));
    } while (std::next_permutation(order.begin(), order.end()));
    CHECK(best[one]   == PassageScore{128'455, 189'232});
    CHECK(best[two]   == PassageScore{128'455, 215'900});
    CHECK(best[three] == PassageScore{131'864, 178'465});
    CHECK(best[six]   == PassageScore{131'864, 168'715});

    // В исходном журнале для всех трёх запусков первая №2.
    const auto recorded = plan_opposing_passage(window, bids, stops, safe);
    REQUIRE(recorded);
    CHECK(recorded->member == two);
    std::vector<std::size_t> selected;
    const auto first = plan_opposing_passage(window, bids, stops, safe, {}, scene, {}, &selected);
    REQUIRE(first);
    CHECK(first->member == one);
    CHECK(first->edges == limits[one]);
    CHECK(first->shared == stops[one].shared);
    CHECK(std::ranges::equal(std::span(first->checked_edges).first(4), limits));
    CHECK(selected == std::vector<std::size_t>{one, six, two, three});
    // На тех же четырёх проверенных выходах моделируем выдачу предыдущему
    // участнику. Очередь со старой первой №2 проигрывает по сумме ожиданий.
    const auto prior_leader = std::ranges::find_if(held, [](const auto& b) {
        return b.reached < b.edges.size();
    });
    REQUIRE(prior_leader != held.end());
    std::map<std::string, DepartureOrder> ledger;
    auto& saved = ledger[prior_leader->robot];
    saved.map = graph.map_id;
    saved.version = graph.version;
    saved.epoch = 9;
    saved.revision = 1;
    saved.checked_exits = true;
    saved.sequence.push_back({prior_leader->robot, prior_leader->key, 0, prior_leader->edges});
    for (auto i : selected)
        saved.sequence.push_back({paths[i].robot, paths[i].key, paths[i].reached,
                                  {checked[i].edges.begin(), checked[i].edges.end()}});
    REQUIRE(saved.issued(*prior_leader));
    const IssuedDepartures remembered{ledger, bases, 9};
    auto confirmed = *first;
    REQUIRE(remembered.retain(window, scene, stops, confirmed, selected, {}) == &saved);
    std::swap(saved.sequence[1], saved.sequence[3]);
    CHECK_FALSE(remembered.retain(window, scene, stops, confirmed, selected, {}));
    CHECK(confirmed.member == one);
    CHECK(window.junction_end(stops[one].nodes.first(1), stops[one].nodes, first->edges, true,
        [&](auto i) { return i == first->edges && safe(one, i); }, first->shared) == first->edges);

    // Проверяем независимость результата от порядка поступления заявок.
    do {
        std::array<StoppedPassage, 4> requests{};
        std::array<PassageTiming, 4> times{};
        for (auto i : order) {
            requests[i] = stops[order[i]];
            times[i] = bids[order[i]];
        }
        std::vector<std::size_t> plan;
        const auto choice = plan_opposing_passage(window, times, requests,
            [&](auto i, auto n) { return safe(order[i], n); }, {}, scene, {}, &plan);
        REQUIRE(choice);
        CHECK(order.at(choice->member) == one);
        for (auto& i : plan) i = order.at(i);
        CHECK(plan == selected);
    } while (std::next_permutation(order.begin(), order.end()));

    // До освобождения n007 прошлый State и действующая base №5 запрещают
    // выдачу всем четырём. После выдачи №1 её соседи тоже ждут State.
    auto occupied = held;
    auto people = fleet;
    const auto& prior = f.at("prior");
    const auto owner = prior.at("base").get<ProtectedRoute>();
    REQUIRE(graph.nodes.at(owner.nodes[owner.reached]).id == "n007");
    const auto old_base = std::ranges::find(occupied, owner.robot, &ProtectedRoute::robot);
    const auto old_state = std::ranges::find(people, owner.robot, &TrafficOccupant::robot);
    REQUIRE(old_base != occupied.end());
    REQUIRE(old_state != people.end());
    *old_base = owner;
    prior.at("robot").get_to(*old_state);
    auto blocked = bids;
    const auto before = [&](auto i, auto n) {
        return FixedRouteGate{}.check(graph, people, occupied, prefix(i, n)).granted;
    };
    for (std::size_t i = 0; i < paths.size(); ++i) {
        CHECK_FALSE(before(i, limits[i]));
        blocked[i].can_go_first = before(i, stops[i].edges.size());
    }
    CHECK_FALSE(plan_opposing_passage(window, blocked, stops, before, {},
        DepartureGeometry{graph, people}, {}, &selected));
    CHECK(selected.empty());
    const auto leader = prefix(one, limits[one]);
    auto issued = held;
    const auto proposed = std::ranges::find(issued, leader.robot, &ProtectedRoute::robot);
    REQUIRE(proposed != issued.end());
    *proposed = leader;
    for (auto i : {two, three, six})
        CHECK_FALSE(FixedRouteGate{}.check(graph, fleet, issued, prefix(i, limits[i])).granted);

    // №6 может начать движение, когда №1 освободит n006 и достигнет n044.
    people = fleet;
    const auto robot = std::ranges::find(people, leader.robot, &TrafficOccupant::robot);
    REQUIRE(robot != people.end());
    REQUIRE(robot->pose);
    const auto advance = [&](std::size_t point) {
        proposed->reached = leader.reached + point;
        const auto& node = graph.nodes.at(proposed->nodes.at(proposed->reached));
        robot->node = node.id;
        robot->pose->x = node.x;
        robot->pose->y = node.y;
        robot->pose->sequence = 2 * proposed->reached;
    };
    advance(6);
    REQUIRE(robot->node == "n006");
    CHECK_FALSE(FixedRouteGate{}.check(graph, people, issued, prefix(six, limits[six])).granted);
    advance(7);
    REQUIRE(robot->node == "n044");
    CHECK(FixedRouteGate{}.check(graph, people, issued, prefix(six, limits[six])).granted);
    CHECK_FALSE(FixedRouteGate{}.check(graph, people, issued, prefix(two, limits[two])).granted);
}

TEST_CASE("An issued leader keeps the next checked exit after partial release and pause",
          "[issued-departures][opposing-order][group-passage][decision-replay]") {
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto data = json::parse(std::ifstream(dir / "issued_departures.json"));
    const auto sample = GENERATE(0, 1, 2, 3, 4);
    const auto& f = data.at("cases").at(sample);
    const auto& map = data.at("maps").at(f.at("mapIndex").get<std::size_t>());
    const auto g = read_map(map);
    const GrantWindow window(g, map.at("speed").get<double>());
    CAPTURE(f.at("dir"), f.at("orderDelayMs"));
    if (sample == 1 || sample == 3) CHECK(f.at("pausedMs").get<int>() >= 5000);

    // Три снимка с одного заезда. До n044 у лидера сохраняется резерв n006.
    std::map<std::string, DepartureOrder> orders;
    std::map<std::string, ProtectedRoute> bases;
    constexpr auto epoch = 12U;
    for (int stage = 0; stage < 3; ++stage) {
        CAPTURE(stage);
        const auto& frame = stage == 0 ? f.at("initial") : f;
        auto fleet = frame.at("occupants").get<std::vector<TrafficOccupant>>();
        auto held = frame.at("held").get<std::vector<ProtectedRoute>>();
        if (stage == 1) {
            const auto prior = f.at("prior").at("base").get<ProtectedRoute>();
            const auto owner = std::ranges::find(held, prior.robot, &ProtectedRoute::robot);
            const auto robot = std::ranges::find(fleet, prior.robot, &TrafficOccupant::robot);
            REQUIRE(owner != held.end());
            REQUIRE(robot != fleet.end());
            *owner = prior;
            *robot = f.at("prior").at("robot").get<TrafficOccupant>();
            REQUIRE(robot->node == "n006");
        }
        bases.clear();
        for (const auto& b : held) bases.emplace(b.robot, b);
        const auto& members = frame.at("members");
        std::vector<ProtectedRoute> wanted;
        for (const auto& m : members) wanted.push_back(m.at("route").get<ProtectedRoute>());
        const auto check = [&](std::size_t i, std::size_t end) {
            auto path = wanted.at(i);
            path.edges.resize(path.reached + end);
            path.nodes.resize(path.edges.size() + 1);
            return FixedRouteGate{}.check(g, fleet, held, path);
        };
        std::vector<StoppedPassage> stops;
        std::vector<PassageTiming> bids;
        for (std::size_t i = 0; i < wanted.size(); ++i) {
            const auto& r = wanted[i];
            const auto nodes = std::span(r.nodes).subspan(r.reached);
            const auto edges = std::span(r.edges).subspan(r.reached);
            std::size_t common = edges.size();
            for (const auto& other : wanted) if (r.robot != other.robot) {
                const auto at = std::ranges::find_first_of(nodes, std::span(other.nodes).subspan(other.reached));
                common = std::min(common, static_cast<std::size_t>(at - nodes.begin()));
            }
            const auto& m = members.at(i);
            const auto& rank = m.at("rank");
            const GrantRank priority{rank.at(0), rank.at(1)};
            stops.push_back({nodes, priority, GrantWindow::PassageEdges(m.at("mask").get<unsigned>()),
                             true, false, edges, common, true, r.robot});
            bids.push_back({window.remaining_time(edges.first(common), {0, 1.0}),
                            window.remaining_time(edges.subspan(common), {0, 1.0}),
                            priority, check(i, edges.size()).granted, PassageCredit{1, rank.at(2)}});
        }
        const DepartureGeometry scene{g, fleet};
        const auto safe = [&](auto i, auto n) { return check(i, n).granted; };
        const auto eta = [&](std::size_t i) -> std::optional<Time> {
            const auto owner = bases.find(check(i, 1).blocking_robot);
            if (owner == bases.end()) return {};
            const auto& b = owner->second;
            const auto edges = std::span(b.edges).subspan(b.reached);
            return approach_after_clearance(window, scene, stops[i], b.robot,
                std::span(b.nodes).subspan(b.reached), edges, {0, 1.0, 0, edges.size()}, 0);
        };
        std::vector<std::size_t> selected;
        auto proposal = plan_opposing_passage(window, bids, stops, safe, {}, scene, eta, &selected);
        if (stage == 1) {
            CHECK_FALSE(proposal);
            CHECK_FALSE(safe(2, 1));
            continue;
        }
        REQUIRE(proposal);
        if (stage == 0) {
            REQUIRE(selected == std::vector<std::size_t>{0, 3, 1, 2});
            auto& order = orders[wanted[0].robot];
            order.map = g.map_id;
            order.epoch = epoch;
            order.version = g.version;
            order.revision = f.at("leaderRevision");
            order.checked_exits = selected.size() == stops.size() &&
                std::ranges::all_of(selected, [&](auto i) { return proposal->checked_edges[i] != 0; });
            REQUIRE(order.checked_exits);
            for (auto i : selected) {
                const auto& r = wanted[i];
                const auto count = proposal->checked_edges[i];
                REQUIRE(count > 0);
                const auto part = std::span(r.edges).subspan(r.reached, count);
                order.sequence.push_back({r.robot, r.key, r.reached, {part.begin(), part.end()}});
            }
            CHECK_FALSE(order.issued(bases.at(wanted[0].robot)));
            continue;
        }
        constexpr std::size_t two = 0, three = 1, six = 2;
        REQUIRE(orders.begin()->second.issued(bases.at(orders.begin()->first)));
        REQUIRE(g.nodes[bases.at(orders.begin()->first).nodes.at(7)].id == "n044");
        REQUIRE(check(two, 1).blocking_robot == orders.begin()->first);
        REQUIRE(eta(two));
        // Без выданного порядка воспроизводится смена очереди из журнала.
        REQUIRE(selected == std::vector<std::size_t>{three, six, two});
        REQUIRE(proposal->member == three);
        REQUIRE(proposal->checked_edges[six] == 7);
        const auto behind = [&](std::size_t i, std::string_view leader) {
            const auto first = check(i, 1);
            return !first.granted && first.blocking_robot == leader;
        };
        const IssuedDepartures issued{orders, bases, epoch};
        const auto fresh = *proposal;
        const auto* retained = issued.retain(window, scene, stops, *proposal, selected, behind);
        REQUIRE(retained == &orders.begin()->second);
        // Новая выдача должна идти только до безопасного выхода следующего робота.
        CHECK(proposal->member == six);
        CHECK(g.nodes.at(stops[proposal->member].nodes[proposal->edges]).id == "n059");
        CHECK(proposal->shared == stops[six].shared);
        CHECK(proposal->checked_edges == fresh.checked_edges);
        CHECK(safe(proposal->member, proposal->edges));
        CHECK_FALSE(safe(two, 1));
        REQUIRE(fresh.checked_edges[two] == 0);
        const auto following = retained->following();
        REQUIRE(following);
        REQUIRE(following->sequence.size() == 3);
        CHECK(following->sequence[0].key == wanted[six].key);
        CHECK(following->sequence[1].key == wanted[two].key);
        CHECK(following->sequence[2].key == wanted[three].key);
        CHECK_FALSE(following->following());
        CHECK(following->revision == 0);
        CHECK_FALSE(following->issued(bases.at(wanted[six].robot)));
        CHECK(following->issued(wanted[six]));
        CHECK(retained->sequence.size() == 4);

        // При повторном State потеря оценки времени не меняет подтверждённый выезд.
        std::vector<std::size_t> without_forecast;
        auto no_eta = plan_opposing_passage(window, bids, stops, safe, {}, scene, {}, &without_forecast);
        REQUIRE(no_eta);
        CHECK(issued.retain(window, scene, stops, *no_eta, without_forecast, behind) == retained);
        CHECK(no_eta->member == six);

        // Ставим ещё одного робота на выход №6. Проверяем реальный запрет
        // шлюза и новый выбор, пока старая очередь всё ещё есть в памяти.
        auto closed = fleet;
        closed.push_back({"parked", g.map_id, "n059", true, false, 0.55});
        const auto available = [&](std::size_t i, std::size_t end) {
            auto path = wanted.at(i);
            path.edges.resize(path.reached + end);
            path.nodes.resize(path.edges.size() + 1);
            return FixedRouteGate{}.check(g, closed, held, path).granted;
        };
        auto blocked = bids;
        for (std::size_t i = 0; i < stops.size(); ++i)
            blocked[i].can_go_first = available(i, stops[i].edges.size());
        REQUIRE_FALSE(blocked[six].can_go_first);
        const DepartureGeometry changed{g, closed};
        std::vector<std::size_t> alternative;
        auto allowed = plan_opposing_passage(window, blocked, stops, available, {}, changed, eta, &alternative);
        REQUIRE(allowed);
        CHECK_FALSE(issued.retain(window, changed, stops, *allowed, alternative, behind));
        CHECK(allowed->member == three);
        CHECK(available(three, allowed->edges));
        // Другой владелец, новый шаг, пауза следующего и рост приоритета
        // требуют нового расчёта. Отказ не меняет результат обычной проверки.
        const auto replan = [&](auto change) {
            auto saved = orders;
            auto current = bases;
            auto candidates = stops;
            auto decision = fresh;
            change(saved.begin()->second, current, candidates, decision);
            const IssuedDepartures copy{saved, current, epoch};
            CHECK_FALSE(copy.retain(window, scene, candidates, decision, selected, behind));
            CHECK(decision.member == three);
            CHECK(decision.edges == fresh.edges);
        };
        replan([](auto& o, auto&, auto&, auto&) { ++o.epoch; });
        replan([](auto& o, auto&, auto&, auto&) { ++o.version; });
        replan([](auto& o, auto&, auto&, auto&) { o.revision = 0; });
        replan([](auto& o, auto&, auto&, auto&) { o.checked_exits = false; });
        replan([](auto& o, auto&, auto&, auto&) { o.sequence[1].key += "-retry"; });
        replan([](auto& o, auto&, auto&, auto&) { ++o.sequence[1].anchor; });
        replan([](auto& o, auto&, auto&, auto&) { ++o.sequence[2].edges.front(); });
        replan([](auto& o, auto& b, auto&, auto&) { b.erase(o.sequence.front().robot); });
        replan([](auto& o, auto& b, auto&, auto&) {
            auto& owner = b.at(o.sequence.front().robot);
            owner.reached = owner.edges.size();
        });
        replan([](auto&, auto&, auto& c, auto&) { c[six].ready = false; });
        replan([](auto&, auto&, auto& c, auto&) { c[three].robot = "additional-peer"; });
        replan([](auto&, auto&, auto& c, auto&) { ++c[three].rank.score; });
        replan([](auto&, auto&, auto&, auto& p) { p.checked_edges[six] = 0; });
        replan([](auto&, auto&, auto&, auto& p) { --p.checked_edges[six]; });
        auto other = fresh;
        CHECK_FALSE(issued.retain(window, scene, stops, other, selected, [](auto, auto) { return false; }));
        CHECK(other.member == three);

        // Порядок обхода контейнера с роботами не меняет решение.
        std::swap(stops[three], stops[six]);
        std::swap(other.checked_edges[three], other.checked_edges[six]);
        other.member = six;
        const std::array permuted{six, three, two};
        REQUIRE(issued.retain(window, scene, stops, other, permuted, behind) == retained);
        CHECK(stops[other.member].robot == wanted[six].robot);
    }
}
