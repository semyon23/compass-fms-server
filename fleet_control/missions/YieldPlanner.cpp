#include "missions/YieldPlanner.hpp"
#include "missions/WorkPoint.hpp"

#include <algorithm>

namespace yielding {

QueuedAction review_queued(const Mission& move, std::optional<Position> idle, bool stale_transit) {
    if (move.yield_from.empty()) return QueuedAction::Keep;
    if (stale_transit) return QueuedAction::TransitExpired;
    // Отсутствие свежей позиции не подтверждает, что робот уехал.
    if (idle && (idle->map != move.map_id || idle->node != move.yield_from))
        return QueuedAction::OriginCleared;
    return QueuedAction::Keep;
}

bool Boundary::matches(const TransitYieldContext& yield) const {
    return yield.waiting_mission == waiting.id && yield.base == base.key && yield.revision == revision;
}

bool YieldPlanner::requested(const std::string& robot) const {
    return wait_ && std::ranges::contains(wait_->requested, robot);
}

void YieldPlanner::remember(const TransitYieldContext& yield, const std::string& robot) {
    if (!wait_) wait_ = Wait{yield, {}, {}};
    // После перезапуска несколько завершённых переездов могут относиться к одной границе.
    wait_->context.until_ms = std::min(wait_->context.until_ms, yield.until_ms);
    if (!requested(robot)) wait_->requested.push_back(robot);
}

YieldPlanner::Next YieldPlanner::review(const Boundary& at,
    std::span<const traffic::TrafficOccupant> occupants, std::span<const Mission* const> active,
    const Observations& read, bool creating, bool searched) {
    if (!at.waiting.yield_from.empty()) return Next::CheckRoute;
    if (wait_ && !at.matches(wait_->context)) wait_.reset();
    if (!wait_) {
        for (const auto& peer : occupants) {
            const auto* visit = read.last_visit(peer.robot);
            if (visit && visit->map == at.base.map && visit->transit_yield && at.matches(*visit->transit_yield))
                remember(*visit->transit_yield, peer.robot);
        }
    }

    bool other_move = false;
    for (const auto* move : active) {
        const auto& yield = move->transit_yield;
        if (!yield || move->map_id != at.base.map) continue;
        const bool live = yield->until_ms > at.now_ms && move->state != "CANCELING";
        if (!at.matches(*yield)) {
            other_move |= live;
            continue;
        }
        remember(*yield, move->requested_robot_id);
        if (!live) continue;
        wait_->move = move->id;
        // Подтверждение base возвращает решение шлюзу. Резерв пока сохраняется.
        return read.confirmed(*move) ? Next::CheckRoute : Next::AwaitBase;
    }

    if (wait_ && wait_->context.until_ms <= at.now_ms) return Next::CheckRoute;
    if (wait_ && creating && read.creating(wait_->move)) return Next::AwaitBase;
    if (searched || creating || other_move ||
        (wait_ && wait_->requested.size() >= traffic::TransitYield::max_movers)) return Next::CheckRoute;
    return Next::FindExit;
}

double YieldPlanner::budget_seconds(const traffic::GateResult& allowed, double direct_seconds,
                                     std::int64_t now_ms) const {
    auto budget = traffic::TransitYield::max_wait_seconds;
    if (allowed.detour) budget = std::min(budget, allowed.detour->seconds - direct_seconds);
    if (wait_) budget = std::min(budget, static_cast<double>(wait_->context.until_ms - now_ms) / 1000);
    return budget;
}

std::optional<Request> YieldPlanner::propose(const Boundary& at, const Graph& graph,
                                              const traffic::TransitYield& plan) const {
    const auto count = wait_ ? wait_->requested.size() : 0;
    if (plan.moves.empty() || count + plan.moves.size() > traffic::TransitYield::max_movers) return {};
    if (wait_ && (!at.matches(wait_->context) || wait_->context.until_ms <= at.now_ms)) return {};
    const auto& first = plan.moves.front();
    if (requested(first.robot) || first.route.nodes.size() < 2) return {};
    // Отправляем только первый переезд. Для следующего потребуется новый снимок.
    const auto until = wait_ ? wait_->context.until_ms :
        at.now_ms + static_cast<std::int64_t>(traffic::TransitYield::max_wait_seconds * 1000);
    return Request{graph.map_id, at.waiting.priority, first.robot, graph.nodes[first.route.nodes.front()].id,
                   graph.nodes[first.route.nodes.back()].id,
                   TransitYieldContext{at.waiting.id, at.base.key, at.revision, until}};
}

void YieldPlanner::started(const Mission& move) {
    remember(move.transit_yield.value(), move.requested_robot_id);
    wait_->move = move.id;
}

} // namespace yielding
