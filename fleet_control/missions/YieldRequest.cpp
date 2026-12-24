#include "missions/YieldRequest.hpp"

#include <format>
#include <random>
#include <utility>

namespace yielding {

Mission make_mission(Request request, std::int64_t now_ms) {
    // Только исполнитель создаёт документ для очереди и журнала команд.
    std::random_device nonce;
    Mission move;
    move.id = std::format("fms-yield-{:08x}{:08x}", nonce(), nonce());
    move.name = request.transit ? "Clear transit route for " + request.transit->waiting_mission
                                : "Clear work point " + request.from;
    move.map_id = std::move(request.map);
    move.priority = request.priority;
    move.requested_robot_id = std::move(request.robot);
    move.yield_from = std::move(request.from);
    move.steps.push_back({std::move(request.to)});
    move.step_states.resize(1);
    move.updated_at_ms = move.created_at_ms = now_ms;
    move.transit_yield = std::move(request.transit);
    return move;
}

} // namespace yielding
