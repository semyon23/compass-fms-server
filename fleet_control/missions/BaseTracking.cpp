#include "missions/BaseManager.hpp"
#include "missions/ExecutionRecovery.hpp"

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace traffic {
namespace {

void check_step(const BaseStep& step) {
    const auto& p = step.progress;
    if (step.nodes.empty() || step.edges.size() != step.nodes.size() - 1 ||
        p.total_nodes() != step.nodes.size() || !p.released_nodes() || p.released_nodes() > step.nodes.size() ||
        p.last_node_index() >= p.released_nodes() || p.last_node_id() != step.nodes[p.last_node_index()])
        throw std::runtime_error("invalid indexed traffic progress");
}

void read_path(const Graph& graph, const BaseStep& step, std::size_t released, ProtectedRoute& next) {
    if (released > step.nodes.size()) throw std::runtime_error("protected base exceeds route");
    next.terminal_parking = released == step.nodes.size() && step.last_move;
    next.nodes.reserve(released);
    next.edges.reserve(released - 1);
    for (std::size_t i = 0; i < released; ++i) {
        const auto node = graph.find_node(step.nodes[i]);
        if (!node) throw std::runtime_error("traffic node missing from map");
        next.nodes.push_back(*node);
        if (!i) continue;
        const auto edge = std::ranges::find(graph.edges, step.edges[i - 1], &GraphEdge::id);
        if (edge == graph.edges.end() || edge->from != next.nodes[i - 1] || edge->to != *node)
            throw std::runtime_error("traffic edge mismatch");
        next.edges.push_back(static_cast<std::uint32_t>(edge - graph.edges.begin()));
    }
}

bool awaiting_detour(const ExtensionCommand* pending, const BaseStep& step) {
    if (!pending) return false;
    const auto& request = pending->request();
    return request.has_replace_tail() && request.move_node_id() == "s" + std::to_string(step.step) &&
           step.progress.revision() < request.revision();
}

} // namespace

void BaseManager::track(const Graph& graph, const BaseStep& step, History completed) {
    check_step(step);
    const auto key = step.mission + "/" + std::to_string(step.attempt) + "/s" + std::to_string(step.step);
    ProtectedRoute next{step.robot, key, graph.map_id, graph.version, {}, {}, step.progress.last_node_index()};
    // Сохраняем подход до подтверждённой остановки в конце миссии.
    if (step.last_step && step.nodes.size() > 1 && next.reached + 1 == step.nodes.size()) --next.reached;

    const auto held = routes_.find(step.robot);
    const auto* old = held == routes_.end() ? nullptr : &held->second;
    if (old && old->key != key) {
        // При восстановлении журнал может подтвердить несколько завершённых шагов.
        // Старую base заменим лишь после полной проверки нового пути.
        const auto prior = std::ranges::find_if(completed, [&](const auto& g) { return g.base.key == old->key; });
        if (prior != completed.end()) {
            if (!prefix(*old, prior->base)) throw std::runtime_error("previous base differs from journal");
        } else if (old->map != next.map || old->version != next.version || old->nodes.empty() ||
                   old->reached + 1 != old->nodes.size() || graph.find_node(step.nodes.front()) != old->nodes.back()) {
            throw std::runtime_error("previous base has not been cleared");
        }
        old = nullptr;
    }

    std::size_t released = step.progress.released_nodes();
    const bool replacing = old && awaiting_detour(pending(step.mission), step);
    if (old) {
        if (old->map != next.map || old->version != next.version)
            throw std::runtime_error("protected traffic map changed");
        if (!replacing) released = std::max(released, old->nodes.size());
        next.reached = std::max(next.reached, old->reached);
    }
    read_path(graph, step, released, next);
    if (replacing) {
        // Пока робот сообщает старую ревизию, сохраняем весь новый резерв.
        if (!prefix(next, *old)) throw std::runtime_error("protected prefix changed while waiting for detour");
        return;
    }
    if (old && !prefix(*old, next)) throw std::runtime_error("protected traffic prefix changed");
    routes_.insert_or_assign(step.robot, std::move(next));
}

void BaseManager::restore_missing(const ProtectedRoute& base) {
    // Даже при недоступном dispatch защита из локального журнала действует.
    routes_.try_emplace(base.robot, base);
}

bool BaseManager::restore_terminal(const ProtectedRoute& base, History steps, bool preceding_complete) {
    auto [it, added] = routes_.try_emplace(base.robot, base);
    if (added) return true;
    auto& held = it->second;
    if (held.key == base.key) {
        if (!prefix(held, base)) return false;
        auto next = base;
        next.reached = std::max(held.reached, base.reached);
        held = std::move(next);
        return true;
    }
    const auto prior = std::ranges::find_if(steps, [&](const auto& g) { return g.base.key == held.key; });
    if (prior == steps.end() || !prefix(held, prior->base)) return false;
    if (preceding_complete) held = base;
    return true;
}

} // namespace traffic
