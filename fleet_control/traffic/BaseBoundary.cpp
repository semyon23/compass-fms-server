#include "traffic/BaseBoundary.hpp"
#include <algorithm>

namespace traffic {

std::size_t BoundaryOrder::checked_edges(std::size_t issued_nodes, std::size_t proposed_edges,
                                         std::size_t free_nodes, bool detour) const {
    // У въезда ищем выход вплоть до первого занятого ресурса прямого пути.
    if (!at_entry || detour || free_nodes <= issued_nodes) return proposed_edges;
    return std::max(proposed_edges, free_nodes - issued_nodes);
}

bool BoundaryOrder::protected_exit() const {
    return group && group->first && group->shared.any();
}

bool BoundaryOrder::allows(std::size_t index, std::size_t total, std::size_t clear,
                           const BoundaryTest& opposing) const {
    if (index > clear || index > total) return false;
    if (group && index > group->edges) return false;
    // Для согласованного проезда нельзя заменить выезд остановкой внутри участка.
    if (group && group->first) return (at_entry && !protected_exit()) || index == group->edges;
    return GrantWindow::opposing_stop_allowed(index, total, clears_future && index == clear, opposing);
}

namespace {
using Kind = BaseBoundary::Kind;

// Объект живёт один расчёт. Отказ в одной точке не запрещает более раннюю остановку.
class BoundarySearch {
public:
    BoundarySearch(const GrantWindow& window, const BoundaryRequest& request, const BoundaryChecks& checks)
        : window_(window), route_(request), checks_(checks) {}

    BaseBoundary choose() {
        const auto& [nodes, edges, remaining] = route_.path;
        if (!checks_.can_wait || !checks_.parking || !checks_.opposing) return {};
        if (route_.issued.empty() || !route_.clear || route_.clear > edges.size() ||
            nodes.size() != edges.size() + 1 || route_.issued.back() != nodes.front()) return {};

        if (route_.order.protected_exit()) {
            const auto& exit = *route_.order.group;
            if (exit.edges && exit.edges <= route_.clear && safe_stop(exit.edges))
                accept(Kind::GroupExit, exit.edges, exit.shared);
            return result_;
        }

        // nullopt означает, что впереди нет перекрёстка. Ноль запрещает обычное
        // продление через перекрёсток, пока не проверен специальный вариант проезда.
        const auto end = window_.junction_end(route_.issued, nodes, route_.clear, true, safe());
        if (!end) {
            accept(Kind::Ordinary, window_.limit(nodes.first(route_.clear + 1), edges.first(route_.clear),
                remaining, checks_.can_wait, [&](auto i) { return can_stop(i); }));
        } else if (*end) {
            accept(Kind::Ordinary, *end);
        } else if (!route_.detour && !route_.first_approach) {
            junction();
        }
        if (!result_.edges) check_exit();
        return result_;
    }

private:
    const GrantWindow& window_;
    const BoundaryRequest& route_;
    const BoundaryChecks& checks_;
    BaseBoundary result_;

    void accept(Kind kind, std::size_t count, GrantWindow::PassageEdges shared = {}) {
        if (!count || count > route_.clear) return;
        result_.kind = kind;
        result_.edges = count;
        result_.shared = shared;
    }

    bool can_stop(std::size_t index) {
        if (!route_.order.allows(index, route_.path.edges.size(), route_.clear, checks_.opposing)) return false;
        if (checks_.parking(index)) return true;
        if (!result_.first_denied_stop) result_.first_denied_stop = index;
        return false;
    }

    bool vacant(std::size_t i) const { return checks_.can_wait(route_.path.nodes[i]); }

    bool safe_stop(std::size_t i) {
        return (i == route_.path.edges.size() || vacant(i) ||
                (route_.following_allowed() && checks_.following && checks_.following(i))) && can_stop(i);
    }

    BoundaryTest safe() { return [this](auto i) { return safe_stop(i); }; }
    BoundaryTest free_exit() { return [this](auto i) { return vacant(i) && can_stop(i); }; }

    void junction() {
        if (!checks_.ready) return;
        const auto& order = route_.order;
        if (route_.issued.size() > 1) {
            if (order.at_entry && !order.group && checks_.ready()) rolling();
            return;
        }
        if (!order.at_entry && (!order.group || order.group->first)) return;
        if (!route_.waiting_for_release || !checks_.ready()) return;
        if (!order.group) following();
        else if (order.group->first) leader();
        else stage(order.group->edges);
    }

    void rolling() {
        result_.rolling_checked = true;
        const auto end = window_.rolling_junction_end(route_.issued, route_.path.nodes, route_.clear,
            safe(), [&](auto i) { return vacant(i); }, checks_.opposing, checks_.only_followers);
        if (end) {
            accept(Kind::Rolling, end);
            return;
        }
        // Перед общей целью допускается только полный въезд после отдельной проверки.
        if (route_.issued.size() != 2 || route_.clear != route_.path.edges.size() ||
            result_.first_denied_stop != route_.clear) return;
        for (std::size_t i = 0; i < route_.clear; ++i)
            if (checks_.opposing(i)) return;
        if (checks_.rolling_goal && checks_.rolling_goal()) accept(Kind::RollingGoal, route_.clear);
    }

    void leader() {
        auto& shared = result_.shared;
        for (std::size_t i = 0; i < std::min(shared.size(), route_.path.edges.size()); ++i)
            shared.set(i, checks_.opposing(i));
        if (!shared.any()) return;
        const auto end = window_.junction_end(route_.issued, route_.path.nodes, route_.clear, true, safe(), shared);
        if (end) accept(Kind::GroupExit, *end, shared);
    }

    void stage(std::size_t limit) {
        // Уступающий может подъехать только до первого встречного ребра.
        const auto bound = std::min(route_.clear, limit);
        std::size_t cap = 0;
        while (cap < bound && !checks_.opposing(cap)) ++cap;
        const auto stop = window_.stage_before_group(route_.issued, route_.path.nodes, route_.clear, cap, free_exit());
        if (stop) {
            accept(Kind::Staged, stop);
            result_.before_conflict = cap;
        }
    }

    void following() {
        if (!checks_.shared_node) return;
        const auto pass = window_.following_passage(route_.path.nodes, route_.clear,
            [&](auto i) { return !vacant(i) && checks_.shared_node(i); }, checks_.opposing, free_exit());
        if (pass) accept(Kind::Following, pass->end, pass->edges);
    }

    void check_exit() {
        if (!route_.at_boundary || route_.order.group || route_.detour || route_.first_approach ||
            !route_.waiting_for_release || !checks_.ready || !checks_.ready() || !checks_.early_exit) return;
        // Сначала очередь проверяет ранний выезд. Только затем пробуем сквозной проезд.
        if (const auto pass = checks_.early_exit(safe())) {
            accept(Kind::Early, pass->end, pass->edges);
            return;
        }
        if (!route_.order.at_entry || route_.issued.size() != 1 || !route_.allow_through) return;
        if (const auto pass = window_.through_passage(route_.path.nodes, route_.clear,
                                                       checks_.opposing, free_exit()))
            accept(Kind::Through, pass->end, pass->edges);
    }
};
} // namespace

BaseBoundary choose_boundary(const GrantWindow& window, const BoundaryRequest& request, const BoundaryChecks& checks) {
    return BoundarySearch(window, request, checks).choose();
}

} // namespace traffic
