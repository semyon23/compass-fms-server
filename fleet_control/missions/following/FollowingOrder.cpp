#include "missions/following/FollowingOrder.hpp"
#include "traffic/GroupPassage.hpp"
#include "traffic/RouteTail.hpp"

#include <algorithm>
#include <numeric>

namespace traffic {
namespace {
using Cost = GroupTurn::Cost;
using Best = FollowingOrder::Decision::Best;
using Input = FollowingReview::Input;

// После выдачи лидеру считаем только оставшиеся рёбра. У остальных берём
// проверенный путь до выхода, даже если за ним изменился дальний горизонт.
std::optional<StoppedPassage> checked_exit(const Input& in, const ProtectedRoute& path,
                                          const DepartureOrder::Entry& entry) {
    if (path.map != in.graph.map_id || path.version != in.graph.version || !entry.matches(path)) return {};
    const auto count = entry.edges.size() - (path.reached - entry.anchor);
    const auto nodes = std::span(path.nodes).subspan(path.reached, count + 1);
    const auto edges = std::span(path.edges).subspan(path.reached, count);
    if (!tail_cost(in.graph, in.window, nodes, edges)) return {};
    return StoppedPassage{.nodes = nodes, .ready = true, .edges = edges, .robot = path.robot};
}

Cost evaluate(const DepartureSchedule& plan, std::span<const std::size_t> order) {
    const auto [finish, wait] = plan(order);
    return {finish, wait};
}

// Даже выгодный прогноз не переносит ведомого перед старшим участником.
bool may_follow(std::span<const ReadyPassage> waiting, std::size_t index) {
    const auto& self = waiting[index];
    return std::ranges::all_of(waiting.first(index), [&](const auto& peer) {
        return self.credit && peer.credit && self.credit->priority == peer.credit->priority &&
            self.rank >= peer.rank && self.credit->passed >= peer.credit->passed &&
            (self.credit->returning || !peer.credit->returning);
    });
}

std::vector<StoppedPassage> checked_paths(const FollowingOrder& group, const Input& in, std::size_t& self) {
    const auto& order = group.order;
    const auto head = checked_exit(in, group.leader, order.sequence.front());
    if (!head) return {};
    std::vector<StoppedPassage> paths{*head};
    self = 0;
    for (const auto& peer : group.waiting) {
        const auto& entry = order.sequence[paths.size()];
        if (peer.path.reached != entry.anchor ||
            std::ranges::find(paths, peer.path.robot, &StoppedPassage::robot) != paths.end()) return {};
        const auto path = checked_exit(in, peer.path, entry);
        if (!path) return {};
        if (peer.path == in.wanted) self = paths.size();
        paths.push_back(*path);
    }
    return paths;
}

// На объезде меняются только зависимости ведомого. Конфликты остальных
// участников уже проверены на тех же маршрутах и с теми же габаритами.
void use_detour(const GrantWindow& window, const DepartureGeometry& scene, DepartureSchedule& plan,
                std::span<StoppedPassage> paths, std::size_t self,
                const routing::Route& via, std::size_t grant, Time cost) {
    paths[self].nodes = std::span(via.nodes).first(grant + 1);
    paths[self].edges = std::span(via.edges).first(grant);
    plan.drive[self] = cost;
    for (std::size_t i = 0; i < paths.size(); ++i) {
        if (i == self) continue;
        plan.release[i][self] = departure_release(window, scene, paths[i], paths[self].robot, paths[self].nodes);
        plan.release[self][i] = departure_release(window, scene, paths[self], paths[i].robot, paths[i].nodes);
    }
}
} // namespace

std::optional<FollowingOrder::Decision> FollowingOrder::compare(
    FollowingReview& review, const Input& in, std::size_t grant) const {
    const auto& via = in.detour;
    if (!order.checked_exits || !order.revision || !order.issued(leader) ||
        order.sequence.size() > max_passage_group || waiting.size() + 1 != order.sequence.size() ||
        !motion.fresh || motion.moving_order != DetourOrder{order.version, order.revision} ||
        motion.confirmed_exit_edges < leader.edges.size() - leader.reached ||
        in.chain.size() != 1 || in.chain.front().revision != order.revision ||
        !grant || grant > via.edges.size() || in.safe_approach || in.released_edges) return {};

    std::size_t self{};
    auto paths = checked_paths(*this, in, self);
    if (!self || paths.empty()) return {};
    const auto option = review.group_option(in, leader);
    if (!option || option->until <= in.now) return {};

    const DepartureGeometry scene{in.graph, fleet};
    auto plan = departure_schedule(in.window, scene, paths, DepartureScope::CheckedPath);
    if (!plan) return {};
    // У ведомого сравниваем время до одной цели. Взаимные задержки определяют
    // только проверенные выезды. Хвост после выезда ничего не резервирует.
    plan->drive[self] = option->direct_ms;
    std::vector<std::size_t> sequence(paths.size());
    std::iota(sequence.begin(), sequence.end(), 0);
    Decision result{};
    result.queued = evaluate(*plan, sequence);

    // Переставляем одного робота в копии. Взаимный порядок остальных не меняется.
    std::rotate(sequence.begin() + 1, sequence.begin() + self, sequence.begin() + self + 1);
    result.following = evaluate(*plan, sequence);
    use_detour(in.window, scene, *plan, paths, self, via, grant, option->detour_ms);
    result.detour = evaluate(*plan, sequence);
    const bool follow = may_follow(waiting, self - 1) && result.following.beats(result.queued);
    const auto best = follow ? result.following : result.queued;
    if (best.finish == kForever && result.detour.finish == kForever) return {};
    if (!best.beats(result.detour)) {
        result.best = Best::Detour;
        // Здесь объезд действительно прошёл сравнение со всей очередью.
        result.choice.action = FollowingReview::Action::Detour;
        return result;
    }

    // Сохраняем только исходный срок ожидания. Выдачу проверит следующий проход.
    result.best = follow ? Best::Following : Best::Queued;
    result.choice = review.choose(in);
    return result;
}

} // namespace traffic
