#include "traffic/FirstPassage.hpp"

#include <algorithm>

namespace traffic::passage {

std::optional<std::size_t> approach_limit(std::span<const std::uint32_t> path,
                                          std::span<const std::uint32_t> lead) {
    const auto at = std::ranges::find_first_of(path, lead);
    if (at == path.end()) return std::nullopt;
    const auto index = static_cast<std::size_t>(at - path.begin());
    return index == 0 ? 0 : index - 1;
}

Lead Group::select(std::size_t slots) const {
    if (!slots || (!peer && !detour_exit)) return Lead::Ordinary;
    if (merge_ready && slots >= 2) return Lead::Merge;
    return peer ? Lead::Peer : Lead::Detour;
}

Next after_group(Lead lead, Reply reply, bool has_approach) {
    switch (lead) {
    case Lead::Ordinary: return Next::Compare;
    case Lead::Peer:
        // Отказ не создаёт зависимости. Дальше действует обычная проверка пути.
        if (reply == Reply::Refused) return Next::Compare;
        if (reply == Reply::Reserved && has_approach) return Next::CheckApproach;
        return Next::Finished;
    case Lead::Merge: return reply == Reply::Reserved ? Next::CheckMerge : Next::Finished;
    case Lead::Detour: return Next::Finished;
    }
    return Next::Finished;
}

std::size_t scan_edges(std::size_t edges, bool group_exit) {
    constexpr auto horizon = GrantWindow::intersection_lookahead;
    if (edges > horizon) return group_exit ? horizon : 0;
    return edges;
}

bool yields_to(Reply reply, bool following_merge) {
    return reply == Reply::Reserved || (reply == Reply::Deferred && !following_merge);
}

std::optional<std::size_t> Approach::stop_before(std::size_t junction, bool following_merge) const {
    if (!junction || junction >= path.size()) return std::nullopt;
    auto stop = junction - 1;
    if (following_merge) {
        // Не заходим на встречное ребро даже по пути к месту ожидания.
        std::size_t cap = 0;
        while (cap < stop && !opposing(cap)) ++cap;
        stop = window.stage_before_group(issued, path, clear, cap, can_stage);
        if (!stop && !can_stage(0)) return std::nullopt;
    } else {
        while (stop && (window.inside_corridor(path[stop]) || !can_wait(stop) || !can_stop(stop))) --stop;
        if (!stop && !can_stop(0)) return std::nullopt;
    }
    return stop;
}

} // namespace traffic::passage
