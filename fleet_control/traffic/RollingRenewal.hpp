#pragma once

#include "traffic/GrantWindow.hpp"
#include "traffic/TrafficPassages.hpp"

namespace traffic {

// Результат проверки предложения. Только BaseManager устанавливает резерв.
struct RenewalCheck {
    enum class Action { Clear, Forward, Hold };
    Action action;
    std::string_view reason, resource{}, owner{}, detail{};
};

// issued начинается в последнем подтверждённом узле. path начинается в конце base.
struct RollingRenewal {
    std::span<const std::uint32_t> issued, path;
    std::size_t proposed, clear;
    bool independent;
    std::string_view exit_blocker{};

    [[nodiscard]] RenewalCheck check(const Graph& graph, const GrantWindow& window,
                                     const TrafficPassages& claims, std::string_view robot,
                                     const auto& safe_stop) const {
        using enum RenewalCheck::Action;
        if (issued.empty() || !proposed || proposed >= path.size() || proposed > clear ||
            issued.back() != path.front()) return {Hold, "invalid_path"};
        const auto& map = graph.map_id;
        const auto id = [&](auto i) -> std::string_view { return graph.nodes.at(i).id; };
        const auto prefix = path.first(proposed + 1);
        const auto conflict = std::ranges::find_if(prefix, [&](auto node) {
            return !claims.can_wait(map, id(node), robot);
        });
        if (conflict == prefix.end()) return {Clear, "clear"};

        const auto claim = [&](RenewalCheck::Action action, std::string_view why, auto node) {
            const auto peers = claims.other_owners(map, id(node), robot);
            std::string_view owner = "multiple";
            if (peers && ((*peers)[0].empty() || (*peers)[1].empty()))
                owner = (*peers)[0].empty() ? (*peers)[1] : (*peers)[0];
            return RenewalCheck{action, why, id(node), owner};
        };
        // Исключение только для лидера на последнем ребре. Выезд остаётся в horizon.
        if (!independent || issued.size() != 2 || proposed != 1 || robot.empty())
            return claim(Hold, "contested", *conflict);
        if (path.size() < 3) return {Hold, "terminal", id(path[1])};
        const auto from = issued.front(), anchor = path[0], stop = path[1], exit = path[2];
        if (clear < 2) return {Hold, "no_clear_exit", id(exit), exit_blocker};
        if (from == anchor || from == stop || from == exit || anchor == stop || anchor == exit || stop == exit)
            return {Hold, "turn", id(stop)};
        if (window.is_junction(anchor) || window.is_junction(stop))
            return claim(Hold, "junction", *conflict);
        // На границе нужен резерв самого лидера. Дальше допустим только попутный horizon.
        if (*conflict != anchor || !claims.only_followers(map, id(anchor), id(from), robot, id(stop)))
            return claim(Hold, "anchor_claim", *conflict);
        if (claims.can_wait(map, id(stop), robot)) return claim(Hold, "incomplete_tail", anchor);
        if (!claims.only_followers(map, id(stop), id(anchor), {}, id(exit)))
            return claim(Hold, "stop_claim", stop);
        if (!safe_stop()) return {Hold, "stop_denied", id(stop)};
        return claim(Forward, "following_horizon", anchor);
    }
};

} // namespace traffic
