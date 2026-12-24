#pragma once

#include "missions/BranchGuard.hpp"
#include "traffic/TurnRoutes.hpp"

namespace traffic {

// Один расчёт объездов для всех сохранённых очередей за проход.
class TurnSearch {
public:
    struct Input {
        const Graph& graph;
        const routing::Router& router;
        TurnRoutes routes;
    };
    using Read = std::function<std::optional<Input>(const GroupTurn&)>;

    TurnSearch(const BranchGuard&, const TurnRoutes::Bases&, RouteAlternatives&, const Read&);
    bool empty() const { return groups_.empty(); }
    std::size_t remaining() const { return RouteAlternatives::limit - batch_.expanded; }

    struct Options {
        const TurnRoutes& routes;
        const AlternativeBatch::Result& paths;
    };
    [[nodiscard]] std::optional<Options> ready(const std::string& mission) const;

private:
    struct Group {
        TurnRoutes routes;
        std::size_t index;
    };
    std::map<std::string, Group> groups_;
    AlternativeBatch batch_;
};

} // namespace traffic
