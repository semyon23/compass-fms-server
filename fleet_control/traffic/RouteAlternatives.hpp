#pragma once

#include "traffic/FixedRouteGate.hpp"
#include <compare>
#include <map>
#include <set>
#include <unordered_map>

namespace traffic {

// Одна заявка на робота. Бит 0 — первое ребро ПОСЛЕ конца выданной base.
struct AlternativeRequest {
    const Graph& graph;
    const routing::Router& router;
    const ProtectedRoute& base;
    const ProtectedRoute& plan;
    GrantWindow::PassageEdges opposing;
};

struct AlternativeBatch {
    struct Result {
        bool pending = false;
        std::vector<routing::Route> paths;  // Только новые хвосты от границы base.
    };
    std::vector<Result> results;            // В порядке входных заявок.
    std::size_t expanded = 0;
};

class RouteAlternatives {
public:
    static constexpr std::size_t limit = 4'000;
    // Один вызов на весь парк за цикл. Нет заявки в снимке — удаляем её поиск.
    AlternativeBatch cycle(std::span<const AlternativeRequest> requests, std::size_t budget = limit);

private:
    using Id = std::uint32_t;
    struct Key {
        std::uint64_t network;
        Id version;
        std::vector<Id> prefix;
        Id goal, from, to;
        auto operator<=>(const Key&) const = default;
    };
    struct Label { double seconds; Id parent, edge; };
    struct Search {
        std::set<std::pair<double, Id>> frontier;
        std::unordered_map<Id, Label> best;
        std::optional<routing::Route> path;
        std::uint64_t last = 0;
        explicit Search(const Key&);
        void expand(const Key&, const routing::Router&);
    };
    // Только геометрия. Резервы и разрешения на движение сюда не попадают.
    std::map<Key, Search> cache_;
    std::uint64_t turn_ = 0;
};

} // namespace traffic
