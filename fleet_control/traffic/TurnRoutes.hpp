#pragma once

#include "traffic/GroupDetour.hpp"
#include "traffic/RouteEvaluation.hpp"

namespace traffic {

// Снимок одной очереди до конца текущего прохода MissionRunner.
class TurnRoutes {
public:
    struct Approach {
        ProtectedRoute plan;
        Time eta; // До границы base по принятому State.
    };
    struct Grant {
        std::size_t path, count; // Индекс в paths и число новых рёбер.
        GrantWindow::PassageEdges shared;
    };
    using Read = std::function<std::optional<Approach>(const ProtectedRoute&)>;
    using Bases = std::map<std::string, ProtectedRoute>;
    // Карта и узел въезда → робот текущего шага. Пустое имя означает будущий шаг.
    using Entries = std::multimap<std::pair<std::string_view, std::string_view>, std::string_view>;

    static std::optional<TurnRoutes> collect(const GroupTurn&, const Bases&, const Read&);
    AlternativeRequest request(const Graph&, const routing::Router&, const Bases&) const;
    std::optional<Grant> select(const RouteScene&, const AlternativeBatch::Result&, const Entries&) const;

    struct Exit {
        routing::Route path;
        std::size_t count;
        GrantWindow::PassageEdges shared;
    };
    // У лидера уже есть проверенный прямой выезд. Менять можно только horizon.
    static std::optional<Exit> earlier_exit(const AlternativeRequest&, const GrantWindow&,
        std::span<const TrafficOccupant>, const DepartureOrder&, std::size_t& budget,
        const std::function<bool(const routing::Route&, std::size_t)>& admitted);

    // Пути от границы base. Будущий шаг участвует только в сравнении съездов.
    struct Preview {
        std::string_view robot;
        std::vector<std::uint32_t> current, next;
    };
    static std::optional<Preview> preview(const Graph&, const ProtectedRoute&,
        std::span<const std::string> current, std::span<const std::string> next);
    static std::optional<Exit> joint_exit(const AlternativeRequest&, const GrantWindow&,
        std::span<const TrafficOccupant>, std::size_t end, std::span<const Preview>,
        std::size_t& budget, const std::function<bool(const routing::Route&, std::size_t)>& admitted);

private:
    struct Member {
        Approach approach;
        std::size_t anchor;
    };
    std::vector<Member> members_;
    std::size_t subject_ = 0;
    GrantWindow::PassageEdges opposing(std::span<const std::uint32_t> path) const;
};

} // namespace traffic
