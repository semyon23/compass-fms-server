#pragma once

#include "missions/RecoveryAssessment.hpp"

namespace traffic {

// Условия, при которых предложение можно передать обычной проверке выдачи.
// Не переносим ссылки на State и снимок резервов через запись в журнал.
struct MoveRevision {
    std::string robot, map, key;
    std::uint32_t version, revision;
    std::uint64_t epoch;
    std::size_t issued, reached, grants;

    bool operator==(const MoveRevision&) const = default;
};

struct Renewal {
    Time remaining;  // мс по уже выданной base
    bool uncontested; // Для раннего продления нужна свободная дорога.
};

// Положение уточняет причину остановки. Оно не подтверждает освобождение ребра.
[[nodiscard]] bool near_base_end(const Graph&, const ProtectedRoute&, const fms::v1::RobotStatus&);
[[nodiscard]] bool at_last_edge_end(const Graph&, const ProtectedRoute&, const fms::v1::RobotStatus&);

// Один согласованный State для текущего шага. Ссылки живут только до конца расчёта.
struct MoveObservation {
    const Graph& graph;
    const ProtectedRoute& base;
    const fms::v1::RobotStatus& state;
    const fms::v1::MoveProgress& progress;
    const std::string& mission;
    std::size_t step;
    Time sample_ms, age_ms;

    // Момент получения State не освобождает ни одного ребра.
    [[nodiscard]] DetourObservation motion(const TrafficForecast&, Time max_age_ms) const;
    [[nodiscard]] std::optional<MoveRevision> revision(std::uint64_t epoch, std::size_t grants) const;
    [[nodiscard]] std::optional<Renewal> renewal(const TimedDetourPlanner&) const;

private:
    bool matches() const;
};

} // namespace traffic
