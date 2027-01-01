#pragma once

#include "traffic_planning_core/model/NetworkDefinition.hpp"
#include "traffic_planning_core/model/Geometry.hpp"

#include <cstddef>
#include <functional>
#include <map>
#include <set>
#include <string_view>

namespace traffic_planning_core {

enum class NetworkError {
    MissingMapId, EmptyNetwork, MissingId, DuplicateId, InvalidNode, ConflictingRules,
    UnknownEndpoint, SelfLoop, InvalidEdge, InvalidShape, IncompatiblePassage,
    TransitAction, TransitBranch, TransitDeadEnd, TransitCycle,
    UnknownApproach, ForbiddenApproach, InvalidStation, InvalidZone, InvalidSection, InvalidProfile
};

struct NetworkIssue {
    NetworkError error;
    std::string element;
    std::string related{};
};

using NetworkIssues = std::vector<NetworkIssue>;

struct NetworkNode {
    Node point;
    std::vector<std::string> incoming{}; // Только открытые направления.
    std::vector<std::string> outgoing{};
    std::set<std::string> neighbours{};  // Все физические связи, включая закрытые.
    std::size_t component{}; // Слабая связность по открытым направлениям.
    std::vector<std::size_t> incoming_transitions{};
    std::vector<std::size_t> outgoing_transitions{};
    double minimum_gap_m{}; // На границе участков сохраняем более строгое требование.
    bool junction{}; // Узел слияния или пересечения разрешённых манёвров.
    std::vector<std::size_t> crossing_paths{}; // Потенциальные помехи для остановки.
    std::set<std::size_t> approach_sections{}; // Свои участки перед узлом и после него.

    [[nodiscard]] bool allows_stop() const;
    [[nodiscard]] bool allows_destination() const;
    [[nodiscard]] bool allows_rotation() const;
};

struct NetworkEdge {
    Edge edge;
    double length_m{};
    std::size_t lane{};
    bool along_lane{};
    std::optional<std::string> next_in_transit{};
    // Предварительное ограничение всей ломаной по зонам карты. Ноль означает запрет.
    std::optional<double> zone_speed_limit{};
    std::vector<std::string> limiting_zone_ids{};
};

// Индексы проездов и участков действуют только внутри подготовленной версии.
struct Lane {
    std::string from;
    std::string to;
    std::vector<std::string> edges;
    double length_m;
};

struct SectionLane {
    std::size_t lane;
    bool forward;
};

struct TrafficSection {
    std::optional<std::string> id;
    TrafficMode mode;
    std::vector<SectionLane> lanes;
    double minimum_gap_m{};
    std::optional<std::size_t> max_robots{};
};

struct Transition {
    std::string from;
    std::string to;
    std::vector<std::string> edges;
    double length_m{};
};

struct CrossingPath {
    OccupiedArea swept;
    std::vector<std::size_t> conflicts{}; // Индексы потенциально несовместимых переходов.
    std::size_t section{};
};

struct TransportNetwork {
    std::map<std::string, NetworkNode, std::less<>> nodes;
    std::map<std::string, NetworkEdge, std::less<>> edges;
    std::map<std::string, Station, std::less<>> stations;
    std::map<std::string, Zone, std::less<>> zones;
    std::vector<Lane> lanes;
    std::vector<TrafficSection> sections;
    std::vector<Transition> transitions;
    std::size_t component_count{};
    std::vector<CrossingPath> crossing_paths{}; // В порядке transitions, пусто без профилей.

    double indexed_stop_radius_m{}; // Предел предварительного отбора, не ограничение для робота.

    [[nodiscard]] bool is_crossing_path(const NetworkNode& node, std::size_t transition) const;
    [[nodiscard]] bool obstructs_crossing(const NetworkNode& node, const OccupiedArea& stop) const;

    // Статические кандидаты. Достижимость и безопасную остановку проверяет планировщик.
    [[nodiscard]] std::vector<std::string> destinations(std::string_view id) const;
};

} // namespace traffic_planning_core
