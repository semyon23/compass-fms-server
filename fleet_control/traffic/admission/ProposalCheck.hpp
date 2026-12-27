#pragma once

#include "traffic/JointBase.hpp"

namespace traffic {

// Номер прохода один, но после каждого резерва набор занятых участков меняется.
struct ProposalVersion {
    std::uint64_t pass;
    std::size_t grants;
    bool operator==(const ProposalVersion&) const = default;
};

struct BaseProposal {
    ProtectedRoute route; // Вся предложенная base без horizon.
    ProposalVersion checked;
};

struct ProposalIssue {
    enum Stage { Stale, Invalid, Occupied, Departure, Continuation };
    Stage stage;
    std::string robot;    // Чьё движение или продолжение закрыто.
    std::string owner;    // Пусто, если нельзя установить владельца.
    std::string resource; // Идентификатор узла или ребра.
};

// Только сравнение на одном снимке. Отсутствие конфликта не заменяет
// проверку места остановки, очереди, recovery и допуска перед отправкой.
struct ProposalCheck {
    const Graph& graph;
    routing::Router& router;
    std::span<const TrafficOccupant> fleet;
    const std::map<std::string, ProtectedRoute>& held;
    ProposalVersion version;

    // Продолжения начинаются в предполагаемых конечных точках всех base.
    // Ожидающий робот сохраняет прежнюю base и не подаёт новое предложение.
    [[nodiscard]] std::optional<ProposalIssue> inspect(
        std::span<const BaseProposal> proposals,
        std::span<const ParkingContinuation> paths,
        std::span<const RequiredDeparture> exits) const;

private:
    ProposalIssue conflict(std::span<const ProtectedRoute> additions, const std::string& robot) const;
    std::optional<ProposalIssue> check_stops(std::span<const ProtectedRoute> additions,
                                             std::span<const ParkingContinuation> paths) const;
};

} // namespace traffic
