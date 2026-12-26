#pragma once

#include "missions/MissionRunner.hpp"
#include "missions/PassReservations.hpp"
#include "traffic/GroupPassage.hpp"
#include "traffic/RouteEvaluation.hpp"
#include <memory>

// Предложение действует до следующего резерва. Оно ещё не разрешает движение.
struct MissionRunner::PendingGrant {
    const GrantCandidate* candidate;
    traffic::ProtectedRoute route;
    std::optional<routing::Route> detour;
    traffic::GrantDecision decision;
    bool group_first;
    std::string_view approach_after; // Миссия, которой уже выдан общий участок.
    traffic::GrantWindow::PassageEdges shared;
    std::size_t before_conflict;
    bool rolling_junction;
    std::optional<std::uint32_t> after_stop;
    std::optional<std::uint32_t> following_approach_exit;
    std::size_t grants_when_checked;
    bool checked_exit_after_lookahead = false;
    bool side_exit = false;
    bool common_approach = false;
    std::optional<traffic::ProtectedRoute> direct;
    const GrantCandidate* clears_for = nullptr;
    traffic::GrantClock::time_point until{};
    std::optional<std::size_t> bypassed_node;
    std::optional<std::size_t> review_after;
    bool reserved = false;
    std::optional<std::uint32_t> approach_to;
    std::optional<traffic::DepartureOrder> departure_order;
    bool branch_change = false;
    bool selected_exit = false;
    bool linked_approach = false;
    bool linked_first = false;
    std::optional<traffic::MoveRevision> review;
    std::unique_ptr<traffic::QueueArrival> queue_arrival;
};

// Сравнение работает с предложениями одного прохода. Результат — порядок
// повторной проверки и связи между заявками. Реальные резервы здесь не меняем.
struct MissionRunner::PassageRanking {
    MissionRunner& runner;
    const traffic::TrafficSnapshot& snapshot;
    const traffic::PassReservations& reservations;
    std::span<Mission* const> active;
    std::optional<traffic::TrafficPassages>& passages;
    const traffic::LinkedTurns& linked;
    std::size_t linked_at;
    std::size_t grants;
    std::span<PendingGrant> pending;
    std::span<const traffic::JunctionBid> bids;

    [[nodiscard]] std::vector<std::size_t> choose() const;
    [[nodiscard]] bool plain_exit(std::size_t i) const;

private:
    using Departures = std::map<std::pair<std::string_view, std::uint32_t>, std::size_t>;
    bool direct(const PendingGrant&) const;
    bool prefer_exit(std::size_t first, std::size_t other) const;
    enum class Preference { Unresolved, Keep, Yield };
    Preference step_preference(std::size_t first, std::size_t other) const;
    bool first_step(const PendingGrant& turn, const PendingGrant& exit, routing::Router& router) const;
    bool before_detour(std::size_t first, std::size_t other, const routing::Router& router) const;
    std::optional<std::size_t> review_after(std::size_t i, const Departures& departures) const;
};
