#pragma once

#include "missions/MissionRunner.hpp"
#include "traffic/DepartureQueue.hpp"

// Данные одного сравнения перед первой выдачей. Пробные маршруты
// строятся из выданной base. Их нельзя использовать вместо резерва.
struct MissionRunner::DepartureReview {
    struct Member {
        GrantCandidate candidate;
        std::size_t anchor;
        std::span<const std::string> path;
        std::vector<std::uint32_t> edges;
        std::vector<std::uint32_t> nodes;
    };

    MissionRunner& runner;
    const traffic::TimedDetourPlanner& planner;
    routing::Router& router;
    const traffic::DepartureGeometry& scene;
    const OpposingRequests& requests;
    const traffic::TrafficPassages& passages;
    std::span<const traffic::ProtectedRoute> held;
    std::span<const Member> members;
    std::int64_t now_ms;

    [[nodiscard]] traffic::ProtectedRoute proposed(const Member&, std::size_t edges) const;
    [[nodiscard]] std::optional<GroupPassage::JointGrant> joint_exit(
        const GrantCandidate& leader, const GrantCandidate& peer, const routing::Route& detour,
        std::size_t edges, const traffic::PassReservations& reservations) const;
    [[nodiscard]] std::optional<traffic::DepartureComparison> compare(
        std::span<const traffic::PassageTiming> bids, std::span<const traffic::StoppedPassage> stopped,
        const traffic::PassageExit& first, std::span<const std::size_t> order) const;

private:
    bool together(std::span<const std::size_t> lengths) const;
    bool can_hold(const GrantCandidate&, std::uint32_t node, bool final) const;
    std::vector<traffic::QueueApproach> following(std::span<const traffic::StoppedPassage>) const;
};
