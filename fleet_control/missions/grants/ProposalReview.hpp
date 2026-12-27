#pragma once

#include "missions/PassageQueue.hpp"
#include "traffic/admission/ProposalCheck.hpp"

// Один экземпляр на вариант. Только совместный выезд использует результат для выбора.
// Для очереди и окончательной границы оставляем диагностическую проверку.
struct MissionRunner::ProposalReview {
    [[nodiscard]] static bool compatible(MissionRunner&, const Graph&, const traffic::PassReservations&,
                                         std::span<const traffic::ProtectedRoute>);
    static void queue(const PassageRanking&, std::span<const std::size_t> order,
                      std::span<const PassageQueue::FollowingGrant>) noexcept;
    static void before_reserve(MissionRunner&, const traffic::PassReservations&,
                               const traffic::BaseGrant&) noexcept;

private:
    using Offers = std::vector<traffic::BaseProposal>;
    MissionRunner& runner;
    const Graph& graph;
    traffic::ProposalVersion version;
    std::span<const traffic::TrafficOccupant> fleet;
    std::set<std::string> completed;
    std::map<std::string_view, const Mission*> unfinished;
    std::map<std::uint32_t, const Mission*> queue_stops;
    std::vector<Mission*> active;
    std::vector<traffic::ParkingContinuation> paths;
    std::map<std::string, std::uint32_t> revisions;
    std::set<std::string> waiting;
    std::vector<std::pair<const Mission*, std::size_t>> arrivals;

    ProposalReview(MissionRunner&, const Graph&, const traffic::PassReservations&);
    bool collect(const Mission&, Offers&);
    void continuation(const Mission&, const Plan&, const traffic::ProtectedRoute&, std::size_t step, bool final);
    void mark_queues();
    std::optional<traffic::ProposalIssue> inspect(Offers&);
    bool compare(Offers&, std::string_view stage);
    void record(std::string_view stage, const Offers&, const std::optional<traffic::ProposalIssue>&) const;
};
