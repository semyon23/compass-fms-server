#include "planning/MapPlanningContext.hpp"
#include "planning/assignment/Selection.hpp"

#include <algorithm>
#include <concepts>
#include <optional>
#include <utility>

namespace fleet_control::planning {
namespace {

namespace mission = mission_planning_core;
namespace traffic = traffic_planning_core;

traffic::RouteProbe probe_for(const mission::Candidate& pair) {
    return {pair.mission_id, pair.robot_id, pair.target_id, pair.arrival_node_id};
}

std::expected<mission::PairEstimate, traffic::PlanningError>
translate(const mission::SnapshotId& source, const mission::Candidate& candidate,
          const traffic::ProbeResult& probe, traffic::ProbeMode mode) {
    mission::PairEstimate estimate{source, candidate};
    if (!probe.outcome) {
        switch (probe.outcome.error()) {
        case traffic::PlanningError::RouteBlocked:
        case traffic::PlanningError::StartBlocked:
        case traffic::PlanningError::InvalidArrival: // Нет подтверждённого выезда с фактической позиции.
            estimate.value = mission::EstimateIssue::TemporarilyBlocked;
            break;
        case traffic::PlanningError::NoRoute:
        case traffic::PlanningError::DestinationForbidden:
        case traffic::PlanningError::NoRouteWithinWindow:
            estimate.value = mission::EstimateIssue::NoPathInWindow;
            break;
        default:
            // Ошибка снимка или неизвестное положение не доказывают отсутствие пути.
            return std::unexpected(probe.outcome.error());
        }
    } else if (mode == traffic::ProbeMode::LowerBound) {
        estimate.value = mission::ApproachLowerBound{probe.outcome->time};
    } else {
        if (!probe.outcome->distance_m) return std::unexpected(traffic::PlanningError::InsufficientData);
        estimate.value = mission::ApproachCost{probe.outcome->time, *probe.outcome->distance_m};
    }
    return estimate;
}

class SelectionCycle {
public:
    SelectionCycle(const Calculation& source, traffic::RoutingWindow window,
                   mission::PlanningOptions options, assignment::Metrics& metrics,
                   std::vector<mission::PairEstimate>& estimates)
        : source_(source), window_(std::move(window)), options_(std::move(options)),
          metrics_(metrics), estimates_(estimates) {}

    template<class Snapshot>
    assignment::Selection run(const Snapshot& snapshot, mission::AssignmentCheckpoint checkpoint) {
        const auto& id = source_->id();
        if (snapshot.id != mission::SnapshotId{id.environment.map_id, id.environment.map_version, id.sequence})
            return std::unexpected(mission::PlanningError::SnapshotMismatch);

        const auto choose = [&] {
            if constexpr (std::same_as<Snapshot, mission::SlotSnapshot>)
                return mission::MissionPlanner{}.allocate_slots(snapshot, estimates_, options_, std::move(checkpoint));
            else
                return mission::MissionPlanner{}.assign(snapshot, estimates_, options_, std::move(checkpoint));
        };
        for (;;) {
            ++metrics_.selections;
            auto selection = choose();
            if (!selection) return std::unexpected(selection.error());
            if (selection->status != mission::AssignmentStatus::NeedsEstimates) return std::move(*selection);
            const auto update = evaluate(*selection);
            if (!update) {
                if (update.error() == traffic::PlanningError::SearchLimitReached)
                    return std::move(*selection).finish_at_time_limit();
                return std::unexpected(update.error());
            }
        }
    }

private:
    using Status = std::expected<void, traffic::PlanningError>;

    Status evaluate(const mission::AssignmentResult& selection) {
        const auto& expired = options_.time_limit_reached;
        if (expired()) return std::unexpected(traffic::PlanningError::SearchLimitReached);
        if (!routes_) {
            auto snapshot = std::shared_ptr<const traffic::PlanningSnapshot>(source_, &source_->inputs.traffic);
            auto prepared = traffic::TrafficPlanner{}.prepare_routes(source_->environment, std::move(snapshot),
                                                                     source_->prior, window_, expired);
            if (!prepared) return std::unexpected(prepared.error());
            routes_.emplace(std::move(*prepared));
        }
        return request_batch(selection);
    }

    Status request_batch(const mission::AssignmentResult& selection) {
        const auto& expired = options_.time_limit_reached;
        const auto& needed = selection.estimates_needed;
        if (needed.empty() || selection.estimate_request == mission::EstimateRequest::None)
            return std::unexpected(traffic::PlanningError::InsufficientData);

        std::vector<traffic::RouteProbe> probes;
        probes.reserve(needed.size());
        for (const auto& pair : needed) {
            if (probes.size() % 64 == 0 && expired())
                return std::unexpected(traffic::PlanningError::SearchLimitReached);
            probes.push_back(probe_for(pair));
        }
        const auto mode = selection.estimate_request == mission::EstimateRequest::Initial
            ? traffic::ProbeMode::LowerBound : traffic::ProbeMode::WithTraffic;
        auto batch = routes_->evaluate_routes(mode, probes, expired);
        metrics_.reverse_searches += batch.reverse_searches;
        metrics_.timed_searches += batch.timed_searches;
        if (batch.source != source_->id() || batch.results.size() > needed.size())
            return std::unexpected(traffic::PlanningError::EnvironmentMismatch);

        if (auto merged = merge(selection, mode, probes, batch); !merged) return merged;
        if (batch.interrupted || expired()) return std::unexpected(traffic::PlanningError::SearchLimitReached);
        if (batch.results.size() != needed.size()) return std::unexpected(traffic::PlanningError::InsufficientData);
        return {};
    }

    Status merge(const mission::AssignmentResult& selection, traffic::ProbeMode mode,
                 std::span<const traffic::RouteProbe> probes, const traffic::RouteBatch& batch) {
        const auto& needed = selection.estimates_needed;
        for (std::size_t i = 0; i < batch.results.size(); ++i) {
            if (batch.results[i].probe != probes[i]) return std::unexpected(traffic::PlanningError::InvalidArrival);
            auto estimate = translate(selection.source, needed[i], batch.results[i], mode);
            if (!estimate) return std::unexpected(estimate.error());
            if (mode == traffic::ProbeMode::LowerBound) {
                ++metrics_.initial_estimates;
                estimates_.push_back(std::move(*estimate));
            } else {
                const auto it = std::ranges::lower_bound(estimates_, needed[i], {}, &mission::PairEstimate::candidate);
                if (it == estimates_.end() || it->candidate != needed[i] ||
                    !std::holds_alternative<mission::ApproachLowerBound>(it->value))
                    return std::unexpected(traffic::PlanningError::InsufficientData);
                *it = std::move(*estimate);
            }
        }
        if (mode == traffic::ProbeMode::LowerBound &&
            !std::ranges::is_sorted(estimates_, {}, &mission::PairEstimate::candidate))
            std::ranges::sort(estimates_, {}, &mission::PairEstimate::candidate);
        return {};
    }

    const Calculation& source_;
    traffic::RoutingWindow window_;
    mission::PlanningOptions options_;
    assignment::Metrics& metrics_;
    std::vector<mission::PairEstimate>& estimates_;
    std::optional<traffic::RouteEvaluation> routes_;
};

} // namespace

assignment::Selection assignment::select(const Calculation& source, const Choices& choices,
                                          const traffic::RoutingWindow& window,
                                          const mission::PlanningOptions& options, Progress& progress) {
    Metrics metrics;
    SelectionCycle cycle{source, window, options, metrics, progress.estimates};
    auto result = std::visit([&](const auto& snapshot) { return cycle.run(snapshot, progress.checkpoint); }, choices);
    if (result && result->checkpoint) progress.checkpoint = result->checkpoint;
    return result;
}

const traffic::SnapshotId& assignment::Task::id() const {
    return source_->id();
}

assignment::Review PlanningCoordinator::assign(assignment::Work work, assignment::Clock now) const {
    assignment::Review review{work};
    if (!work || !now) {
        review.selection_ = std::unexpected(mission::PlanningError::SnapshotMismatch);
        return review;
    }
    const auto started = now();
    const auto& policy = work->policy_;
    const auto expired = [&] {
        return std::chrono::duration_cast<snapshots::Milliseconds>(now() - started) >= policy.time_limit;
    };
    const mission::PlanningOptions options{policy.protection_after_skips, policy.protection_after_wait, expired};
    const auto deadline = work->source_->inputs.traffic.now + policy.approach_window;
    const traffic::RoutingWindow window{deadline, traffic::StopContext{}, work->context_.idle_tolerance_m,
                                        work->context_.start_position_tolerance_m};
    review.estimates_ = work->previous_.estimates;
    review.metrics_.reused_estimates = review.estimates_.size();
    SelectionCycle cycle{work->source_, window, options, review.metrics_, review.estimates_};
    review.selection_ = cycle.run(work->source_->inputs.assignments, work->previous_.checkpoint);
    review.metrics_.elapsed = now() - started;
    return review;
}

} // namespace fleet_control::planning
