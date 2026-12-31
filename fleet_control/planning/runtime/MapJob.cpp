#include "MapJob.hpp"

#include <exception>
#include <expected>
#include <optional>
#include <stdexcept>
#include <utility>
#include <variant>

namespace fleet_control::planning::runtime {
namespace {

template<class Review>
Review take(WorkerReply&& reply, metrics::JobMetrics& jobs) {
    if (reply.pool_wait) jobs.pool_wait.add(*reply.pool_wait);
    if (reply.worker_time) jobs.worker_time.add(*reply.worker_time);
    if (const auto* failure = std::get_if<std::exception_ptr>(&reply.result)) std::rethrow_exception(*failure);
    return std::get<Review>(std::move(reply.result));
}

metrics::JobMetrics& jobs_for(metrics::Workload& workload, Target target) {
    switch (target) {
    case Target::Active: return workload.traffic;
    case Target::Replacement: return workload.replacement;
    case Target::Validation: return workload.validation;
    }
    throw std::invalid_argument("Unknown review target");
}

template<class T>
bool outdated(const MapResult<T>& result) {
    if (result) return false;
    const auto* cause = std::get_if<MapFailure>(&result.error().reason);
    if (!cause) return false;
    if (*cause == MapFailure::OutdatedResult) return true;
    // Истечение срока всего снимка отличается от потери защиты конкретного робота при замене карты.
    return *cause == MapFailure::UnverifiedProtection && result.error().robot_id.empty();
}

template<class T>
void record(metrics::JobMetrics& jobs, const MapResult<T>& result) {
    if (result) ++jobs.succeeded;
    else if (outdated(result)) ++jobs.outdated;
    else ++jobs.failed;
}

MapResult<> finish_review(MapPlanningContext& map, MapReview review, snapshots::Milliseconds now,
                          Target target, metrics::Workload& workload) {
    const auto measured = review.measurements();
    auto& jobs = jobs_for(workload, target);
    if (measured.core_time) jobs.core_time.add(*measured.core_time);
    auto result = map.finish(std::move(review), now);
    record(jobs, result);
    if (target == Target::Active) {
        // Устаревший расчёт потратил ресурсы, но не дал актуальных предложений.
        workload.search.add(measured.search);
        if (result) workload.proposals.add(measured.proposals);
        if (outdated(result)) workload.outdated_proposals += measured.proposals.starts + measured.proposals.extensions;
    }
    if (target == Target::Validation && result) {
        const auto validated = map.validated_movements();
        workload.revalidated += validated->grants.size();
        workload.deferred += validated->deferred.size();
    }
    return result;
}

MapResult<Calculation> begin_review(MapPlanningContext& map, Assess& request) {
    const auto mode = request.commands ? dispatch::Mode::Prepare : dispatch::Mode::Observe;
    auto settings = std::move(request.settings);
    switch (request.target) {
    case Target::Active: return map.begin(std::move(settings), mode);
    case Target::Replacement: return map.begin_replacement(std::move(settings));
    case Target::Validation: return map.begin_validation(std::move(settings), mode);
    }
    throw std::invalid_argument("Unknown review target");
}

std::optional<MapJob> assess(MapPlanningContext& map, Assess request, const Clock& now,
                             const Calculations& calculations, metrics::Workload& workload) {
    if (!request.complete) throw std::invalid_argument("Missing assessment completion");
    if (request.commands && (!request.commands->select || !request.commands->complete))
        throw std::invalid_argument("Missing Dispatch callbacks");
    request.settings.clock = now();
    auto started = begin_review(map, request);
    if (!started) {
        request.complete(std::unexpected(started.error()));
        return {};
    }

    const auto& work = *started;
    try {
        MapJob job{
            [work, search = request.search, run = calculations.assess] { return run(work, search); },
            [id = work->id(), target = request.target, complete = std::move(request.complete),
             commands = std::move(request.commands), &workload]
            (MapPlanningContext& owner, const Clock& clock, WorkerReply reply) {
                auto& jobs = jobs_for(workload, target);
                MapResult<> result;
                try {
                    auto review = take<MapReview>(std::move(reply), jobs);
                    result = finish_review(owner, std::move(review), clock().elapsed, target, workload);
                } catch (...) {
                    ++jobs.failed;
                    (void)owner.abandon(id);
                    throw;
                }
                const auto offers = result && commands ? owner.command_offers() : nullptr;
                complete(std::move(result));
                if (!offers) return;
                const auto selected = commands->select(*offers);
                commands->complete(owner.install_commands(*offers, selected, clock().elapsed));
            }
        };
        ++jobs_for(workload, request.target).submitted;
        return job;
    } catch (...) {
        (void)map.abandon(work->id());
        throw;
    }
}

std::optional<MapJob> assign(MapPlanningContext& map, Assign request, const Clock& now,
                             const Calculations& calculations, metrics::JobMetrics& jobs) {
    if (!request.select || !request.complete) throw std::invalid_argument("Missing assignment callbacks");
    request.settings.clock = now();
    auto started = map.begin_assignment(std::move(request.settings), request.policy);
    if (!started) {
        request.complete(std::unexpected(started.error()));
        return {};
    }

    const auto& work = *started;
    try {
        MapJob job{
            [work, run = calculations.assign] { return run(work); },
            [work, select = std::move(request.select), complete = std::move(request.complete), &jobs]
            (MapPlanningContext& owner, const Clock& clock, WorkerReply reply) {
                MapResult<assignment::Applied> result;
                try {
                    auto review = take<assignment::Review>(std::move(reply), jobs);
                    jobs.core_time.add(review.metrics().elapsed);
                    const auto accepted = review.selection() ? select(review) : Candidates{};
                    result = owner.apply_assignments(std::move(review), clock(), accepted);
                } catch (...) {
                    ++jobs.failed;
                    (void)owner.abandon_assignment(work);
                    throw;
                }
                record(jobs, result);
                complete(std::move(result));
            }
        };
        ++jobs.submitted;
        return job;
    } catch (...) {
        (void)map.abandon_assignment(work);
        throw;
    }
}

} // namespace

std::optional<MapJob> prepare_job(MapPlanningContext& map, Request request, const Clock& now,
                                  const Calculations& calculations, metrics::Workload& workload) {
    if (auto* update = std::get_if<Update>(&request)) {
        (*update)(map);
        return {};
    }
    if (auto* traffic = std::get_if<Assess>(&request))
        return assess(map, std::move(*traffic), now, calculations, workload);
    return assign(map, std::get<Assign>(std::move(request)), now, calculations, workload.assignment);
}

} // namespace fleet_control::planning::runtime
