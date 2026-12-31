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
Review take(Outcome&& outcome) {
    if (const auto* failure = std::get_if<std::exception_ptr>(&outcome)) std::rethrow_exception(*failure);
    return std::get<Review>(std::move(outcome));
}

MapResult<Calculation> begin_review(MapPlanningContext& map, Assess& request) {
    auto settings = std::move(request.settings);
    switch (request.target) {
    case Target::Active: return map.begin(std::move(settings));
    case Target::Replacement: return map.begin_replacement(std::move(settings));
    case Target::Validation: return map.begin_validation(std::move(settings));
    }
    throw std::invalid_argument("Unknown review target");
}

std::optional<MapJob> assess(MapPlanningContext& map, Assess request, const Clock& now,
                             const Calculations& calculations) {
    if (!request.complete) throw std::invalid_argument("Missing assessment completion");
    request.settings.clock = now();
    auto started = begin_review(map, request);
    if (!started) {
        request.complete(std::unexpected(started.error()));
        return {};
    }

    const auto& work = *started;
    try {
        return MapJob{
            [work, search = request.search, run = calculations.assess] { return run(work, search); },
            [id = work->id(), complete = std::move(request.complete)]
            (MapPlanningContext& owner, const Clock& clock, Outcome result) {
                try {
                    auto review = take<MapReview>(std::move(result));
                    complete(owner.finish(std::move(review), clock().elapsed));
                } catch (...) {
                    (void)owner.abandon(id);
                    throw;
                }
            }
        };
    } catch (...) {
        (void)map.abandon(work->id());
        throw;
    }
}

std::optional<MapJob> assign(MapPlanningContext& map, Assign request, const Clock& now,
                             const Calculations& calculations) {
    if (!request.select || !request.complete) throw std::invalid_argument("Missing assignment callbacks");
    request.settings.clock = now();
    auto started = map.begin_assignment(std::move(request.settings), request.policy);
    if (!started) {
        request.complete(std::unexpected(started.error()));
        return {};
    }

    const auto& work = *started;
    try {
        return MapJob{
            [work, run = calculations.assign] { return run(work); },
            [work, select = std::move(request.select), complete = std::move(request.complete)]
            (MapPlanningContext& owner, const Clock& clock, Outcome result) {
                try {
                    auto review = take<assignment::Review>(std::move(result));
                    const auto accepted = review.selection() ? select(review) : Candidates{};
                    complete(owner.apply_assignments(std::move(review), clock(), accepted));
                } catch (...) {
                    (void)owner.abandon_assignment(work);
                    throw;
                }
            }
        };
    } catch (...) {
        (void)map.abandon_assignment(work);
        throw;
    }
}

} // namespace

std::optional<MapJob> prepare_job(MapPlanningContext& map, Request request, const Clock& now,
                                  const Calculations& calculations) {
    if (auto* update = std::get_if<Update>(&request)) {
        (*update)(map);
        return {};
    }
    if (auto* traffic = std::get_if<Assess>(&request))
        return assess(map, std::move(*traffic), now, calculations);
    return assign(map, std::get<Assign>(std::move(request)), now, calculations);
}

} // namespace fleet_control::planning::runtime
