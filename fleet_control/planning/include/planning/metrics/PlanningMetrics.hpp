#pragma once

#include "planning/metrics/Observations.hpp"
#include "planning/metrics/Samples.hpp"
#include "traffic_planning_core/PlanningResult.hpp"

#include <chrono>
#include <cstdint>
#include <functional>
#include <optional>

namespace fleet_control::planning::metrics {

using Steady = std::chrono::steady_clock;
using Duration = Steady::duration;
using Clock = std::function<Steady::time_point()>;
using Stamp = std::optional<Steady::time_point>;

[[nodiscard]] Stamp read(const Clock& clock) noexcept;
[[nodiscard]] std::optional<Duration> elapsed(Stamp begin, Stamp end);

struct JobMetrics {
    std::uint64_t submitted{};
    std::uint64_t succeeded{};
    std::uint64_t outdated{};
    std::uint64_t failed{};
    Samples<Duration> pool_wait;
    Samples<Duration> worker_time;
    Samples<Duration> core_time;
};

struct SearchMetrics {
    std::uint64_t base_checks{};
    std::uint64_t extension_checks{};
    std::uint64_t groups{};
    std::uint64_t branches{};
    std::uint64_t branch_limits{};
    void add(const SearchMetrics& other);
};

struct Proposals {
    std::uint64_t starts{};
    std::uint64_t extensions{}; // Включая смену продолжения после выданной части.
    Samples<double> remaining_m;
    void add(const Proposals& other);
};

// Данные одного вызова. Снимки, расписания и геометрия в статистику не копируются.
struct TrafficReview {
    std::optional<Duration> core_time;
    SearchMetrics search;
    Proposals proposals;
};

[[nodiscard]] TrafficReview summarize(const traffic_planning_core::PlanningResult& result,
                                      std::optional<Duration> core_time);

struct Workload {
    JobMetrics traffic;
    JobMetrics validation;
    JobMetrics replacement;
    JobMetrics assignment;
    SearchMetrics search;
    Proposals proposals;
    std::uint64_t outdated_proposals{};
    std::uint64_t revalidated{};
    std::uint64_t deferred{};
};

struct PlanningMetrics {
    Observations observations;
    Workload workload;
};

} // namespace fleet_control::planning::metrics
