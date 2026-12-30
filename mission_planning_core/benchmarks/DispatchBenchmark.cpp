#include "DispatchBatch.hpp"

#include <algorithm>
#include <charconv>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string_view>
#include <vector>

namespace {

using namespace test_fleet;
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Milliseconds = std::chrono::duration<double, std::milli>;

constexpr auto cycle_limit = 50ms;
constexpr int max_cycles = 30;

enum class Mode { Ready, Refine, Resume, Restart, PrepareOnce };

struct Sample {
    double total_ms{};
    double prepare_ms{};
    double assign_ms{};
    std::vector<double> cycles;
    std::size_t calls{};
    std::size_t refined{};
    bool complete{};
};

void verify(const AssignmentResult& actual, const AssignmentResult& reference) {
    if (actual.source != reference.source || actual.status != AssignmentStatus::Complete ||
        actual.assignments.size() != reference.assignments.size() || actual.waiting.size() != reference.waiting.size())
        throw std::logic_error("Unexpected assignment result");
    for (std::size_t i = 0; i < reference.assignments.size(); ++i) {
        const auto& a = actual.assignments[i];
        const auto& b = reference.assignments[i];
        if (a.candidate != b.candidate || a.approach.time != b.approach.time ||
            a.approach.empty_distance_m != b.approach.empty_distance_m)
            throw std::logic_error("Assignment differs from the verified matrix");
    }
    for (std::size_t i = 0; i < reference.waiting.size(); ++i) {
        const auto& a = actual.waiting[i];
        const auto& b = reference.waiting[i];
        if (a.mission_id != b.mission_id || a.reason != b.reason)
            throw std::logic_error("Waiting queue differs from the verified matrix");
    }
}

struct Search {
    std::vector<PairEstimate> estimates;
    AssignmentCheckpoint saved;
    Sample sample;
    bool prepared{};
};

bool prepare(const DispatchBatch& batch, const PlanningOptions& options, Search& search) {
    const auto start = Clock::now();
    const auto candidates = MissionPlanner{}.prepare_candidates(batch.snapshot, options);
    search.sample.prepare_ms += Milliseconds(Clock::now() - start).count();
    if (!candidates) {
        if (candidates.error() != PlanningError::TimeLimit) throw std::logic_error("Preparation failed");
        return false;
    }
    if (candidates->candidates.size() != search.estimates.size())
        throw std::logic_error("Unexpected number of eligible pairs");
    return true;
}

std::optional<AssignmentResult> run_cycle(const DispatchBatch& batch, Mode mode, Search& search,
                                          Clock::time_point start) {
    PlanningOptions options;
    if (mode != Mode::Ready && mode != Mode::Refine)
        options.time_limit_reached = [start] { return Clock::now() - start >= cycle_limit; };

    // В PrepareOnce пропускаем только повторный внешний вызов. Сам assign проверяет допуск всегда.
    if (mode != Mode::PrepareOnce || !search.prepared)
        search.prepared = prepare(batch, options, search);
    if (!search.prepared) return std::nullopt;

    auto& sample = search.sample;
    for (;;) {
        const auto before = Clock::now();
        auto result = MissionPlanner{}.assign(batch.snapshot, search.estimates, options, search.saved).value();
        sample.assign_ms += Milliseconds(Clock::now() - before).count();
        ++sample.calls;
        if (result.status == AssignmentStatus::Complete) return result;
        if (result.status == AssignmentStatus::NeedsEstimates && options.time_limit_reached &&
            options.time_limit_reached())
            result = std::move(result).finish_at_time_limit();
        if (result.status == AssignmentStatus::Partial) {
            // Во всех сценариях заявки связаны общими роботами.
            if (!options.time_limit_reached || !result.assignments.empty() ||
                result.waiting.size() != batch.snapshot.missions.size())
                throw std::logic_error("Unexpected partial result");
            if (mode != Mode::Restart && result.checkpoint) search.saved = std::move(result.checkpoint);
            return std::nullopt;
        }
        search.saved.reset();
        batch.refine(search.estimates, result);
        sample.refined += result.estimates_needed.size();
        if (options.time_limit_reached && options.time_limit_reached()) return std::nullopt;
    }
}

Sample measure(const DispatchBatch& batch, const AssignmentResult& reference, Mode mode) {
    Search search{mode == Mode::Ready ? batch.verified : batch.bounds, {}, {}};
    auto& sample = search.sample;
    for (int i = 0; i < max_cycles && !sample.complete; ++i) {
        const auto start = Clock::now();
        const auto result = run_cycle(batch, mode, search, start);
        const auto duration = Milliseconds(Clock::now() - start).count();
        sample.cycles.push_back(duration);
        sample.total_ms += duration;
        if (result) {
            verify(*result, reference);
            sample.complete = true;
        }
    }
    return std::move(search.sample);
}

// Ближайший ранг вверх. Для 20 измерений p95 соответствует 19-му значению.
double percentile(std::vector<double> values, std::size_t percent) {
    if (values.empty()) return -1;
    std::ranges::sort(values);
    return values[(values.size() * percent + 99) / 100 - 1];
}

void report(std::string_view scenario, std::string_view mode, const std::vector<Sample>& samples) {
    std::vector<double> totals, preparations, selections, cycles, calls, counts, refined;
    for (const auto& sample : samples) {
        cycles.insert(cycles.end(), sample.cycles.begin(), sample.cycles.end());
        if (!sample.complete) continue;
        totals.push_back(sample.total_ms);
        preparations.push_back(sample.prepare_ms);
        selections.push_back(sample.assign_ms);
        counts.push_back(sample.cycles.size());
        calls.push_back(sample.calls);
        refined.push_back(sample.refined);
    }
    const auto over = std::ranges::count_if(cycles, [](double ms) { return ms > cycle_limit.count(); });
    std::cout << scenario << ',' << mode << ',' << totals.size() << ',' << samples.size()
              << ',' << percentile(totals, 50) << ',' << percentile(totals, 95)
              << ',' << percentile(preparations, 50) << ',' << percentile(selections, 50)
              << ',' << percentile(calls, 50) << ',' << percentile(refined, 50)
              << ',' << percentile(counts, 50) << ',' << percentile(counts, 100)
              << ',' << cycles.size() << ',' << over << ',' << percentile(cycles, 95)
              << ',' << percentile(cycles, 100) << '\n';
}

void benchmark(std::string_view name, const DispatchBatch& batch, int runs) {
    const auto reference = MissionPlanner{}.assign(batch.snapshot, batch.verified).value();
    if (reference.status != AssignmentStatus::Complete || reference.assignments.empty())
        throw std::logic_error("Missing reference assignment");
    struct Series {
        Mode mode;
        std::string_view label;
        std::vector<Sample> samples;
    };
    std::vector<Series> series{{Mode::Ready, "ready", {}}, {Mode::Refine, "refine", {}},
                               {Mode::Resume, "resume50", {}}};
    if (batch.bounds.size() == 5000) {
        series.push_back({Mode::Restart, "restart50", {}});
        series.push_back({Mode::PrepareOnce, "prepare_once50", {}});
    }
    // Меняем стартовый режим в каждом раунде, чтобы один вариант не получал всю холодную серию.
    for (int i = 0; i < runs; ++i) {
        for (std::size_t j = 0; j < series.size(); ++j) {
            auto& current = series[(i + j) % series.size()];
            current.samples.push_back(measure(batch, reference, current.mode));
        }
    }
    for (const auto& current : series) report(name, current.label, current.samples);
}

int repetitions(std::string_view text) {
    int count{};
    const auto end = text.data() + text.size();
    const auto [pos, error] = std::from_chars(text.data(), end, count);
    if (error != std::errc{} || pos != end || count < 1)
        throw std::invalid_argument("Expected a positive repetition count");
    return count;
}

} // namespace

int main(int argc, char** argv) try {
    if (argc > 2) throw std::invalid_argument("Usage: mission_planning_core_benchmark [runs]");
    const int runs = argc == 2 ? repetitions(argv[1]) : 20;
    std::cout << std::fixed << std::setprecision(3)
              << "scenario,mode,completed,runs,total_p50_ms,total_p95_ms,prepare_p50_ms,assign_p50_ms,"
                 "calls_p50,refined_p50,cycles_p50,cycles_max,cycles_total,over50,cycle_p95_ms,cycle_max_ms\n";
    benchmark("single", DispatchBatch(1, 100, 100), runs);
    benchmark("one_free", DispatchBatch(50, 100, 1), runs);
    benchmark("20x30", DispatchBatch(20, 30, 30), runs);
    benchmark("50x100", DispatchBatch(50, 100, 100), runs);
} catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
}
