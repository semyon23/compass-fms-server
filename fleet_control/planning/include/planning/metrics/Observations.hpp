#pragma once

#include "planning/metrics/Samples.hpp"
#include "planning/snapshots/ObservationHistory.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>

namespace fleet_control::planning::metrics {

struct StateMetrics {
    std::uint64_t received{};
    std::uint64_t updated{};
    std::uint64_t refreshed{};
    std::uint64_t duplicates{};
    std::uint64_t out_of_order{};
    std::uint64_t rejected{};
    std::uint64_t pending{};
    std::uint64_t superseded{};
    Samples<snapshots::Milliseconds> state_to_decision{};
};

struct WaitMetrics {
    std::uint64_t started{};
    std::uint64_t active{};
    std::uint64_t interrupted{};
    Samples<snapshots::Milliseconds> until_extension{};
};

struct Observations {
    StateMetrics states;
    WaitMetrics waits;
};

class ObservationTracker {
public:
    using Time = snapshots::Milliseconds;
    void received(std::optional<snapshots::Change> change, Time arrival);
    void applied(Time now);
    void replaced();
    [[nodiscard]] const Observations& totals() const { return totals_; }
    [[nodiscard]] WaitMetrics& waits() { return totals_.waits; }

private:
    Observations totals_;
    Time first_{};
    Time last_{};
    Time offsets_{};
};

// Один эпизод на робота. Предложение продлить путь не завершает ожидание.
class BaseWait {
public:
    [[nodiscard]] bool active() const { return since_.has_value(); }
    [[nodiscard]] auto since() const { return since_; }
    void observe(WaitMetrics& metrics, const snapshots::Observation& seen, snapshots::Milliseconds arrival,
                 snapshots::Milliseconds timeout);
    void confirm(WaitMetrics& metrics, std::size_t end, bool waiting);
    void interrupt(WaitMetrics& metrics);

private:
    snapshots::Milliseconds last_observed_{};
    std::uint64_t last_sequence_{};
    bool eligible_{};
    std::optional<snapshots::Milliseconds> since_;
    std::uint64_t initial_sequence_{};
    std::size_t end_{};
};

} // namespace fleet_control::planning::metrics
