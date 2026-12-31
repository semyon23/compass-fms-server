#include "planning/metrics/Observations.hpp"

namespace fleet_control::planning::metrics {

void ObservationTracker::received(std::optional<snapshots::Change> change, Time arrival) {
    auto& states = totals_.states;
    ++states.received;
    if (!change) {
        ++states.rejected;
        return;
    }
    using enum snapshots::Change;
    switch (*change) {
    case Duplicate: ++states.duplicates; return;
    case OutOfOrder: ++states.out_of_order; return;
    case Refreshed: ++states.refreshed; return;
    case Updated: ++states.updated; break;
    }
    if (!states.pending) first_ = arrival;
    last_ = arrival;
    offsets_ += arrival - first_;
    ++states.pending;
}

void ObservationTracker::applied(Time now) {
    auto& states = totals_.states;
    if (!states.pending || now < last_) return;
    // Для N сообщений сумма задержек равна N * (now - first) минус сумма смещений от first.
    const auto longest = now - first_;
    const auto shortest = now - last_;
    const auto total = longest * static_cast<Time::rep>(states.pending) - offsets_;
    states.state_to_decision.merge({states.pending, total, shortest, longest, shortest});
    states.pending = 0;
    offsets_ = {};
}

void ObservationTracker::replaced() {
    auto& states = totals_.states;
    states.superseded += states.pending;
    states.pending = 0;
    offsets_ = {};
}

void BaseWait::observe(WaitMetrics& metrics, const snapshots::Observation& seen, snapshots::Milliseconds arrival,
                       snapshots::Milliseconds timeout) {
    // Продолжение связи могло прийти раньше срабатывания таймера карты.
    if (since_ && arrival - last_observed_ > timeout) interrupt(metrics);
    last_observed_ = seen.observed_at;
    last_sequence_ = seen.sequence;
    const auto& facts = seen.state.facts;
    eligible_ = arrival - last_observed_ <= timeout && !facts.interrupted && !facts.operating && !facts.charging;
    if (!eligible_) interrupt(metrics);
}

void BaseWait::confirm(WaitMetrics& metrics, std::size_t end, bool waiting) {
    if (!eligible_) return;
    if (since_ && end > end_) {
        if (last_sequence_ <= initial_sequence_) return;
        metrics.until_extension.add(last_observed_ - *since_);
        --metrics.active;
        since_.reset();
    }
    if (!waiting) {
        interrupt(metrics);
        return;
    }
    if (since_) return;
    since_ = last_observed_;
    initial_sequence_ = last_sequence_;
    end_ = end;
    ++metrics.started;
    ++metrics.active;
}

void BaseWait::interrupt(WaitMetrics& metrics) {
    if (!since_) return;
    since_.reset();
    --metrics.active;
    ++metrics.interrupted;
}

} // namespace fleet_control::planning::metrics
