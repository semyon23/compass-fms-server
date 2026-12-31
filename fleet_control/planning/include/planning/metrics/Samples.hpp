#pragma once

#include <algorithm>
#include <cstdint>

namespace fleet_control::planning::metrics {

// Храним сводку за время жизни карты. Среднее вычисляется по total и count.
template<class Value>
struct Samples {
    std::uint64_t count{};
    Value total{};
    Value minimum{};
    Value maximum{};
    Value last{};

    void add(Value value) { merge({1, value, value, value, value}); }

    void merge(const Samples& other) {
        if (!other.count) return;
        minimum = count ? std::min(minimum, other.minimum) : other.minimum;
        maximum = count ? std::max(maximum, other.maximum) : other.maximum;
        count += other.count;
        total += other.total;
        last = other.last;
    }
};

} // namespace fleet_control::planning::metrics
