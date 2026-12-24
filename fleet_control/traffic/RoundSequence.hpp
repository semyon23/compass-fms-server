#pragma once

#include <cstddef>

namespace traffic {

enum class RoundResult { Complete, Full };

// Каждый этап видит выдачи предыдущего. После последней свободной
// выдачи нельзя продолжать расчёт по тому же снимку.
template<class Round>
[[nodiscard]] RoundResult run_round(Round& round, std::size_t candidates) {
    round.resume();
    if (round.full()) return RoundResult::Full;

    round.link();
    for (std::size_t i = 0; i < candidates; ++i) {
        round.plan(i);
        if (round.full()) return RoundResult::Full;
    }

    round.rank();
    if (round.full()) return RoundResult::Full;
    round.resolve();
    return RoundResult::Complete;
}

} // namespace traffic
