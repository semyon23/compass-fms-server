#pragma once

#include "traffic/GrantTiming.hpp"

#include <array>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace traffic {

// Состояние очереди после обычных выдач. Индексы действуют только в этом проходе.
struct WaitEdge {
    std::string_view robot;
    std::string_view blocker;
    std::string_view map;
    bool can_replace_tail;
    bool opposing_stop;
    bool handled;  // Уже выдана base или сохранена очерёдность встречи.
};

struct DeadlockPair {
    std::array<std::size_t, 2> index;
    bool check_next_goal;
};

struct DeadlockReview {
    std::vector<bool> cyclic;
    std::optional<DeadlockPair> pair;
};

// Между проходами храним только срок следующей попытки для каждой пары.
class DeadlockPlanner {
public:
    [[nodiscard]] DeadlockReview review(std::span<const WaitEdge> waits, GrantTime now);

private:
    std::map<std::pair<std::string, std::string>, GrantTime> retry_;
};

} // namespace traffic
