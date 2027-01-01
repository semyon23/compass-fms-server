#pragma once

#include "missions/Mission.hpp"

namespace visits {

// Splitting is done once for a new request. Both parts retain the same public visit index.
void prepare(Mission& mission);
[[nodiscard]] bool has_exchange(const Mission& mission);
[[nodiscard]] std::size_t index(const Mission& mission, std::size_t step);
[[nodiscard]] Mission display(const Mission& mission);
[[nodiscard]] std::string exchange_error(const MissionStep& step);

} // namespace visits
