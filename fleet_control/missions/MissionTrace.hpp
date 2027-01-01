#pragma once

#include "missions/Mission.hpp"

namespace mission_trace {

void enqueue(Mission& job, std::int64_t now);
void refresh_wait(Mission& job, std::int64_t now);
void transition(const Mission& before, Mission& job, std::int64_t now);
void wait(Mission& job, std::string reason, std::int64_t now, std::string id = {});
std::vector<MissionEvent> history(const Mission* before, const Mission& job, const std::string& why);

} // namespace mission_trace
