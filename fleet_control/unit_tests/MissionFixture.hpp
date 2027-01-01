#pragma once

#include "missions/Mission.hpp"

#include <utility>

namespace mission_fixture {

inline Mission request(std::string id = "m1", std::uint32_t priority = 1, std::int64_t created = 1000) {
    Mission job;
    job.id = std::move(id);
    job.name = "Transfer";
    job.map_id = "floor";
    job.priority = priority;
    job.created_at_ms = job.updated_at_ms = created;
    job.steps = {{"A"}, {"B"}};
    job.step_states.resize(2);
    return job;
}

} // namespace mission_fixture
