#pragma once

#include "coordination/flow/Traffic.hpp"

namespace traffic_planning_core::flow {

struct Obstacle {
    FlowReason reason;
    std::optional<std::string> owner{};
};

// Хранит ссылки на неизменяемые области снимка. Продления добавляются без снятия прежних прав.
class Trial {
public:
    explicit Trial(const Traffic& traffic) : traffic_(traffic) {}
    std::optional<Obstacle> check(const std::string& id, const ReservationSpace& space) const;
    void include(const Participant& robot, std::size_t through);
    bool affects_extension(const Participant& robot) const;

private:
    struct Claim {
        const std::string& owner;
        const ReservationSpace& space;
    };
    const Traffic& traffic_;
    std::vector<Claim> proposed_;
};

} // namespace traffic_planning_core::flow
