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
    explicit Trial(const Traffic& traffic);
    std::optional<Obstacle> check(const std::string& id, const ReservationSpace& space) const;
    void include(const Participant& robot, std::size_t through);

private:
    struct Claim {
        const std::string& owner;
        const ReservationSpace& space;
        double minimum;
    };
    const Traffic& traffic_;
    std::vector<Claim> live_;
    std::vector<Claim> proposed_;

    double minimum_gap(const ReservationSpace& space) const;
    bool too_close(const Claim& a, const Claim& b) const;
};

} // namespace traffic_planning_core::flow
