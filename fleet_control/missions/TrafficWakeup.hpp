#pragma once

#include <algorithm>
#include <chrono>
#include <map>
#include <string>

namespace traffic {

// Сохраняет сроки до пробуждения. Сам таймер принадлежит MissionRunner.
class TrafficWakeup {
public:
    using Time = std::chrono::steady_clock::time_point;
    static constexpr auto interval = std::chrono::milliseconds(200);

    void watch(const std::string& robot, Time until) {
        auto [it, added] = deadlines_.try_emplace(robot, until);
        if (!added) it->second = std::min(it->second, until);
    }

    bool watches(const std::string& robot) const { return deadlines_.contains(robot); }

    Time next(Time now) const {
        auto wake = now + interval;
        for (const auto& [robot, until] : deadlines_) wake = std::min(wake, until);
        return wake;
    }

    // Во время ожидания новый State ещё может разбудить таймер раньше срока.
    void clear() { deadlines_.clear(); }

private:
    std::map<std::string, Time> deadlines_;
};

} // namespace traffic
