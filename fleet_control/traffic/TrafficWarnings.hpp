#pragma once

#include "alarms/TrafficWarning.hpp"

#include <cstdint>
#include <format>
#include <string>
#include <string_view>
#include <vector>

namespace traffic {

using TrafficWarning = fleet_control::alarms::TrafficWarning;

// Снимок для AlarmEngine. Запись с raise=false сохраняет уже открытое предупреждение.
// Отсутствие записи означает, что причина исчезла.
class TrafficWarnings {
public:
    struct Wait {
        const std::string& mission;
        const std::string& robot;
        std::string_view node;
        std::string_view reason;
        std::uint64_t wait_ms;
        bool cyclic;
        bool blocker_stopped;
        bool blocker_busy;
        bool issued;
    };

    void observe(const Wait& wait) {
        if (wait.issued) return;
        const bool parked = wait.blocker_stopped && !wait.blocker_busy;
        using Milliseconds = std::chrono::duration<std::uint64_t, std::milli>;
        const bool raise = fleet_control::alarms::warn_after(Milliseconds{wait.wait_ms}, wait.cyclic, parked);
        warnings_.push_back({wait.mission, wait.robot,
            std::format("{} at {}: {}{}", wait.robot, wait.node,
                        wait.cyclic ? "mutual wait; " : "", wait.reason), raise});
    }

    const std::vector<TrafficWarning>& entries() const { return warnings_; }

private:
    std::vector<TrafficWarning> warnings_;
};

} // namespace traffic
