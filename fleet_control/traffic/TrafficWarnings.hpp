#pragma once

#include <cstdint>
#include <format>
#include <string>
#include <string_view>
#include <vector>

namespace traffic {

struct TrafficWarning {
    std::string mission;
    std::string robot;
    std::string detail;
    bool raise;
};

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
        constexpr std::uint64_t warning_after_ms = 10'000;
        const bool parked = wait.blocker_stopped && !wait.blocker_busy;
        const bool raise = wait.wait_ms >= warning_after_ms && (parked || wait.cyclic);
        warnings_.push_back({wait.mission, wait.robot,
            std::format("{} at {}: {}{}", wait.robot, wait.node,
                        wait.cyclic ? "mutual wait; " : "", wait.reason), raise});
    }

    const std::vector<TrafficWarning>& entries() const { return warnings_; }

private:
    std::vector<TrafficWarning> warnings_;
};

} // namespace traffic
