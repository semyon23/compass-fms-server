#pragma once

#include <chrono>
#include <string>

namespace fleet_control::alarms {

struct TrafficWarning {
    std::string mission;
    std::string robot;
    std::string detail;
    bool raise;
};

template<class Rep>
constexpr bool warn_after(std::chrono::duration<Rep, std::milli> wait, bool cyclic, bool idle_blocker) {
    return wait >= std::chrono::seconds{10} && (cyclic || idle_blocker);
}

} // namespace fleet_control::alarms
