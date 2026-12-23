#pragma once

#include <chrono>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <utility>

// Один исполнитель. На миссию приходится не более одного срока отправки.
// Работает с идентификаторами; командой и её резервом управляет BaseManager.
class ExtensionSchedule {
public:
    using Clock = std::chrono::steady_clock;
    using Time = Clock::time_point;

    ExtensionSchedule() = default;
    ExtensionSchedule(const ExtensionSchedule&) = delete;
    ExtensionSchedule& operator=(const ExtensionSchedule&) = delete;

    // Новое событие может ускорить отправку. Поздний повтор не отодвигает
    // команду, которая уже стоит в очереди на более ранний срок.
    bool schedule(const std::string& mission, Time due) {
        const auto found = by_mission_.find(mission);
        if (found != by_mission_.end()) {
            if (found->second->first <= due) return false;
            auto entry = deadlines_.extract(found->second);
            entry.key() = due;
            found->second = deadlines_.insert(std::move(entry));
            return true;
        }

        const auto entry = deadlines_.emplace(due, mission);
        try {
            by_mission_.emplace(mission, entry);
        } catch (...) {
            deadlines_.erase(entry);
            throw;
        }
        return true;
    }

    void cancel(std::string_view mission) {
        const auto found = by_mission_.find(mission);
        if (found == by_mission_.end()) return;
        deadlines_.erase(found->second);
        by_mission_.erase(found);
    }

    Time next_due() const {
        return deadlines_.empty() ? Time::max() : deadlines_.begin()->first;
    }

    std::optional<std::string> take_ready(Time now) {
        if (deadlines_.empty() || deadlines_.begin()->first > now) return std::nullopt;
        auto entry = deadlines_.extract(deadlines_.begin());
        by_mission_.erase(entry.mapped());
        return std::move(entry.mapped());
    }

private:
    using Deadlines = std::multimap<Time, std::string>;
    Deadlines deadlines_;
    std::map<std::string, Deadlines::iterator, std::less<>> by_mission_;
};
