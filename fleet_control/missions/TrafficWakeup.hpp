#pragma once

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <map>
#include <string>
#include <utility>

namespace traffic {

// Обработчики и traffic_loop работают в одном io_context на одном потоке.
// Здесь нет ссылок на планы, корутины и сообщения dispatch.
class TrafficWakeup {
public:
    using Time = std::chrono::steady_clock::time_point;
    static constexpr auto interval = std::chrono::milliseconds(200);
    enum class Cause { State, Progress, Command, Context, Capacity };

    struct Batch {
        Cause first{};
        Time received{};
        std::size_t count{};
        bool periodic{};
        bool early{}; // прервали ожидание до ближайшего штатного срока
    };

    // Только первое изменение отменяет ожидание. Если таймер уже сработал,
    // пакет всё равно попадёт в begin(). Во время расчёта копим следующий.
    bool notify(Cause cause, Time now) {
        if (pending_.count++ != 0) return false;
        pending_.first = cause;
        pending_.received = now;
        return armed_;
    }

    void watch(const std::string& robot, Time until) {
        auto [it, added] = deadlines_.try_emplace(robot, until);
        if (!added) it->second = std::min(it->second, until);
    }

    bool watches(const std::string& robot) const { return deadlines_.contains(robot); }

    Time next(Time now) const {
        auto wake = std::min(periodic_, now + interval);
        for (const auto& [robot, until] : deadlines_) wake = std::min(wake, until);
        return wake;
    }

    // При заполнении прохода новый снимок нужен сразу. Даже в этом случае
    // async_wait отдаёт управление другим обработчикам io_context.
    Time arm(Time now) {
        armed_ = true;
        periodic_ = std::min(periodic_, now + interval);
        due_ = next(now);
        return pending_.count ? now : due_;
    }

    Batch begin(Time now) {
        armed_ = false;
        auto batch = std::exchange(pending_, {});
        batch.periodic = due_ == periodic_;
        batch.early = batch.count && now < due_;
        // Частые события не сдвигают срок проверки соседнего робота.
        if (now >= periodic_) periodic_ = Time::max();
        if (!batch.early) clear();
        return batch;
    }

    void clear() { deadlines_.clear(); }

private:
    Batch pending_;
    bool armed_{};
    Time periodic_ = Time::max(), due_{};
    std::map<std::string, Time> deadlines_;
};

} // namespace traffic
