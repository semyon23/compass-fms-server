#pragma once

#include <cstddef>
#include <functional>

namespace mission_planning_core {

// Внутренний сигнал прерывает вложенный поиск. На границе расчёта его переводим в результат.
struct TimeLimitReached {};

class TimeBudget {
public:
    TimeBudget() = default;
    explicit TimeBudget(const std::function<bool()>& expired) : expired_(expired ? &expired : nullptr) {}

    TimeBudget(const std::function<bool()>&&) = delete;

    [[nodiscard]] bool expired() const { return expired_ && (*expired_)(); }

    void check() const {
        if (expired()) throw TimeLimitReached{};
    }

    // Не опрашиваем внешние часы для каждой дуги или каждой оценки.
    void check_periodically(std::size_t index) const {
        if (index % 64 == 0) check();
    }

private:
    const std::function<bool()>* expired_{};
};

} // namespace mission_planning_core
