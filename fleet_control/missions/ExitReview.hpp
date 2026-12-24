#pragma once

#include "missions/ExitConfirmation.hpp"
#include "missions/Mission.hpp"

#include <functional>
#include <map>
#include <string_view>

namespace traffic {

// Сверяем одно сохранённое ожидание. Ссылки действуют только в текущем проходе.
struct ExitReview {
    using Result = ExitConfirmation::Result;
    const ProtectedRoute& waiting;
    std::string_view map_id;
    std::uint32_t revision;
    bool at_boundary;
    std::uint64_t epoch;
    std::int64_t now_ms;
    ExitConfirmation::Clock::time_point tick;

    struct Peer {
        const Mission* mission{};
        const ProtectedRoute* base{};
        const fms::v1::RobotStatus* state{};
        const fms::v1::MoveProgress* progress{}; // Только текущий сеанс dispatch.
        const ExtensionCommand* command{};
        std::uint32_t attempt{};
    };

    // Проверки места ожидания и выезда выполняем только на соответствующей ветви.
    [[nodiscard]] Result check(const ExitConfirmation&, const Peer&,
                               const std::function<bool(std::uint32_t)>& can_wait,
                               const std::function<bool(const ProtectedRoute&)>& clear_after) const;

    // Передаём результат в выбор пути. Сам резерв здесь не меняется.
    [[nodiscard]] static Result apply(const ExitConfirmation&, Result, const ProtectedRoute* peer,
                                      const std::string& mission, std::map<std::string, DetourWait>& waits);
};

} // namespace traffic
