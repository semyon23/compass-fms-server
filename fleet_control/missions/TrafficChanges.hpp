#pragma once

#include <cstddef>
#include <cstdint>
#include <string_view>

namespace fms::v1 { class RobotStatus; class MoveProgress; }

namespace traffic {

// Выбираем момент пересчёта. Разрешение проезда по-прежнему проверяет BaseAdmission.
struct TrafficChanges {
    enum class Robot { Same, Context, Move };

    static Robot robot(const fms::v1::RobotStatus* before, const fms::v1::RobotStatus& after,
                       std::int64_t now_ms);
    static bool progress(const fms::v1::MoveProgress& before, const fms::v1::MoveProgress& after);

    // Статус робота и прогресс миссии могут прийти в любом порядке.
    struct Step {
        std::string_view instance, robot, mission;
        std::size_t index;
        std::uint32_t attempt;
        const fms::v1::MoveProgress& move;
        bool sending{};
        // Только для повторной сверки. Положение подтверждает matches().
        bool same_order(const fms::v1::RobotStatus& state, std::string_view robot_instance,
                        std::int64_t now_ms) const;
        bool matches(const fms::v1::RobotStatus& state, std::string_view robot_instance,
                     std::int64_t now_ms) const;
    };
};

} // namespace traffic
