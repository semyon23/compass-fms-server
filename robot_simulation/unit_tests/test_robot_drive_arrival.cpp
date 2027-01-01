#include "include/motion/RobotDriveController.hpp"

#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <numbers>
#include <optional>
#include <string>
#include <vector>

namespace {
void drive_to_stop(RobotDriveController& drive) {
    // Шаг симулятора 100 мс. Если робот зависнет, тест всё равно закончится.
    for (int tick = 0; tick < 400 && !drive.path_finished(); ++tick)
        drive.update_position(0.1);
}
} // namespace

TEST_CASE("simulator: first idle tick preserves the configured pose without initializePosition", "[simulator-arrival]") {
    const InitialStateConfig initial{.x = 47.63637475013731, .y = -20.9464141368866, .theta = 0.12};
    RobotDriveController drive(MotionConfig{}, initial);
    drive.update_position(.1);
    CHECK(drive.x() == initial.x);
    CHECK(drive.y() == initial.y);
    CHECK(std::abs(drive.theta() - initial.theta) < 1e-12);
    CHECK_FALSE(drive.is_moving());
}

TEST_CASE("simulator: reaches n024 from the stalled pose", "[simulator-arrival]") {
    const MotionConfig config;
    RobotDriveController drive(config);
    std::vector<std::string> reached;
    drive.set_on_node_reached([&](const std::string& node) { reached.push_back(node); });

    // Поза из лога WSL: до n024 ещё 4,8 см, цель почти сбоку от робота.
    constexpr double x = 43.35758996009827;
    constexpr double y = -4.380829954147345;
    constexpr double theta = -std::numbers::pi / 2.0;
    drive.set_pose(43.34951027276478, -4.333572887797551, -2.9722568772675713);
    drive.set_target(x, y, theta, "n024");
    drive.update_position(0.1);
    REQUIRE(reached.empty());
    REQUIRE(drive.omega() > 0.0);

    drive_to_stop(drive);

    REQUIRE(drive.path_finished());
    REQUIRE(std::hypot(drive.x() - x, drive.y() - y) <= config.lin_tol);
    REQUIRE(std::abs(RobotDriveController::normalize_angle(drive.theta() - theta)) <= config.ang_tol);
    REQUIRE_FALSE(drive.is_moving());
    drive.update_position(0.1);
    REQUIRE(reached == std::vector<std::string>{"n024"});
}

TEST_CASE("simulator: a close target behind the robot still needs approach", "[simulator-arrival]") {
    const MotionConfig config;
    RobotDriveController drive(config);
    std::vector<std::string> reached;
    drive.set_on_node_reached([&](const std::string& node) { reached.push_back(node); });

    // Цель сзади в 4 см. Это вне допуска, хотя старая проверка считала её пройденной.
    drive.set_pose(0.0, 0.0, 0.0);
    drive.set_target(-0.04, 0.0, std::nullopt, "goal");
    drive.update_position(0.1);
    REQUIRE(reached.empty());

    drive_to_stop(drive);

    REQUIRE(drive.path_finished());
    REQUIRE(std::hypot(drive.x() + 0.04, drive.y()) <= config.lin_tol);
    REQUIRE_FALSE(drive.is_moving());
    REQUIRE(reached == std::vector<std::string>{"goal"});
}

TEST_CASE("simulator: brakes at n007 without turning back", "[simulator-arrival][simulator-braking]") {
    const MotionConfig config;
    RobotDriveController drive(config);
    std::vector<std::string> reached;
    drive.set_on_node_reached([&](const std::string& node) { reached.push_back(node); });

    // Координаты складской карты. n018 проезжаем, n007 — край разрешения.
    // На n007 нет заданной ориентации.
    constexpr double start_x = 23.288136810684207;
    constexpr double start_y = -14.96271773796082;
    constexpr double via_x = 23.547860956192018;
    constexpr double via_y = -17.46590418815613;
    constexpr double stop_x = 23.359386810684207;
    constexpr double stop_y = -21.21256773796082;
    drive.set_pose(start_x, start_y, std::atan2(via_y - start_y, via_x - start_x));
    drive.set_path({{via_x, via_y, "n018", false, std::nullopt},
                    {stop_x, stop_y, "n007", true, std::nullopt}});

    double rotation = 0.0;
    bool final_approach = false;
    for (int tick = 0; tick < 400 && !drive.path_finished(); ++tick) {
        final_approach |= std::hypot(drive.x() - stop_x, drive.y() - stop_y) <= 0.25;
        const double heading = drive.theta();
        drive.update_position(0.1);
        if (final_approach)
            rotation += std::abs(RobotDriveController::normalize_angle(drive.theta() - heading));
    }

    REQUIRE(drive.path_finished());
    REQUIRE(reached == std::vector<std::string>{"n018", "n007"});
    CHECK(std::hypot(drive.x() - stop_x, drive.y() - stop_y) <= config.lin_tol);
    CHECK_FALSE(drive.is_moving());
    REQUIRE(final_approach);
    // Допускаем небольшую коррекцию курса, ловим разворот после перелёта.
    CHECK(rotation < std::numbers::pi / 12.0);
}
