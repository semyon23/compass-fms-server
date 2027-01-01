#pragma once

#include <cstdint>
#include <optional>
#include <string>

namespace traffic {

    struct ObservedTrafficPose {
        double x;
        double y;
        std::string order;
        std::uint32_t sequence;
        bool operator==(const ObservedTrafficPose&) const = default;
    };

    // Входы должны описывать ВСЕХ зарегистрированных роботов.
    // Робот без известной карты блокирует выдачу на всех картах.
    struct TrafficOccupant {
        std::string robot;
        std::string map;
        std::string node;
        bool stationary = false;
        bool has_mission = false;
        // 0 сохраняет модель точки в алгоритмических тестах. В живом парке
        // неизвестный габарит передаётся как nullopt и закрывает допуск.
        std::optional<double> radius = 0.0;
        std::optional<ObservedTrafficPose> pose;
        bool operator==(const TrafficOccupant&) const = default;
    };

} // namespace traffic
