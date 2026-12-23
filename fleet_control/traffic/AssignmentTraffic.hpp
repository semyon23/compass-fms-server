#ifndef FLEETMANAGERSYSTEM_ASSIGNMENTTRAFFIC_HPP
#define FLEETMANAGERSYSTEM_ASSIGNMENTTRAFFIC_HPP

#pragma once

#include "routing/Router.hpp"
#include "traffic/FixedRouteGate.hpp"
#include "traffic/PointPassage.hpp"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace traffic {

    // Снимок ресурсов и ожидаемых зависимостей для одного прохода назначения.
    // Резервы выдаёт штатный FixedRouteGate, здесь выбирается только маршрут.
    class AssignmentTraffic {
    public:
        AssignmentTraffic(const Graph& graph, std::span<const TrafficOccupant> occupants,
                          const std::map<std::string, ProtectedRoute>& held,
                          const DetourTiming* timing = nullptr);

        // Прогноз и оценка выезда используют один и тот же State каждого робота.
        DetourObservation observation(const std::string& robot) const;

        // Проверяет путь за выданной границей, пока робот ещё может ехать к ней.
        void note_intent(std::string_view robot, const routing::Route& path, std::size_t released);

        std::optional<routing::Route> route(
            routing::Router& router, std::string_view robot, std::uint32_t from,
            std::span<const std::uint32_t> targets) const;

        struct Assessment {
            routing::Route route;
            std::optional<double> seconds; // Пусто, пока время освобождения неизвестно.
            bool clear = false;           // Весь выбранный путь свободен по снимку.
        };

        // clear_only ищет путь по текущим резервам без ожидания их освобождения.
        std::optional<Assessment> assess(
            routing::Router& router, std::string_view robot, std::uint32_t from,
            std::span<const std::uint32_t> targets, bool clear_only = false) const;

    private:
        RobotId register_robot(const std::string& robot);

        std::map<std::string, DetourObservation> observations_;
        BaseGuard guard_;
        std::optional<PointPassage> geometry_;
        bool valid_ = true;
        std::map<std::string, RobotId, std::less<>> robots_;
        std::map<RobotId, std::vector<RobotId>> waiters_;
        const TrafficForecast* forecast_ = nullptr;
        std::optional<ReservationTable> table_;
    };

}  // namespace traffic

#endif //FLEETMANAGERSYSTEM_ASSIGNMENTTRAFFIC_HPP
