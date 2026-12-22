#ifndef FLEETMANAGERSYSTEM_MISSIONASSIGNER_HPP
#define FLEETMANAGERSYSTEM_MISSIONASSIGNER_HPP

#pragma once

#include <boost/asio/awaitable.hpp>
#include <boost/asio/io_context.hpp>
#include <boost/asio/steady_timer.hpp>
#include <chrono>
#include <functional>
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <boost/asio/experimental/channel.hpp>
#include "assignment/StartForecast.hpp"
#include "fleet/AvailabilityTracker.hpp"
#include "maps/MapStore.hpp"
#include "missions/MissionStore.hpp"
#include "missions/MissionRunner.hpp"

// Назначение миссий из очереди. В штатном режиме сравнивает время до первого
// шага у нескольких готовых миссий одного приоритета. Прогноз финиша
// используется только при сравнении. Назначение требует подтверждённого IDLE.
// Запускается по событиям (wake) и страховочно раз в 5 с.
class MissionAssigner {
public:
    MissionAssigner(asio::io_context& io_context, MissionStore& missions, AvailabilityTracker& availability,
                MapStore& maps, MissionRunner& runner);

    void start();
    void stop();

    // Что-то изменилось: новая миссия, робот освободился, карта сохранена.
    // Сигнал лежит в канале, пока цикл его не заберёт: много событий подряд — один проход
    void wake();
    bool waiting_for_arrival(const std::string& robot) const;


private:
    using Clock = std::chrono::steady_clock;
    std::optional<Clock::time_point> arrival_deadline(const Mission& job, const Graph& graph,
        routing::Router& router, double approach, const MissionRunner::Finishing* peer,
        const std::unordered_set<std::string>& requested);
    std::optional<Clock::time_point> assign();
    asio::awaitable<void> loop();

    using Signal = asio::experimental::channel<void(boost::system::error_code)>;
    // Миссия назначена роботу (ASSIGNED) — MissionRunner строит маршруты и отправляет её в dispatch
    std::function<void(Mission&, const std::string& start_node)> on_assigned ;

    asio::io_context& io_context_;
    MissionStore& missions_;
    AvailabilityTracker& availability_;
    MapStore& maps_;
    MissionRunner& runner_;
    Signal wakeup_;                 // «что-то изменилось»: один сигнал на много событий
    asio::steady_timer timer_;      // страховочный проход раз в 5 с
    // Момент, когда IDLE и закрытие прежней миссии вместе позволили назначать.
    std::unordered_map<std::string, Clock::time_point> free_since_;
    // Сохраняем старшинство между пробуждениями очереди.
    assignment::ReadyTurns turns_;
    assignment::StartBatches batches_;
    std::unordered_map<std::string, assignment::ArrivalWait> arrivals_; // ID заявки → один срок
    bool stopped_ = false;
};
#endif //FLEETMANAGERSYSTEM_MISSIONASSIGNER_HPP
