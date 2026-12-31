
#ifndef FLEETMANAGERSYSTEM_ORDERTRACKER_HPP
#define FLEETMANAGERSYSTEM_ORDERTRACKER_HPP
#pragma once

#include <chrono>
#include <cstdint>
#include <string>
#include <unordered_map>
#include "vda5050.hpp"

class OrderTracker {
public:
    using Clock = std::chrono::steady_clock;

    enum class Phase {
        Sent,       // отправлен, робот ещё не подтвердил
        Accepted,   // робот выполняет
        Rejected,   // робот явно отказал
        Finished,   // маршрут пройден, все действия закончены
        Failed,     // действие FAILED или робот выполняет уже не наш order
    };

    OrderTracker(const vda5050::Order& order, Clock::time_point sent_at);

    void on_state(const vda5050::State& state);   // каждый state робота
    bool acknowledgement_due(Clock::time_point now, std::chrono::milliseconds timeout) const;

    Phase phase() const { return phase_; }
    bool done() const { return phase_ == Phase::Rejected || phase_ == Phase::Finished || phase_ == Phase::Failed; }
    const std::string& order_id() const { return order_id_; }
    int passed_nodes() const { return passed_nodes_; }        // сколько узлов маршрута робот уже достиг
    int total_nodes() const { return total_nodes_; }
    bool waiting_for_release() const { return waiting_for_release_; }   // base кончилась, ждёт продления
    bool base_requested() const { return phase_ == Phase::Accepted && base_requested_; }
    // ExtendMission: отправлен order update с этим номером
    void update_sent(std::uint32_t order_update_id, int total_nodes, Clock::time_point now = Clock::now()) {
        sent_at_ = now;
        update_rejected_.clear();
        order_update_id_ = order_update_id;
        total_nodes_ = total_nodes;
        base_requested_ = false;
    }
    std::uint32_t sent_update_id() const { return order_update_id_; }
    std::uint32_t confirmed_update_id() const { return confirmed_update_id_; }   // orderUpdateId из state
    // Робот отклонил последний update: едет по старому маршруту. Пусто — отказа нет
    const std::string& update_rejected() const { return update_rejected_; }

    const std::string& failure() const { return failure_; }   // причина при Rejected / Failed
    const std::unordered_map<std::string, vda5050::ActionStatus>& actions() const { return actions_; }
private:
    void finish(Phase phase, std::string failure = {});
    std::string order_error(const vda5050::State& state) const;

    std::string order_id_;
    std::uint32_t order_update_id_;
    std::uint32_t confirmed_update_id_ = 0;
    std::string update_rejected_;

    Clock::time_point sent_at_;
    int total_nodes_;
    std::unordered_map<std::string, vda5050::ActionStatus> actions_;

    Phase phase_ = Phase::Sent;
    int passed_nodes_ = 0;
    bool waiting_for_release_ = false;
    bool base_requested_ = false;
    std::string failure_;
};

const char* to_string(OrderTracker::Phase phase);   // для логов


#endif //FLEETMANAGERSYSTEM_ORDERTRACKER_HPP
