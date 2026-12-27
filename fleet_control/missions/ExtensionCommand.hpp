#ifndef FLEETMANAGERSYSTEM_EXTENSIONCOMMAND_HPP
#define FLEETMANAGERSYSTEM_EXTENSIONCOMMAND_HPP

#pragma once

#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "fleet_dispatch.pb.h"
#include "missions/DispatchCheck.hpp"
#include "traffic/GrantTiming.hpp"
#include "traffic/MergeApproach.hpp"

// Управление одной неизменяемой командой. Один поток.
// Состояние живёт в памяти control; восстановление после рестарта отдельно.
class ExtensionCommand {
public:
    // У всех штатных продлений одна нумерация шагов и ревизий.
    static fms::dispatch::v1::ExtendMissionRequest prepare(
        const std::string& mission, std::size_t step, const fms::v1::MoveProgress&, std::size_t nodes);

    enum class State {
        DispatchPending,
        RobotPending,
        Confirmed,
        Blocked
    };

    ExtensionCommand(fms::dispatch::v1::ExtendMissionRequest request, const fms::v1::MoveProgress& previous,
                     std::optional<traffic::GrantTiming> timing = std::nullopt);


    const fms::dispatch::v1::ExtendMissionRequest& request() const;
    State state() const;
    std::optional<traffic::GrantTime> queued_at() const noexcept {
        if (!timing_) return std::nullopt;
        return timing_->queued;
    }
    bool requires_scope() const { return scoped_; }
    void require_scope() { scoped_ = true; }
    std::optional<traffic::GrantAttempt> begin_timing(traffic::GrantTime picked) noexcept {
        if (!timing_) return std::nullopt;
        return traffic::begin_grant_attempt(*timing_, picked);
    }
    // Локальное условие только этой команды, не передаётся роботу.
    std::optional<traffic::MergeGuard> merge_guard;
    // Ключи въездов, для которых эта выдача сохранила выезд.
    // Не храним ссылки на снимок планировщика через co_await.
    std::vector<std::string> protected_arrivals;
    traffic::DispatchTrace dispatch_trace;
    const std::string& reason() const;
    void block(std::string reason);
    void observe(const fms::v1::MoveProgress& progress);
    bool install_tail(const fms::v1::MoveProgress& progress,
                      std::vector<std::string>& nodes, std::vector<std::string>& edges) const;


private:
    fms::dispatch::v1::ExtendMissionRequest request_;
    std::uint32_t total_nodes_ = 0;
    std::uint32_t released_nodes_ = 0;
    State state_ = State::DispatchPending;
    std::string reason_;
    bool scoped_ = false;
    std::optional<traffic::GrantTiming> timing_;
};

#endif //FLEETMANAGERSYSTEM_EXTENSIONCOMMAND_HPP
