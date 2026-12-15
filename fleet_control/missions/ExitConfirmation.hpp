#pragma once

#include "missions/ExtensionCommand.hpp"
#include "missions/RecoveryAssessment.hpp"
#include "traffic/GrantWait.hpp"

namespace traffic {

// Одна выдача соседу. Ключ base уже содержит миссию, попытку Add и шаг.
// Попытка самого шага и ревизия проверяются отдельно.
struct ExitConfirmation {
    using Clock = GrantWait::Clock;
    enum class Result { Pending, Confirmed, Expired, Replan };

    std::string waiting_key, exit_key, mission, robot;
    std::uint32_t waiting_revision, exit_revision, step_attempt, version;
    std::size_t step, released;
    std::uint64_t epoch;
    Clock::time_point until;

    static std::optional<Clock::time_point> deadline(Clock::time_point now, Time budget,
                                                     Time needed, const DetourWait* prior) {
        auto end = now + std::chrono::milliseconds(budget);
        if (prior) end = std::min(end, prior->until);
        if (end < now + std::chrono::milliseconds(needed)) return std::nullopt;
        return end;
    }

    Result check(Clock::time_point now, const ProtectedRoute& base, std::uint32_t revision,
                 std::uint64_t stream, const ProtectedRoute& peer, std::uint32_t attempt,
                 const fms::v1::MoveProgress& progress, const ExtensionCommand* command,
                 const fms::v1::RobotStatus& state) const {
        if (epoch != stream || base.version != version || peer.version != version ||
            base.map != peer.map || base.key != waiting_key || revision != waiting_revision ||
            peer.robot != robot || state.robot_id() != robot || peer.key != exit_key || attempt != step_attempt ||
            peer.nodes.size() != released || peer.reached + 1 >= released ||
            !progress.update_rejected().empty()) return Result::Replan;

        // Состояния dispatch и робота могут прийти в любом порядке.
        const auto previous = exit_revision - 1;
        const auto seen = state.observed_order().update_id();
        const auto seq = state.observed_order().node_sequence();
        if (seq % 2 || seq / 2 < peer.reached || seq / 2 >= released ||
            seen < previous || seen > exit_revision || progress.revision() < previous ||
            progress.revision() > exit_revision || progress.confirmed_revision() < previous ||
            progress.confirmed_revision() > progress.revision() ||
            (progress.revision() == exit_revision && progress.released_nodes() != released) ||
            !recovery_assessment::matches_order(state, mission, step, seen))
            return Result::Replan;
        if (command) {
            const auto& request = command->request();
            if (command->state() == ExtensionCommand::State::Blocked || command->requires_scope() ||
                request.has_replace_tail() || request.revision() != exit_revision ||
                request.released_nodes() != released || request.mission_id() != mission ||
                request.move_node_id() != "s" + std::to_string(step)) return Result::Replan;
        }
        if (now >= until) return Result::Expired;
        if (progress.confirmed_revision() == exit_revision && seen == exit_revision &&
            !progress.waiting_for_release() && recovery_assessment::matches_move(state, mission, step, progress))
            return Result::Confirmed;
        // После ответа dispatch команда уже может исчезнуть из очереди,
        // пока оба потока ещё показывают предыдущую ревизию. Резерв остаётся.
        return Result::Pending;
    }

    // Сохраняем номер именно принятого заказа. Истечение срока
    // не подтверждает выезд и не освобождает резерв.
    DetourWait handoff(const ProtectedRoute& peer, Result outcome) const {
        DetourWait wait{.route_key = waiting_key, .blocker = robot, .blocker_key = exit_key,
                        .blocker_reached = peer.reached, .until = until,
                        .reason = "exit before detour", .confirmed_exit = outcome == Result::Confirmed};
        if (wait.confirmed_exit) wait.blocker_order = DetourOrder{version, exit_revision};
        return wait;
    }
};

} // namespace traffic
