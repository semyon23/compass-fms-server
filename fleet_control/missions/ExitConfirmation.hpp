#pragma once

#include "missions/ExtensionCommand.hpp"
#include "missions/RecoveryAssessment.hpp"
#include "traffic/GrantWait.hpp"
#include "traffic/GroupDetour.hpp"
#include <algorithm>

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
    std::size_t extended_from = 0; // Ненулевое только при продлении уже ожидаемого выезда.
    bool queued_exit = false; // После State заново проверяем очередь и цену объезда.

    // Встречный получил проезд первым. Не отправляем второго в объезд
    // между установкой резерва и первым State на эту конкретную команду.
    static std::optional<ExitConfirmation> opposing(const GroupTurn& turn, Clock::time_point now,
        std::uint32_t revision, const ProtectedRoute& issued, const ExtensionCommand& command,
        std::size_t step, std::uint32_t attempt) {
        if (!turn.pair || !turn.peer || turn.pair->review_only() || now >= turn.until) return {};
        const auto& first = *turn.peer;
        const auto& req = command.request();
        if (issued.robot != first.robot || issued.key != first.key || issued.map != first.map ||
            issued.version != first.version || issued.reached != first.reached ||
            issued.nodes != first.nodes || issued.edges != first.edges || command.requires_scope() ||
            command.state() == ExtensionCommand::State::Blocked || req.has_replace_tail() ||
            !req.revision() || req.released_nodes() != issued.nodes.size() ||
            req.move_node_id() != "s" + std::to_string(step)) return {};
        const auto limit = now + std::chrono::milliseconds(DetourTiming::max_state_review);
        return ExitConfirmation{turn.route.key, issued.key, req.mission_id(), issued.robot, revision,
            req.revision(), attempt, issued.version, step, issued.nodes.size(), turn.epoch,
            std::min(limit, turn.until), 0, true};
    }

    // Учитываем только принятую control команду, которая дописала узлы
    // после прежней base. Один новый номер в State этого не доказывает.
    static std::optional<ExitConfirmation> follow(
        Clock::time_point now, const DetourWait& wait, std::uint32_t waiting_revision,
        const ProtectedRoute& before, const ProtectedRoute& after, const ExtensionCommand& command,
        std::size_t step, std::uint32_t attempt, std::uint64_t stream) {
        const auto& req = command.request();
        if (!wait.confirmed_exit || now >= wait.until ||
            command.requires_scope() || command.state() == ExtensionCommand::State::Blocked ||
            req.has_replace_tail() || !req.revision() || req.released_nodes() != after.nodes.size() ||
            req.move_node_id() != "s" + std::to_string(step) ||
            after.key != before.key || after.robot != before.robot || after.reached != before.reached ||
            after.map != before.map || after.version != before.version ||
            before.nodes.size() >= after.nodes.size() || before.edges.size() >= after.edges.size() ||
            !std::equal(before.nodes.begin(), before.nodes.end(), after.nodes.begin()) ||
            !std::equal(before.edges.begin(), before.edges.end(), after.edges.begin())) return std::nullopt;

        const bool queued = before.reached == before.edges.size();
        if (queued) {
            // Очередь ещё хранит предыдущего лидера. До первого State
            // ждём только подтверждение конкретной новой команды.
            if (!wait.queue || wait.blocker == before.robot) return {};
            const auto* path = queued_passage(*wait.queue, after);
            if (!path || path->reached != before.reached) return {};
        } else if (before.reached > before.edges.size() || wait.blocker != before.robot ||
                   wait.blocker_key != before.key || wait.blocker_reached != before.reached ||
                   wait.blocker_order != DetourOrder{before.version, req.revision() - 1}) return {};

        // Секунда на рассинхронизацию двух потоков входит в старый срок.
        const auto end = now + std::chrono::milliseconds(DetourTiming::max_state_review);
        return ExitConfirmation{wait.route_key, before.key, req.mission_id(), before.robot,
            waiting_revision, req.revision(), attempt, before.version, step, after.nodes.size(),
            stream, std::min(end, wait.until), queued ? 0 : before.nodes.size(), queued};
    }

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
        if (extended_from && (!state.driving() || progress.waiting_for_release() ||
            (progress.revision() == previous && progress.released_nodes() != extended_from) ||
            (seen == previous && seq / 2 >= extended_from))) return Result::Replan;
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

    // У промежуточного ожидания свой срок. Переносим только номер
    // принятой команды, затем планировщик заново проверит сам выезд.
    Result continue_wait(DetourWait& wait, Result result) const {
        if (!extended_from || wait.route_key != waiting_key || wait.blocker_key != exit_key ||
            wait.blocker != robot || !wait.confirmed_exit ||
            wait.blocker_order != DetourOrder{version, exit_revision - 1}) return Result::Replan;
        if (result == Result::Confirmed) wait.blocker_order = DetourOrder{version, exit_revision};
        else if (result != Result::Pending) wait.blocker_order.reset();
        return result;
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
