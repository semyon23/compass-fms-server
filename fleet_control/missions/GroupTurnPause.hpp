#pragma once

#include "fms_types.pb.h"
#include "traffic/GroupDetour.hpp"

#include <map>
#include <set>

namespace traffic {

// На время закрытия журнала сохраняем только порядок. Движение по-прежнему
// требует нового снимка и обычных проверок после снятия резерва.
struct GroupTurnPause {
    const std::map<std::string, fms::v1::MissionStatus>& reports;
    const std::map<std::string, ProtectedRoute>& bases;
    std::uint64_t epoch;
    GroupTurn::Clock::time_point now;

    // Уточняем владельца по всей записи, включая попытку Add и шаг.
    bool completed(const std::string& id, std::uint32_t attempt, std::set<std::string>& closing) const {
        const auto it = reports.find(id);
        if (it == reports.end()) return false;
        const auto& s = it->second;
        if (s.mission_id() != id || s.state() != fms::v1::MISSION_STATE_COMPLETED ||
            s.has_error() || !s.current_node_id().empty() || !s.steps_size()) return false;
        const auto& last = s.steps(s.steps_size() - 1);
        const auto base = bases.find(s.robot_id());
        return last.state() == fms::v1::STEP_STATE_COMPLETED && base != bases.end() &&
            base->second.key == id + "/" + std::to_string(attempt) + "/" + last.node_id() &&
            closing.insert(base->second.key).second;
    }

    template<class Job>
    std::set<std::string> hold(std::map<std::string, GroupTurn>& turns, bool inputs_ready,
                               const std::map<std::string, Job>& jobs, const auto& attempt,
                               const auto& healthy) const {
        if (turns.empty()) return {};
        std::set<std::string> closing;
        for (const auto& [id, job] : jobs)
            if (!completed(id, attempt(id), closing)) break;
        const bool normal = inputs_ready && !jobs.empty() && closing.size() == jobs.size();
        const auto same_exit = [&](const GroupTurn& turn) {
            const auto it = bases.find(turn.leader);
            // Если несколько миссий завершились рядом, журнал лидера может закрыться первым.
            if (it == bases.end()) return turn.closing_leader;
            const auto& base = it->second;
            return base.key == turn.key && closing.contains(turn.key) &&
                base.map == turn.route.map && base.version == turn.route.version &&
                !base.nodes.empty() && base.nodes.size() - 1 == turn.leave && base.nodes.back() == turn.exit_node;
        };

        std::set<std::string> waiting;
        for (auto& [id, turn] : turns) {
            if (!turn.active) continue;
            turn.active = normal && turn.terminal_exit && epoch == turn.epoch && now < turn.until &&
                same_exit(turn) && healthy(turn.leader) && healthy(turn.route.robot) &&
                (!turn.peer || healthy(turn.peer->robot));
            if (!turn.active) continue;
            turn.closing_leader = true;
            // Остальные роботы сохраняют возможность независимого выезда.
            waiting.insert(turn.route.key);
            waiting.insert(turn.yielding.begin(), turn.yielding.end());
        }
        return waiting;
    }
};

} // namespace traffic
