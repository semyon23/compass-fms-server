#pragma once

#include "fms_types.pb.h"
#include "traffic/GroupDetour.hpp"

#include <algorithm>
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

    using Orders = std::map<std::string, DepartureOrder>;

    template<class Job>
    std::set<std::string> hold(std::map<std::string, GroupTurn>& turns, Orders& orders,
                               bool inputs_ready, const std::map<std::string, Job>& jobs,
                               const auto& attempt, const auto& healthy) const {
        if (turns.empty() && orders.empty()) return {};
        std::set<std::string> closing;
        for (const auto& [id, job] : jobs)
            if (!completed(id, attempt(id), closing)) break;
        const bool normal = inputs_ready && !jobs.empty() && closing.size() == jobs.size();
        // Чужой финал не меняет очередь. Участник может ещё ехать к началу
        // будущего шага. Его полный путь проверит precedes перед выбором.
        const auto unaffected = [&](const DepartureOrder& order) {
            if (!normal || order.epoch != epoch || order.sequence.empty()) return false;
            return std::ranges::all_of(order.sequence, [&](const auto& entry) {
                const auto it = bases.find(entry.robot);
                return it != bases.end() && it->second.map == order.map && it->second.version == order.version &&
                    !closing.contains(it->second.key) && healthy(entry.robot);
            });
        };
        // До начала ожидания нужна именно та base, которую выдали лидеру.
        std::erase_if(orders, [&](const auto& item) {
            const auto leader = bases.find(item.first);
            return leader == bases.end() || !item.second.issued(leader->second) || !unaffected(item.second);
        });
        // При активном ожидании разрешено продление по тому же пути за выездом.
        const auto same_order = [&](const GroupTurn& turn) {
            const auto leader = bases.find(turn.leader);
            return turn.order && leader != bases.end() && unaffected(*turn.order) &&
                turn.order->sequence.front().same_path(leader->second);
        };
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
            const bool finishing = turn.terminal_exit && same_exit(turn);
            // Закрытие посторонней миссии не должно выпустить встречного
            // через recovery в обход выбранной пары.
            const auto still_waiting = [&](const ProtectedRoute& path) {
                const auto it = bases.find(path.robot);
                return it != bases.end() && it->second.key == path.key &&
                    it->second.version == path.version && it->second.map == path.map &&
                    it->second.reached == path.reached && it->second.edges.size() == path.reached &&
                    !closing.contains(path.key) && healthy(path.robot);
            };
            const auto keep_pair = [&] {
                const auto leader = bases.find(turn.leader);
                if (!finishing && (leader == bases.end() || closing.contains(leader->second.key) ||
                    (leader->second.key != turn.key && !turn.pair->starting(leader->second)))) return false;
                return still_waiting(turn.pair->a) && still_waiting(turn.pair->b);
            };
            const bool keep = turn.pair ? keep_pair() : finishing || same_order(turn);
            // Чужой финал не меняет срок и не завершает миссию лидера.
            turn.active = normal && epoch == turn.epoch && now < turn.until &&
                keep && healthy(turn.leader) && healthy(turn.route.robot) &&
                (!turn.peer || healthy(turn.peer->robot));
            if (!turn.active) continue;
            turn.closing_leader = finishing;
            // Остальные роботы сохраняют возможность независимого выезда.
            waiting.insert(turn.route.key);
            waiting.insert(turn.yielding.begin(), turn.yielding.end());
        }
        return waiting;
    }
};

} // namespace traffic
