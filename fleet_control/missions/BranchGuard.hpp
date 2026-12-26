#pragma once

#include "missions/Mission.hpp"
#include "traffic/GroupDetour.hpp"
#include "traffic/ParkingExit.hpp"

#include <algorithm>
#include <map>

namespace traffic {

// Смотрим действующую очередь при расчёте и повторно перед выдачей.
// Ключ содержит миссию, попытку назначения и номер шага.
struct BranchGuard {
    const std::map<std::string, GroupTurn>& turns;
    const std::map<std::string, DepartureOrder>& orders;
    std::uint64_t epoch;

    enum class Review { Choice, Release };

    bool in_group(const ProtectedRoute& path, const DepartureOrder* reviewing = nullptr,
                  Review mode = Review::Choice) const {
        for (const auto& [id, turn] : turns) {
            if (!turn.active || turn.epoch != epoch ||
                turn.route.map != path.map || turn.route.version != path.version) continue;
            // Запись хранится у ожидающего. Защищаем также лидера и встречных.
            if (turn.route.key == path.key || turn.key == path.key ||
                std::ranges::contains(turn.participants, path.key)) return true;
        }
        for (const auto& [leader, order] : orders) {
            // При общей оценке учитываем эту очередь целиком. Другие решения защищены.
            if (&order == reviewing) continue;
            if (order.epoch != epoch || order.map != path.map || order.version != path.version) continue;
            // При сверке выезда следующий уже мог получить свою base.
            // Только неизменный остаток очереди относится к тому же решению.
            if (mode == Review::Release && reviewing && order.follows(*reviewing)) continue;
            if (std::ranges::any_of(order.sequence, [&](const auto& entry) {
                return entry.robot == path.robot && entry.key == path.key;
            })) return true;
        }
        return false;
    }

    bool allows(const Mission& job, std::size_t step, const ProtectedRoute& path,
                const std::optional<ServiceTurn>& exit, const DepartureOrder* reviewing = nullptr,
                Review mode = Review::Choice) const {
        // Сохраняем действия, уступку и выбранный выезд из общей точки.
        return step < job.steps.size() && job.steps[step].actions.empty() &&
            !job.transit_yield && job.yield_from.empty() &&
            (!exit || exit->key != path.key) && !in_group(path, reviewing, mode);
    }
};

} // namespace traffic
