#pragma once

#include "traffic/FixedRouteGate.hpp"
#include "traffic/IntersectionRequests.hpp"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace fms::v1 { class MoveProgress; class RobotStatus; }

namespace traffic {

// Прогресс одного шага. Подтверждение ожидания и право рассмотреть
// продление независимы. Например, во время отправки ожидание продолжается.
struct StepSnapshot {
    std::uint32_t released;
    bool waiting;
    bool can_review;  // Разрешает расчёт. Фактический допуск проверяют перед выдачей.
    bool current_stream;

    static StepSnapshot read(const fms::v1::MoveProgress&, bool current_stream, bool sending);

    // Первое невыданное ребро начинается в последнем узле base.
    [[nodiscard]] std::optional<std::size_t> opposing_anchor() const;

    // Заносит в индекс только промежуточные узлы. Близкую цель возвращает
    // отдельно для проверки выезда соседа. Строки принадлежат плану.
    [[nodiscard]] std::optional<std::string_view> index_approach(
        IntersectionRequests&, std::string_view map, std::span<const std::string> path,
        std::size_t candidate) const;
};

// Неизменные входные данные прохода. State берём из текущего сеанса dispatch.
// Храним только время пригодного State, без ссылок на сообщения потока.
class TrafficSnapshot {
public:
    using Bases = std::map<std::string, ProtectedRoute>;
    // Источник отбрасывает отключённых роботов и State из старого сеанса.
    using ReadState = std::function<const fms::v1::RobotStatus*(const std::string&)>;

    TrafficSnapshot(std::int64_t now_ms, std::vector<TrafficOccupant> fleet,
                    const Bases& bases, const ReadState& live);

    // Возраст сообщения и готовность робота к движению проверяются отдельно.
    static std::optional<std::int64_t> fresh_state_time(const fms::v1::RobotStatus&, std::int64_t now_ms);
    // При восстановлении полного снимка ещё нет. Проверка State остаётся общей.
    static std::optional<std::int64_t> usable_at(const fms::v1::RobotStatus*, std::int64_t now_ms);
    [[nodiscard]] std::optional<std::int64_t> state_time(const std::string& robot) const;
    [[nodiscard]] bool healthy(const std::string& robot) const { return state_time(robot).has_value(); }

    const std::vector<TrafficOccupant>& occupants() const { return fleet_; }
    const std::vector<ProtectedRoute>& held() const { return held_; }
    const ProtectedRoute& base(const std::string& robot) const;

    // В исходном снимке и рабочей копии робот занимает одно и то же место.
    [[nodiscard]] std::size_t base_index(const std::string& robot) const;

private:
    std::vector<TrafficOccupant> fleet_;
    std::vector<ProtectedRoute> held_;
    std::map<std::string, std::int64_t> samples_;
};

} // namespace traffic
