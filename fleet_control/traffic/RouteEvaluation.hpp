#pragma once

#include "traffic/JointBase.hpp"
#include "traffic/GroupDetour.hpp"
#include "traffic/RouteAlternatives.hpp"
#include <array>

namespace traffic {

// Порядок задаёт очередь 7в. Сменить путь может только один участник.
struct RouteMember {
    const ProtectedRoute& plan;
    std::optional<Time> to_boundary; // До конца выданной base. Нет прогноза — сохраняем план.
};

struct RouteScene {
    const Graph& graph;
    routing::Router& router;
    const GrantWindow& window;
    std::span<const TrafficOccupant> fleet;
    const std::map<std::string, ProtectedRoute>& held;
    std::span<const RequiredDeparture> exits;
    // Полный вариант до цели и абсолютный индекс предлагаемой остановки.
    // Для соседей заменяем только старый невыданный хвост этого робота.
    std::function<bool(const ProtectedRoute&, std::size_t, std::string_view)> can_stop;
};

// Прогноз после выезда третьего робота. Индексы узлов абсолютные.
// Номер 0 относится к a, номер 1 к b. Разрешений на движение здесь нет.
struct OpposingOrders {
    std::size_t clear_at{};
    std::array<std::size_t, 2> exit_at{};
    // blocked[i] содержит причину отказа для очереди, в которой i едет первым.
    std::array<std::optional<JointBaseIssue>, 2> blocked{};
    std::uint32_t revision{}; // Ревизия выезда из того же State, что и clear_at.
    bool can_lead(std::size_t i) const { return !blocked.at(i); }
};

// Нет результата, если нельзя подтвердить выезд или найти места ожидания.
[[nodiscard]] std::optional<OpposingOrders> preview_opposing_orders(
    const RouteScene&, const ProtectedRoute& a, const ProtectedRoute& b,
    const std::string& owner, const DetourTiming&);

struct RouteScore {
    Time finish{}, wait{}, penalty{}; // мс. Штраф карты не влияет на время освобождения.
    Time drive{}; // Оставшийся путь участника, для которого ищем объезд.
    std::vector<Time> waits;
    std::vector<ProtectedRoute> preview; // Проверка совместимости, без выдачи команд.
    bool usable = false;
    bool pays_off(const RouteScore& direct) const;
};

// Сравнение двух очередностей и одного кандидата на объезд для a.
// Время отсчитываем от снимка. waits[0] относится к a, waits[1] к b.
struct OpposingChoice {
    enum class Pick { Recheck, AFirst, BFirst, Detour };
    Pick selected = Pick::Recheck;
    std::optional<OpposingOrders> orders; // Сохраняем причины отказа из 14а.
    Time release{}; // Прогноз освобождения участка, мс.
    std::array<std::optional<RouteScore>, 2> first;
    std::optional<RouteScore> detour;
    double extra_metres{}; // Разница пробега до одной цели при объезде.
};

[[nodiscard]] OpposingChoice compare_opposing_routes(
    const RouteScene&, const ReadyPassage& a, const ReadyPassage& b,
    const std::string& owner, const DetourTiming&, const routing::Route& via);

// Нет решения — оставляем штатную проверку объезда. Решение содержит
// только очередь ожидания. Команду по прогнозу отправлять нельзя.
[[nodiscard]] std::optional<GroupTurn> opposing_turn(
    const RouteScene&, const ReadyPassage& a, const ReadyPassage& b,
    const GateResult&, const DetourTiming&, const DetourWait* peer_wait = nullptr);

struct RouteChoice {
    std::size_t selected = 0; // 0 — прежний путь, 1 и 2 — варианты из 8а.
    std::vector<std::optional<RouteScore>> scores;
};

RouteChoice compare_routes(const RouteScene&, std::span<const RouteMember> order,
                           std::size_t subject, const AlternativeBatch::Result& alternatives);

} // namespace traffic
