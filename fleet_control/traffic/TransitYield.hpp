#pragma once

#include "traffic/FixedRouteGate.hpp"
#include "traffic/ParkingExit.hpp"

#include <chrono>
#include <cstdint>
#include <optional>

namespace traffic {

struct TransitPassage {
    std::string_view robot;
    std::uint32_t edge;
};

struct TransitSnapshot {
    std::span<const TrafficOccupant> occupants;
    std::span<const ProtectedRoute> bases;
    std::span<const std::uint32_t> goals;
    std::span<const ParkingContinuation> exits;
    // Рёбра текущих шагов. Запрещают стоянку на нужной соседу путевой точке.
    std::span<const TransitPassage> passages{};
};

struct TransitMove {
    std::string robot;
    routing::Route route;
};

struct TransitYield {
    // Поиск проверяет одиночный выезд и обе очерёдности пары.
    static constexpr std::size_t max_movers = 2;
    static constexpr double max_wait_seconds = 30;
    static constexpr double state_margin_seconds = 0.5;

    // До расчёта границы сравниваем уступку с объездом или полным запретом.
    // Для прямого пути ждём результата проверки места остановки.
    static bool should_check(const GateResult& route, std::size_t issued_nodes,
                             std::optional<std::size_t> window_edges = {}) {
        if (route.wait || route.shorter_tail) return false;
        const bool direct = route.granted && !route.detour && route.released_nodes > issued_nodes;
        if (!window_edges) return !direct;
        return direct && *window_edges == 0 && !route.blocking_robot.empty();
    }

    std::vector<TransitMove> moves;
    double seconds = 0; // Время до освобождения с запасом на подтверждения.
};

// Окно запуска служебного выезда. Кадры той же ревизии его не продлевают.
class TransitStart {
public:
    using Clock = std::chrono::steady_clock;

    void confirm(std::uint32_t revision, Clock::time_point at) {
        if (revision <= revision_) return;
        revision_ = revision;
        until_ = at + std::chrono::seconds(1);
    }

    std::optional<Clock::time_point> deadline(std::uint32_t revision, Clock::time_point now) const {
        if (revision != revision_ || now >= until_) return std::nullopt;
        return until_;
    }

    void finish() { until_ = Clock::time_point::min(); }

private:
    std::uint32_t revision_ = 0;
    Clock::time_point until_ = Clock::time_point::min();
};

// Прогноз. Возвращает переезды, после которых весь короткий путь проходим.
// budget — выигрыш короткого пути перед объездом или остаток срока ожидания.
std::optional<TransitYield> plan_transit_yield(const Graph& graph, routing::Router& router,
    const GrantWindow& window, const TransitSnapshot& snapshot, const ProtectedRoute& wanted,
    std::span<const std::string> idle, double budget);

// Повторная проверка конкретной стоянки перед началом служебного переезда.
std::optional<routing::Route> transit_parking_path(const Graph& graph, routing::Router& router,
    const GrantWindow& window, const TransitSnapshot& snapshot, const std::string& robot,
    std::uint32_t from, std::uint32_t destination);

// Временная остановка после освобождения общей точки. В bases только соседи.
// destination задан при повторной проверке перед выдачей служебной поездки.
std::optional<routing::Route> near_point_departure(const Graph& graph, routing::Router& router,
    const GrantWindow& window, const TransitSnapshot& snapshot, const std::string& robot,
    std::uint32_t from, std::optional<std::uint32_t> destination = {});

// Служебный выезд заканчивается на проверенной стоянке. Частичный
// проезд через перекрёсток не считаем допустимой первой base.
GateResult transit_departure_grant(const Graph& graph, const GrantWindow& window,
    std::span<const TrafficOccupant> occupants, std::span<const ProtectedRoute> bases,
    const ProtectedRoute& wanted);

} // namespace traffic
