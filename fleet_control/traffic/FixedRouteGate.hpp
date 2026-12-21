#ifndef FLEETMANAGERSYSTEM_FIXEDROUTEGATE_HPP
#define FLEETMANAGERSYSTEM_FIXEDROUTEGATE_HPP

#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "traffic/BaseGuard.hpp"
#include "traffic/SippPlanner.hpp"
#include "traffic/TrafficForecast.hpp"
#include "traffic/GrantWindow.hpp"
#include "routing/Router.hpp"

namespace traffic {

    struct ObservedTrafficPose {
        double x;
        double y;
        std::string order;
        std::uint32_t sequence;
        bool operator==(const ObservedTrafficPose&) const = default;
    };

    // Входы должны описывать ВСЕХ зарегистрированных роботов.
    // Робот без известной карты блокирует выдачу на всех картах.
    struct TrafficOccupant {
        std::string robot;
        std::string map;
        std::string node;
        bool stationary = false;
        bool has_mission = false;
        // 0 сохраняет модель точки в алгоритмических тестах. В живом парке
        // неизвестный габарит передаётся как nullopt и закрывает допуск.
        std::optional<double> radius = 0.0;
        std::optional<ObservedTrafficPose> pose;
        bool operator==(const TrafficOccupant&) const = default;
    };

    // Только фактические/уже зарезервированные разрешения, без horizon.
    struct ProtectedRoute {
        std::string robot;
        std::string key;
        std::string map;
        std::uint32_t version = 0;
        std::vector<std::uint32_t> nodes;
        std::vector<std::uint32_t> edges;
        std::size_t reached = 0;
        bool terminal_parking = false;  // Base включает последнюю физическую цель миссии.
        bool operator==(const ProtectedRoute&) const = default;
    };

    struct DetourOrder {
        std::uint32_t map_version;
        std::uint32_t revision;
        bool operator==(const DetourOrder&) const = default;
    };

    struct DetourStateReview {
        Time state_at_ms;
        std::chrono::steady_clock::time_point until;
        bool awaiting_extension = false;
        bool awaiting_arrival = false;
        // Сосед принял следующий шаг. Ждём State с началом движения.
        bool awaiting_step_start = false;
        bool operator==(const DetourStateReview&) const = default;
    };

    // Учитываем только путь встречного до выхода. Порядок обхода роботов
    // и смена хвоста за выходом не меняют уже оценённую очередь.
    struct OpposingQueue {
        struct Passage {
            std::string key;
            std::size_t reached{};
            std::vector<std::uint32_t> edges;
            bool operator==(const Passage&) const = default;
        };
        std::size_t boundary{};
        std::map<std::string, Passage> members;
        Time delay{};
        bool operator==(const OpposingQueue&) const = default;
    };

    struct DetourWait {
        std::string route_key;
        std::string blocker;
        std::string blocker_key;
        std::size_t blocker_reached;
        std::chrono::steady_clock::time_point until;
        std::string reason;  // Сравнение при выборе ожидания для журнала.
        std::optional<DetourOrder> blocker_order{};
        // Путь SIPP, по которому мы решили ждать. Может отличаться от horizon.
        std::vector<std::uint32_t> timed_path{};
        bool confirmed_exit = false;  // Единый срок короткого ожидания на этой границе base.
        // Запись остаётся до следующей выдачи, чтобы не открыть новое окно на той же границе.
        std::optional<DetourStateReview> review{};
        // Верхняя граница, рассчитанная при первом сравнении с дорогим объездом.
        std::optional<std::chrono::steady_clock::time_point> continuation_deadline{};
        std::optional<OpposingQueue> queue{};
        // Срок рассчитан с учётом одновременного выезда. Проверять путь очереди при пересчёте.
        bool parallel_exit = false;
        bool fork_exit = false; // Один пересмотр перед возвратом. Срок далее не сдвигаем.
        bool operator==(const DetourWait&) const = default;
    };

    struct GateResult {
        bool granted = false;
        std::string reason;
        // Абсолютное число узлов base, включая уже пройденные.
        std::size_t released_nodes = 0;
        // Выбранный путь от выданной границы до прежней цели.
        std::optional<routing::Route> detour;
        std::optional<DetourWait> wait;
        // Владелец первого занятого ресурса исходного пути.
        std::string blocking_robot;
        // Свободный префикс перед первым занятым ресурсом до выбора остановки.
        std::size_t free_nodes = 0;
        bool first_approach = false;  // Разрешение только на подъезд к первому перекрёстку.
        bool shorter_tail = false; // Исходный хвост проходим, найден более быстрый.
        // Индекс первого занятого узла на исходном пути при свободном объезде.
        // Для конфликта на ребре или по габаритам такого вывода не делаем.
        std::optional<std::size_t> bypassed_node;
        // Сохраняем подход до развилки. Решение о повороте ещё не принято.
        bool review_at_fork = false;
        // Источник конфликта нужен только для диагностики остановки.
        enum class Block { Unknown, Node, Lane, Footprint, Passage, Step };
        Block block = Block::Unknown;
        bool branch_change = false;  // Самостоятельный выбор поворота до выдачи base.

        // Не задерживаем независимый подъезд или согласованный проезд группы.
        bool hold_before_fork(std::size_t edges, bool grouped) const {
            return review_at_fork && !grouped && !detour && edges >= 2;
        }
    };

    // All possibly issued step bases from one verified mission/attempt.
    // An empty list means the bounds of this mission are unknown.
    struct RecoveryMission {
        std::vector<ProtectedRoute> steps;
    };

    // Snapshot for one map. Set complete only after accounting for every
    // unresolved owner in the fleet, including its map and current attempt.
    // An unknown owner/map or contradictory order leaves complete false.
    struct RecoveryBounds {
        std::string map;
        std::uint32_t version = 0;
        bool complete = false;
        std::vector<RecoveryMission> missions;
    };

    struct TimedDetourPlanner {
        TrafficForecast forecast;
        SippPlanner sipp;
        GrantWindow grant_window;

        TimedDetourPlanner(const Graph& graph, double speed)
            : forecast(graph, speed), sipp(graph, speed), grant_window(graph, speed) {}
    };

    struct DetourObservation {
        // Свежий кадр и progress нужны для нового прогноза освобождения.
        // Подтверждённое движение по тому же заказу позволяет сохранить
        // уже рассчитанное ожидание до следующего штатного state.
        bool fresh = false;
        std::optional<ForecastProgress> progress;
        std::optional<DetourOrder> moving_order{};
        // Рёбра от последнего узла, которые робот уже подтвердил в state.
        std::size_t confirmed_exit_edges = 0;
        // Свежий State на узле подтверждает base, движение ещё не началось.
        std::optional<Time> departure_state_ms{};
        // Робот подтвердил прибытие на границу и ожидает продолжения base.
        std::optional<Time> boundary_state_ms{};
        // State уже поместил робота у конца последнего ребра, но lastNodeId ещё прежний.
        struct Arrival {
            Time state_at_ms;
            DetourOrder order;
        };
        std::optional<Arrival> arrival{};
    };

    struct TransitClearance {
        std::string_view base;
        std::chrono::steady_clock::time_point until;
        // State уже помещает робота у разрешённой стоянки, последний резерв ещё удерживается.
        bool awaiting_arrival = false;
        // Разрешение на выезд подтверждено, робот ещё стоит у начала.
        std::optional<std::chrono::steady_clock::time_point> start_until{};
    };

    struct DetourTiming {
        // Отсчёт SIPP начинается здесь, чтобы вместить давность кадра.
        static constexpr ForecastLimits limits{2'000, 500};
        static constexpr Time now = limits.max_sample_age;
        static constexpr Time state_interval = 30'000;
        static constexpr Time max_exit_wait = 10'000;
        static constexpr Time max_state_review = 1'000;

        const TimedDetourPlanner& planner;
        std::function<DetourObservation(const ProtectedRoute&)> observe;
        std::chrono::steady_clock::time_point tick;
        const DetourWait* waiting = nullptr;
        // Есть ли на этом пути встречная заявка, уже готовая у общего въезда.
        std::function<bool(std::span<const std::uint32_t>)> ready_opposing{};
        std::optional<TransitClearance> transit_clearance{};
        // Только для сравнения с разворотом. Без данных сохраняем прежний выбор.
        std::function<std::optional<OpposingQueue>()> opposing_queue{};
        // Только для ранее изменённого пути. Не даёт права менять заказ на ходу.
        struct Fork {
            std::reference_wrapper<routing::Router> router;
            std::function<bool(std::uint32_t, bool)> stop_admitted;
            // Проверка направления на подходе к развилке. Не даёт права въезда.
            std::function<bool(std::uint32_t, std::uint32_t, std::uint32_t)> followers{};
        };
        std::optional<Fork> fork{};

        // Только на подтверждённой границе. Время уже проведено в этой точке.
        struct Branch {
            std::uint64_t waited_ms;
            std::function<bool(std::uint32_t)> stop;
        };
        std::optional<Branch> branch{};
    };

    // Один срок на границу base. Храним только решение подождать, без разрешения ехать.
    struct DetourReview {
        std::string route, owner;
        std::size_t reached;
        std::chrono::steady_clock::time_point until;
        // Прибытие должно относиться к тому же роботу и принятому заказу.
        std::string robot;
        DetourOrder order;
        std::string mission_id, order_id;
    };

    // Один поток. Жёсткие резервы освобождаются по подтверждённому прогрессу.
    // Реестр защищённых маршрутов хранится вызывающим кодом.
    //
    // Проверка строит временный BaseGuard из всех оставшихся разрешений.
    // Стоимость нужно измерить и оптимизировать перед большой нагрузкой.
    class FixedRouteGate {
    public:
        using CanWait = std::function<bool(std::uint32_t)>;

        // Индекс встречного ребра на объезде передаём только для текущего
        // шага, когда очередь ещё не выбрала первого с проверенным выходом.
        static const ProtectedRoute* wait_before_detour(
            const ProtectedRoute& base, const ProtectedRoute& wanted, const routing::Route& via,
            std::size_t grant, std::span<const ProtectedRoute> held, const DetourTiming& timing,
            std::optional<DetourReview>& review, const CanWait& safe_here,
            std::optional<std::size_t> contested_edge = {});

        // Оставить прежнюю base для пересчёта после State. Индексы от её конца.
        static bool review_departure_loop(
            const GrantWindow& window, const ProtectedRoute& base, const ProtectedRoute& wanted,
            const GateResult& choice, std::size_t grant, const std::function<bool(std::size_t)>& safe_stop);

        // Если объезд не дал места остановки, пробуем продлить прежний путь.
        // Индексы проверок отсчитываются от последнего узла base.
        static std::optional<GateResult> common_approach(
            const GrantWindow& window, const ProtectedRoute& base, const ProtectedRoute& wanted,
            const GateResult& choice, const std::function<bool(std::size_t)>& opposing,
            const std::function<bool(std::size_t)>& safe_stop);

        // Пробуем подъезд после отказа в обычном продлении. Индекс для
        // can_stop отсчитывается от начала всего пути wanted.
        static std::size_t following_approach(
            const GateResult& denied, const ProtectedRoute& wanted, const ProtectedRoute& current,
            std::span<const ProtectedRoute> routes, const GrantWindow& window,
            const std::function<bool(std::size_t)>& can_stop);

        // Перепроверяем выбранный подъезд к объезду после резерва победителя.
        // can_wait подтверждает, что в конце короткой base можно ждать.
        bool detour_approach_clear(
            const Graph& graph, std::span<const TrafficOccupant> occupants,
            std::span<const ProtectedRoute> routes, const ProtectedRoute& current,
            const routing::Route& detour, std::size_t edges, const CanWait& can_wait) const;

        GateResult check(
            const Graph& graph,
            std::span<const TrafficOccupant> occupants,
            std::span<const ProtectedRoute> protected_routes,
            const ProtectedRoute& wanted) const;

        GateResult check(
            const Graph &graph,
            std::span<const TrafficOccupant> occupants,
            std::span<const ProtectedRoute> protected_routes,
            const ProtectedRoute &wanted,
            const RecoveryBounds &recovery) const;

        // При конфликте сравнивает объезд с продолжением исходного пути.
        // Подъезд заканчивается на свободном узле, где допустимо ждать.
        // Router передаётся после подтверждения остановки на границе base.
        // Пока робот подтверждает новый шаг, разрешается только целиком свободный путь.
        // Подъезд может закончиться внутри коридора перед занятым узлом,
        // если timing подтверждает выезд владельца через другую ветку.
        // stage_first_base ограничивает первую выдачу движения по выбранному пути.
        // recheck_clear_tail позволяет сравнить два проходимых пути на подтверждённой границе.
        GateResult plan_extension(
            const Graph& graph,
            std::span<const TrafficOccupant> occupants,
            std::span<const ProtectedRoute> protected_routes,
            const ProtectedRoute& wanted,
            const CanWait& can_wait,
            routing::Router* detour_router = nullptr,
            const DetourTiming* timing = nullptr,
            bool wait_for_step_confirmation = false,
            const GrantWindow* grant_window = nullptr,
            bool stage_first_base = false,
            // Проверка попутной остановки по абсолютному индексу в wanted.
            const std::function<bool(std::size_t)>& following_stop = {},
            bool recheck_clear_tail = false,
            // Начальная точка уже подтверждена роботом на границе base.
            bool allow_following_approach = false,
            bool recheck_cyclic_approach = false) const;

    private:
        GateResult check_impl(
            const Graph& graph,
            std::span<const TrafficOccupant> occupants,
            std::span<const ProtectedRoute> protected_routes,
            const ProtectedRoute& wanted,
            const RecoveryBounds& recovery,
            const CanWait* can_wait,
            routing::Router* detour_router = nullptr,
            const DetourTiming* timing = nullptr,
            bool wait_for_step_confirmation = false,
            const GrantWindow* grant_window = nullptr,
            bool recheck_clear_tail = false,
            bool recheck_cyclic_approach = false) const;
    };

} // namespace traffic

#endif //FLEETMANAGERSYSTEM_FIXEDROUTEGATE_HPP
