#pragma once

#include "traffic/FixedRouteGate.hpp"
#include "traffic/GrantWait.hpp"

#include <algorithm>
#include <functional>
#include <map>
#include <span>
#include <string_view>

namespace traffic {

struct ReadyPassage {
    ProtectedRoute path;
    GrantRank rank;
    std::optional<PassageCredit> credit{};
};

// Прогноз очереди становится подсказкой только после выдачи лидеру.
// Никаких разрешений для остальных участников эта запись не создаёт.
struct DepartureOrder {
    struct Entry {
        std::string robot, key;
        std::size_t anchor;
        std::vector<std::uint32_t> edges;
        bool same_path(const ProtectedRoute&) const;
        bool operator==(const Entry&) const = default;
        bool matches(const ProtectedRoute&) const;
    };
    std::vector<Entry> sequence;
    std::string map;
    std::uint32_t version{}, revision{};
    std::uint64_t epoch{};
    bool checked_exits = false; // При выборе лидера проверили выход каждого участника.
    bool issued(const ProtectedRoute& leader) const;
    std::optional<DepartureOrder> following() const;

    // Обе очереди уже выданы. У второго робота своя ревизия команды.
    bool follows(const DepartureOrder& previous) const {
        return checked_exits && previous.checked_exits && revision && previous.revision &&
            map == previous.map && version == previous.version && epoch == previous.epoch &&
            sequence.size() >= 3 && previous.sequence.size() == sequence.size() + 1 &&
            std::ranges::equal(sequence, std::span(previous.sequence).subspan(1));
    }
    bool precedes(const ProtectedRoute& self, std::span<const ReadyPassage> peers) const;
};

struct StoppedPassage;
struct PassageExit;
struct DepartureGeometry;

// Сохранённая очередь помогает выбрать следующий уже проверенный выезд.
// Она не продлевает base и не заменяет проверку резервов.
struct IssuedDepartures {
    const std::map<std::string, DepartureOrder>& orders;
    const std::map<std::string, ProtectedRoute>& bases;
    std::uint64_t epoch;
    const DepartureOrder* retain(const GrantWindow&, const DepartureGeometry&,
        std::span<const StoppedPassage>, PassageExit&, std::span<const std::size_t> selected,
        const std::function<bool(std::size_t, std::string_view)>& behind_leader) const;
};

// Пустая очередь означает, что больше никто не ждёт. Нет значения — оценка недоступна.
std::optional<OpposingQueue> opposing_clearance(const GrantWindow&, const ProtectedRoute& self,
                                                std::span<const ReadyPassage> peers);

// Есть ли в фактической base все согласованные рёбра до выхода.
const OpposingQueue::Passage* queued_passage(const OpposingQueue&, const ProtectedRoute& owner);

// Выданные выезды ещё занимают дорогу, но больше не входят в очередь заявок.
// Отделяем их на время расчёта. Текущего владельца проверяет follow_queued_exit.
OpposingQueue issued_exits(const OpposingQueue& agreed, const ProtectedRoute& self,
    std::span<const ProtectedRoute> held, const GrantWindow& window, std::string_view owner = {});
// Два разных состояния одного робота требуют нового расчёта.
bool include_exits(OpposingQueue& queue, const OpposingQueue& issued);

// Участок занял один из ранее учтённых встречных. Переносим только ожидание.
std::optional<DetourWait> follow_queued_exit(
    const DetourWait& wait, const ProtectedRoute& self, const ProtectedRoute& owner,
    const DetourObservation& state, const DetourTiming& timing);

// Это порядок ожидания. Разрешение на движение выдаёт только обычный шлюз.
struct GroupTurn {
    using Clock = std::chrono::steady_clock;
    static constexpr Time max_wait = 30'000;
    ProtectedRoute route;
    // route принадлежит ожидающему. Для встречного храним только путь до выхода.
    // Это намерение, резерв появится при успешной постановке ExtendMission.
    std::optional<ProtectedRoute> peer;
    const ProtectedRoute& first() const { return peer ? *peer : route; }
    bool terminal_exit = false;
    bool closing_leader = false;  // Ещё ждём общую готовность после закрытия лидера.
    GrantWindow::PassageEdges shared;
    std::string leader, key;
    std::size_t leave{};
    std::uint32_t exit_node{}, revision{};
    Clock::time_point until;
    std::vector<std::string> yielding;
    enum class Next { Replan, Hold, Grant };
    Next review(const Graph&, std::span<const TrafficOccupant>, std::span<const ProtectedRoute>,
                const DetourObservation&, Clock::time_point) const;
    using Submit = std::function<bool(const ProtectedRoute&, const GrantWindow::PassageEdges&)>;
    Next advance(const Graph&, std::span<const TrafficOccupant>, std::span<const ProtectedRoute>,
                 const DetourObservation&, Clock::time_point, const Submit&,
                 const std::function<bool()>& try_branch = {});
    bool active = true;
    std::vector<std::string> participants;
    std::uint64_t epoch{};
    struct Cost {
        Time finish{}, wait{};
        void add(Time drive, Time delay);
        bool beats(Cost other) const;
    } detour, direct, peers_first;
    // Используем остаток прежнего срока. Дальнейшее ожидание возможно
    // только после фактического продвижения лидера по этой же base.
    struct Progress { std::size_t reached; Clock::time_point limit; };
    std::optional<Progress> progress;
    std::optional<DepartureOrder> order;

    // Для двух встречных сохраняем полные намерения. route и peer содержат
    // только участки до выезда. Смена цели за выездом меняет цену объезда.
    struct Pair {
        ProtectedRoute a, b, owner;
        // Если оба порядка закрывают выезд, ждём конкретный следующий шаг.
        std::string departure_key;
        bool review_only() const { return !departure_key.empty(); }
        bool starting(const ProtectedRoute& base) const {
            return review_only() && base.robot == owner.robot && base.key == departure_key &&
                base.map == owner.map && base.version == owner.version && !base.reached &&
                !base.nodes.empty() && !owner.nodes.empty() && base.nodes.front() == owner.nodes.back();
        }
        bool matches(const ProtectedRoute& self, std::span<const ReadyPassage> ready) const {
            // С ростом времени ожидания ранг меняется. Маршрут остаётся прежним.
            return ready.size() == 1 && ready.front().path == b && self == a;
        }
    };
    std::optional<Pair> pair;
};

// Цена трёх вариантов до одной и той же цели и выхода всей встречной очереди.
struct ExitOrders {
    GroupTurn::Cost direct_first, queue_first, detour;
    bool prefer_queue() const {
        return queue_first.beats(detour) && !direct_first.beats(queue_first);
    }
};

// Независимость выезда от уже выданных base проверяет шлюз.
std::optional<ExitOrders> compare_exit_orders(const Graph&, const GrantWindow&,
    const ProtectedRoute&, const OpposingQueue&, Time release, Time detour);

std::optional<GroupTurn> group_detour(
    const GrantWindow& window, const ReadyPassage& self, const routing::Route& via,
    std::size_t grant, const ProtectedRoute& leader, const DetourObservation& motion,
    std::span<const ReadyPassage> peers, GroupTurn::Clock::time_point now,
    const FixedRouteGate::CanWait& safe, const DepartureOrder* order = nullptr,
    const DetourWait* waiting = nullptr,
    std::optional<GroupTurn::Clock::time_point> following_until = {});

} // namespace traffic
