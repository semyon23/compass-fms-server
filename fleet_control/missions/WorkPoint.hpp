#pragma once

#include "missions/Mission.hpp"
#include "traffic/GrantWait.hpp"
#include "traffic/GrantWindow.hpp"
#include "traffic/ParkingExit.hpp"
#include "traffic/PointPassage.hpp"
#include "traffic/ServiceParking.hpp"

#include <functional>
#include <map>
#include <string_view>

namespace fms::v1 { class RobotStatus; }
namespace traffic { struct TransitPassage; struct DetourObservation; }

namespace work_point {

struct Visit {
    std::string map;
    std::string node;
    std::int64_t completed_at;
    std::optional<TransitYieldContext> transit_yield{};
};

// Время первого подтверждения на этой границе и в этой попытке.
class ApproachArrival {
public:
    void observe(traffic::GrantWait::Position position, std::uint64_t epoch, std::int64_t state_ms);
    std::optional<std::int64_t> at(traffic::GrantWait::Position position, std::uint64_t epoch) const;
    void reset() { observed_.reset(); }

private:
    struct Observation {
        traffic::GrantWait::Position position;
        std::uint64_t epoch;
        std::int64_t state_ms;
    };
    std::optional<Observation> observed_;
};

struct QueuePosition {
    bool issued = false;
    std::optional<std::int64_t> arrived_at;
};

using QueuePositionOf = std::function<QueuePosition(const Mission&, std::size_t)>;

struct QueueChoice {
    const Mission* first;
    bool contested = false;

    bool allows_entry(const Mission& mission, bool confirmed_boundary) const {
        return first == &mission && (!contested || confirmed_boundary);
    }
};

bool move_only(const Mission& mission);
bool simple_move(const Mission& mission);
bool same_move_queue(const Mission& first, std::size_t step, const Mission& other);
bool before(const Mission& left, const Mission& right, QueuePosition left_position = {},
            QueuePosition right_position = {});
std::optional<std::size_t> current_stop(const Mission& mission);
QueueChoice first_move(const Mission& mission, std::size_t step, std::span<Mission* const> active,
                       const QueuePositionOf& position = {});
bool can_assign_move(const Mission& mission, std::span<Mission* const> active);

// Хвост маршрута от подтверждённого места ожидания до цели шага.
bool final_approach(const Graph& graph, const traffic::GrantWindow& window,
                    std::span<const std::string> tail);

// Узлы от последнего подтверждённого State. В released входит текущий узел.
struct EntryPath {
    std::span<const std::string> nodes;
    std::size_t released;
    bool driving;
};

bool rolling_entry(const Graph& graph, const traffic::GrantWindow& window,
                   EntryPath lead, std::span<const EntryPath> peers,
                   const std::function<bool(std::string_view)>& free);

// Одна остановка обслуживает одну заявку из уже ожидавшей очереди.
bool already_served(const Mission& waiting, std::size_t step, const Visit* visit,
                    std::span<Mission* const> active = {});

std::string_view pickup_load(const MissionStep& step);
const std::string& drop_source(const MissionStep& step);
bool supplies(const Mission& source, const Mission& pickup, std::size_t step, bool completed);
bool load_fits(const Mission& mission, const fms::v1::RobotStatus& robot);

bool approach_cleared(const traffic::GrantWindow& window, std::span<const std::uint32_t> arrivals,
                      std::optional<std::uint32_t> actual, std::span<const std::uint32_t> held);

// Физические цели оставшихся шагов других миссий, включая заявки в очереди.
std::vector<std::uint32_t> remaining_arrival_nodes(const Graph& graph, std::span<Mission* const> active,
                                                  std::string_view departing_robot);

// Путь до ближайшего места по времени маршрута. Резервы и цели остаются
// доступны очереди, если поставить робота в выбранную точку.
std::optional<routing::Route> departure(
    const Graph& graph, routing::Router& router, const traffic::GrantWindow& window,
    std::uint32_t from, std::span<const std::uint32_t> occupied, std::span<const std::uint32_t> goals,
    std::span<const traffic::ParkingContinuation> continuations, std::span<const std::uint32_t> parked = {},
    const routing::Router::AllowEdge& clear = {}, const std::function<bool(std::uint32_t)>& can_park = {},
    std::size_t search_limit = 0, bool allow_corridor = false);

struct DepartureTraffic {
    std::span<const traffic::TrafficOccupant> occupants;
    const std::map<std::string, traffic::ProtectedRoute>& held;
    std::span<const std::uint32_t> goals;
    std::span<const traffic::ParkingContinuation> continuations;
};

// Только для полного снимка трафика. При повторной проверке служебного
// переезда допустима лишь уже выбранная точка.
struct NearbyExit {
    std::span<const traffic::TransitPassage> passages;
    std::optional<std::uint32_t> destination{};
    std::optional<traffic::ServiceVisit> visit{};
};

// Берём только поездку первого участника очереди по действующему плану.
std::optional<traffic::ServiceVisit> service_visit(const Graph& graph, std::uint32_t point,
    const Mission& guest, std::uint32_t attempt, const traffic::ProtectedRoute& base,
    std::span<const std::vector<std::string>> routes);

// Если задана остановка подходящего робота, проверяем выезд после его прибытия.
std::optional<routing::Route> departure_with_traffic(
    const Graph& graph, routing::Router& router, const traffic::GrantWindow& window,
    std::uint32_t from, std::string_view robot, const DepartureTraffic& traffic,
    std::optional<traffic::ProjectedStop> waiting = {}, const NearbyExit* nearby = nullptr);

// Разрешает только остановку на подходе. Настоящий выезд всегда проверяется заново.
bool approach_keeps_exit(
    const Graph& graph, routing::Router& router, const traffic::GrantWindow& window,
    std::uint32_t from, std::string_view robot, const DepartureTraffic& state,
    traffic::ProjectedStop waiting, const NearbyExit* nearby,
    const std::function<traffic::DetourObservation(const traffic::ProtectedRoute&)>& observe);

// Только для обычного назначения. Обгон с обязательным выездом не ждёт.
struct OnSiteWait {
    std::span<Mission* const> active;
    std::span<const traffic::TransitPassage> passages;
    std::function<traffic::DetourObservation(const traffic::ProtectedRoute&)> observe;
};

// Маршрут второго шага новой поездки от уже занятой первым шагом точки.
// Вызывающий код отдельно проверяет очередь и подтверждённую остановку.
std::optional<routing::Route> follow_up_route(
    const Mission& mission, const Graph& graph, routing::Router& router,
    const traffic::GrantWindow& window, std::uint32_t from, const std::string& robot,
    const DepartureTraffic& traffic, const std::function<bool(std::uint32_t)>& can_wait = {},
    const OnSiteWait* wait = nullptr);

} // namespace work_point
