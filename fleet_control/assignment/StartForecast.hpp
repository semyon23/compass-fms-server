#pragma once

#include "assignment/ReadyAllocation.hpp"

#include <unordered_map>

namespace assignment {

// Прогноз не резервирует робота. Заявка остаётся в QUEUED до обычного
// назначения свободному роботу с повторной проверкой выезда.
struct ArrivalWait {
    using Time = ReadyPairClock::time_point;
    std::string robot, order;
    std::uint32_t revision, version;
    Time deadline;
    std::optional<Time> sync_until{};
    // Учитываем подъезд после освобождения отдельно от срока завершения.
    std::optional<ApproachCost> after_release{};

    // Синхронизация может приблизить проверку, но не сдвинуть исходный срок.
    Time wake_at() const { return sync_until.value_or(deadline); }

    static bool eligible(const Mission& job) {
        return job.priority <= 1 && job.steps.size() >= 2 && comparable_move(job);
    }

    // Входящий робот уже прошёл проверку finishing_moves().
    static std::optional<ArrivalWait> begin(const Graph& graph, routing::Router& router,
        const Mission& job, const Start& incoming, const fms::v1::RobotStatus& state,
        double approach_seconds, Time now, std::optional<ApproachCost> after_release = {});

    std::optional<Time> review(const Graph& graph, const fms::v1::RobotStatus& state,
        bool confirmed, double approach_seconds, Time now);
};

// Первая заявка уезжает сразу. Срок для следующих заявок отсчитываем
// один раз от её назначения. Новый State не продлевает срок.
class StartBatches {
public:
    using Time = ReadyPairClock::time_point;
    void expire(Time now);
    void started(const Mission& job, Time now, std::int64_t wall_ms);
    std::optional<Time> until(const Mission& head, Time now,
                              std::size_t waiting, std::size_t idle) const;
private:
    struct Start {
        Time deadline;
        std::uint32_t priority;
        std::int64_t created;
    };
    std::unordered_map<std::string, Start> starts_;
};

struct GroupFinish {
    Allocation jobs;
    double seconds; // Оценка до конца последней миссии без будущих задержек.
};

// Возвращаемся к обычной очереди при защищённой заявке или старте на месте.
bool can_group(const Graph& graph, std::span<Mission* const> jobs,
               std::span<const Start> idle, const ReadyTurns& turns);

std::optional<GroupFinish> group_finish(std::vector<Costs> rows, std::span<const double> onward);

std::optional<GroupFinish> plan_group(const Graph& graph, routing::Router& router,
    const traffic::AssignmentTraffic& snapshot, std::span<Mission* const> jobs,
    std::span<const Start> idle, const std::function<bool(const Mission&, const Start&)>& admitted);

// Сравниваем два назначения одного IDLE на одном снимке, до записи в БД.
struct StartForecast {
    const traffic::AssignmentTraffic& snapshot;
    std::span<Mission* const> waiting;
    std::span<const Start> starts;
    const routing::Route& ordinary;   // Путь к первой точке старшей.
    const routing::Route& departure;  // Второй шаг местной заявки.
    const Allocation& normal;
    const Allocation& local;
    std::span<const Costs> costs;
};

enum class ForecastResult { Clear, Following, NoExit, NoApproach, CompetingJob, Slower };

ForecastResult review_start(const Graph& graph, routing::Router& router,
    const traffic::GrantWindow& window, const work_point::DepartureTraffic& state,
    const StartForecast& plan, const std::function<bool(std::string_view, std::uint32_t)>& can_wait);

} // namespace assignment
