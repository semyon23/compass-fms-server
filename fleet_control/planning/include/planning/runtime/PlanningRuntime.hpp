#pragma once

#include "compass_config/FmsConfig.hpp"
#include "planning/MapPlanningContext.hpp"
#include "planning/metrics/PlanningMetrics.hpp"

#include <boost/asio/any_io_executor.hpp>
#include <boost/asio/io_context.hpp>

#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace fleet_control::planning::runtime {

using Clock = std::function<snapshots::ClockSample()>;
using ReportError = std::function<void(std::string_view, std::exception_ptr)>;
using Search = traffic_planning_core::GroupSearchOptions;
using Candidates = std::vector<mission_planning_core::Candidate>;

// Вызывается синхронно владельцем карты. Ссылку на контекст нельзя сохранять.
// Начало и завершение расчётов принадлежат циклу карты.
using Update = std::function<void(MapPlanningContext&)>;

enum class Target { Active, Replacement, Validation };

// Оба обработчика работают у владельца карты. Подготовка запросов не запускает RPC.
struct CommandSelection {
    std::function<std::vector<dispatch::Selection>(const dispatch::Offers&)> select;
    std::function<void(MapResult<dispatch::Tickets>)> complete;
};

struct Assess {
    snapshots::SnapshotContext settings;
    Search search;
    std::function<void(MapResult<>)> complete;
    Target target{Target::Active};
    std::optional<CommandSelection> commands{};
};

struct Assign {
    snapshots::SnapshotContext settings;
    assignment::Policy policy;
    std::function<Candidates(const assignment::Review&)> select;
    std::function<void(MapResult<assignment::Applied>)> complete;
};

using Request = std::variant<Update, Assess, Assign>;

struct MissionSelection {
    assignment::Policy policy;
    std::function<Candidates(const assignment::Review&)> select;
    std::function<void(MapResult<assignment::Applied>)> complete;
};

struct AutomaticPlanning {
    snapshots::SnapshotContext settings;
    Search search;
    std::function<void(MapResult<>)> assessed;
    std::optional<MissionSelection> missions{};
    std::function<void(MapResult<std::shared_ptr<const traffic_planning_core::DecisionValidation>>)> validated{};
    std::optional<CommandSelection> commands{};
    std::function<void(const movement::Status&)> published{};
};

// Параметры прошли проверку при чтении конфигурации. Часы и номер снимка задаёт владелец.
[[nodiscard]] Search search_options(const compass_config::Traffic& traffic);
[[nodiscard]] assignment::Policy assignment_policy(const compass_config::Missions& settings,
                                                    snapshots::Milliseconds approach_window);
[[nodiscard]] traffic_planning_core::BaseHorizon base_horizon(const compass_config::Traffic& traffic);
[[nodiscard]] AutomaticPlanning movement_cycle(const compass_config::Control& control,
                                                std::string dispatch_instance, double idle_tolerance_m,
                                                std::function<void(MapResult<>)> assessed);

// Обработчик видит результат каждого State до чтения следующего сообщения карты.
// Здесь можно подтвердить переход или действие в том же контексте.
using StateReceived = std::function<void(MapPlanningContext&, const std::string&,
                                         const MapResult<snapshots::Change>&)>;

// Только эти операции работают в пуле. Аргументы принадлежат неизменяемому снимку.
struct Calculations {
    std::function<MapReview(Calculation, const Search&)> assess =
        [](Calculation work, const Search& search) { return work->assess(search); };
    std::function<assignment::Review(assignment::Work)> assign =
        [](assignment::Work work) { return PlanningCoordinator{}.assign(std::move(work)); };
    // Вызывается в Control и в пуле. Часы снимка остаются только у владельца карты.
    metrics::Clock worker_clock = metrics::Steady::now;
};

[[nodiscard]] std::size_t worker_count(std::optional<std::uint32_t> planning_threads, unsigned hardware_threads);

// Все вызовы, включая остановку, выполняет поток io_context Control.
// Приём запросов и применение результатов остаются на этом же потоке.
class PlanningRuntime {
public:
    PlanningRuntime(boost::asio::io_context& control, const compass_config::Traffic& traffic,
                    Clock now, ReportError report, Calculations calculations = {});
    ~PlanningRuntime();
    PlanningRuntime(const PlanningRuntime&) = delete;
    PlanningRuntime& operator=(const PlanningRuntime&) = delete;

    [[nodiscard]] MapResult<> add(traffic_planning_core::PlanningEnvironment environment,
                                  std::optional<AutomaticPlanning> automatic = {});
    // Адаптеры входных данных работают на том же io_context, что и владелец карты.
    [[nodiscard]] PlanningRegistry& registry();
    [[nodiscard]] boost::asio::any_io_executor executor();
    [[nodiscard]] MapResult<> attach(const std::string& id, std::optional<AutomaticPlanning> automatic);
    void detach(const std::string& id);
    void reconfigure(const compass_config::Control& config);
    void notify(const std::string& id);

    // На автоматической карте запросы расчёта формирует только владелец.
    [[nodiscard]] bool post_state(snapshots::LiveState state, StateReceived received);
    [[nodiscard]] bool post(std::string_view map_id, Request request);

    // Чтение из цикла Control не ставит задание в очередь карты и не будит планировщик.
    [[nodiscard]] std::vector<movement::Route> routes(std::string_view map_id = {}) const;
    [[nodiscard]] std::optional<metrics::PlanningMetrics> measurements(std::string_view map_id) const;

    // Закрывает вход и отбрасывает невыполненные запросы и поздние ответы.
    // Деструктор дожидается уже начатых вычислений. io_context должен жить дольше.
    void stop();

private:
    struct Impl;
    std::shared_ptr<Impl> impl_;
};

} // namespace fleet_control::planning::runtime
