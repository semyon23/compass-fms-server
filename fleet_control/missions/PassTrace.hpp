#pragma once

#include "missions/BaseManager.hpp"
#include "missions/TrafficWakeup.hpp"
#include <functional>
#include <map>
#include <optional>
#include <set>
#include <string_view>

namespace traffic { struct StoppedPassage; struct PassageExit; struct DepartureComparison; struct RenewalCheck; }

namespace traffic::replay {

// Этап, на котором прекратили проверку предложения. Резерв от него не зависит.
enum class BaseCheck {
    Mission, CommandPending, Step, MissingPlanOrBase, Route, ReservationContext,
    PassageOrder, Start, Departure, Window, Stop, Reservation
};

// Один поток control. Номер прохода связывает расчёт с последующими выдачами.
// Отдельный счётчик событий сохраняет порядок даже при одинаковом времени.
class PassTrace {
public:
    using Writer = std::function<void(const std::string&)>;
    using Time = TrafficWakeup::Time;
    void configure(const std::string& missions, Writer write, Writer timing = {});
    void arm(Time now, Time due) noexcept;
    void begin(Time now = std::chrono::steady_clock::now(), TrafficWakeup::Batch batch = {}) noexcept;
    void ready(std::size_t candidates, Time now = std::chrono::steady_clock::now()) noexcept;
    void finish(std::string_view result, std::optional<std::size_t> reservations = {},
                Time now = std::chrono::steady_clock::now()) noexcept;
    // Время приёма измеряет control. Время из State не задаёт длительность прохода.
    void robot(const fms::v1::RobotStatus&, bool cancelled, Time received) noexcept;
    void update(const fms::dispatch::v1::MissionStatusUpdate&, std::string_view instance,
                Time received = std::chrono::steady_clock::now()) noexcept;
    std::uint64_t id() const noexcept { return pass_; }
    bool selected(const std::string& mission) const { return write_ && missions_.contains(mission); }
    void disable() noexcept { write_ = {}; timing_ = {}; }

    // apply может переместить grant и изменить резерв. До вызова сохраняем предложение.
    // Ошибки допуска и резервирования обрабатывает вызывающий код, как и без записи.
    auto attempt(const BaseGrant& grant, const BaseManager& bases, auto&& apply) {
        BaseCheck refusal = BaseCheck::Reservation;
        if (!selected(grant.request.mission_id())) return apply(refusal);
        const auto key = proposal(grant, bases);
        const auto accepted = apply(refusal);
        if (write_) outcome(key, bases, static_cast<bool>(accepted), refusal);
        return accepted;
    }

    void group(const std::string& mission, std::span<const StoppedPassage> members,
               const PassageExit& first, std::span<const std::size_t> order, bool retained) noexcept;
    // Расчёт тоже относится к диагностике. Отключённый журнал его не запускает.
    void compare(const std::string& mission, auto&& calculate) noexcept {
        if (!selected(mission)) return;
        try {
            if (const auto result = calculate()) comparison(mission, *result);
        } catch (...) {
            disable();
        }
    }
    void renewal(const std::string& mission, const ProtectedRoute& base, std::uint32_t revision,
                 std::string_view anchor, std::string_view proposed, const RenewalCheck& result) noexcept;
    void ranked(const std::string& mission, const ProtectedRoute& route, std::string_view after,
                std::size_t checked, std::size_t current) noexcept;
    void approach(const std::string& mission, std::string_view after,
                  std::span<const ProtectedRoute> held, bool clear) noexcept;

private:
    void comparison(const std::string& mission, const DepartureComparison& result) noexcept;
    struct Key { std::string mission, robot; };
    Key proposal(const BaseGrant&, const BaseManager&) noexcept;
    void outcome(const Key&, const BaseManager&, bool accepted, BaseCheck refusal) noexcept;
    void emit(const std::string& mission, const char* event, auto fill) noexcept;
    void timed(const char* type, std::uint64_t pass, Time at, auto fill) noexcept;

    // Обработчики работают в том же потоке. События пишем сразу, без очереди в памяти.
    struct Cycle {
        Time armed{}, due{}, start{};
        TrafficWakeup::Batch batch;
        std::optional<Time> ready;
        std::size_t inputs{}, candidates{};
        bool cancelled{};
    } cycle_;

    std::set<std::string> missions_;
    std::map<std::string, std::string> last_renewal_;
    Writer write_, timing_;
    std::uint64_t pass_ = 0, event_ = 0;
};

} // namespace traffic::replay
