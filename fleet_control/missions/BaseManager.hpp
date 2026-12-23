#pragma once

#include "missions/BaseGrant.hpp"
#include "missions/ExtensionSchedule.hpp"

#include <map>
#include <set>
#include <span>

namespace execution_recovery { struct Grant; }

namespace traffic {

// Данные одного шага. Ссылки действуют только во время вызова track().
struct BaseStep {
    const std::string& mission;
    const std::string& robot;
    std::uint32_t attempt;
    std::size_t step;
    const fms::v1::MoveProgress& progress;
    std::span<const std::string> nodes, edges;
    bool last_step;
    bool last_move;
};

// Один поток control. Владеет резервами, командами продления и сроками отправки.
// Сетевые вызовы выполняются отдельно. Потеря ответа не снимает резерв.
class BaseManager {
public:
    using Routes = std::map<std::string, ProtectedRoute>;
    using Commands = std::map<std::string, ExtensionCommand>;
    using History = std::span<const execution_recovery::Grant>;
    using TimePoint = ExtensionSchedule::Time;
    const Routes& routes() const { return routes_; }
    const Commands& commands() const { return commands_; }

    // Можно добавить только новые рёбра после всей уже выданной части того же шага.
    static bool extends(const ProtectedRoute& old, const ProtectedRoute& next);

    // Устанавливаем команду, срок отправки и резерв до первого co_await.
    bool reserve(BaseGrant grant, const fms::v1::MoveProgress& previous, std::uint32_t attempt,
                 GrantDecision decision, std::vector<std::string> guards);
    // Откат возможен только для новой части ещё не записанного объезда.
    bool discard_detour(const std::string& robot, const fms::dispatch::v1::ExtendMissionRequest& request,
                        std::uint32_t attempt, bool staged);

    // Исполнитель повторно находит команду после каждого co_await.
    ExtensionCommand* pending(const std::string& id);
    ExtensionCommand* matching(const fms::dispatch::v1::ExtendMissionRequest& sent);
    void finish_command(const std::string& id);
    bool schedule(const std::string& id, TimePoint due);
    std::optional<std::string> take_ready(TimePoint now) { return schedule_.take_ready(now); }
    TimePoint next_due() const { return schedule_.next_due(); }

    // Обновление base по подтверждённому прогрессу или журналу.
    void track(const Graph&, const BaseStep&, History completed = {});
    void restore_missing(const ProtectedRoute& base);
    bool restore_terminal(const ProtectedRoute& base, History steps, bool preceding_complete);
    void handoff(const std::string& mission, const std::string& robot);
    void reject_start(const std::string& robot, const std::string& key);
    void release_finished(const std::set<std::string>& owners);

private:
    static bool prefix(const ProtectedRoute& old, const ProtectedRoute& next);
    Routes routes_;
    Commands commands_;
    ExtensionSchedule schedule_;
};

} // namespace traffic
