#pragma once

#include "fleet/RecoverySnapshot.hpp"

namespace fleet_control::planning::dispatch {

using ExpectedAssignment = std::expected<std::optional<std::string>, RecoveryFault>;

struct RecoveryOwner {
    std::function<bool(runtime::Update)> post;
    runtime::Clock clock;
    snapshots::Milliseconds timeout;
    std::function<ExpectedAssignment(const std::string& robot)> assigned;
    std::function<std::optional<RecoveryInput>(const Mission&, const traffic_planning_core::PlanningEnvironment&)> input;
    // Версия ненулевая только для финала. Закрытие сверяется с записью Database независимо от ответа здесь.
    std::function<bool(const fms::v1::MissionStatus&, std::uint64_t, const std::string& verified_command)> publish;
    std::function<void(const std::string& robot, RecoveryFault)> report;
    std::function<bool(const Mission&)> requeue{};
};

// Один объект на карту. Все входы принимает владелец карты в цикле Control.
class RecoveryCycle {
public:
    RecoveryCycle(RecoveryOwner owner, RecoveryTransport transport, CommandChannel commands);
    [[nodiscard]] MapResult<> restart(MapPlanningContext& map, const std::string& instance,
                                      std::span<const std::string> roster, recovery::Cause cause);
    [[nodiscard]] MapResult<> interrupt(MapPlanningContext& map, const std::string& robot,
                                        recovery::Cause cause = recovery::Cause::LinkLost);
    // Вызывать после восстановления доступа к службам и при необходимости повторной сверки.
    void refresh(MapPlanningContext& map);
    void disconnect(MapPlanningContext& map);
    void departed(const std::string& robot);
    [[nodiscard]] const Inventory* inventory() const;
    // Передаётся копия State, уже принятого через post_state. Применяет только проверочный проход карты.
    void observed(MapPlanningContext& map, const snapshots::LiveState& sample);
    void reviewed(MapPlanningContext& map);
    [[nodiscard]] bool pending(const std::string& robot) const;

private:
    struct State;
    std::shared_ptr<State> state_;
};

} // namespace fleet_control::planning::dispatch
