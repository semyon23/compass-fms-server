#pragma once

#include "coordination/flow/Trial.hpp"

namespace traffic_planning_core::flow {

SectionAccess access_to(const Traffic& traffic, const std::string& id, std::size_t section);

// Один набор проверок на расчёт. Пробные пакеты могут расширять его, но не меняют исходные зависимости.
class BaseChecks {
public:
    BaseChecks(const PlanningRequest& request, PlanningResult& result);

    const BaseWatch* previous(const Traffic& traffic, const Participant& robot, const PlanningResult& result,
                              const Trial& trial) const;
    void checked(const std::string& id);
    void remember(const Traffic& traffic, const Participant& robot, const PlanningResult& result,
                  const Trial& trial, const FlowLimit& limit);

private:
    PlanningResult& target_;
    const BaseDependencies* prior_{};
};

} // namespace traffic_planning_core::flow
