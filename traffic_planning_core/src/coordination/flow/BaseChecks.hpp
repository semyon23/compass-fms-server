#pragma once

#include "coordination/flow/Trial.hpp"

#include <set>

namespace traffic_planning_core::flow {

SectionAccess access_to(const Traffic& traffic, const std::string& id, std::size_t section);

// Отдельно проверяем исходный путь и продолжение из совместного расписания.
struct BaseCheck {
    const Traffic& traffic;
    const Participant& robot;
    const PlanningResult& result;
    const Trial& trial;
    std::optional<FlowLimit> ceiling;
};

class BaseChecks {
public:
    BaseChecks(const PlanningRequest& request, PlanningResult& result);

    const BaseWatch* previous(const BaseCheck& check) const;
    void checked(const std::string& id);
    void remember(const BaseCheck& check, const FlowLimit& limit);

private:
    PlanningResult& target_;
    const BaseDependencies* prior_{};
    std::set<std::string, std::less<>> continuations_;
};

} // namespace traffic_planning_core::flow
