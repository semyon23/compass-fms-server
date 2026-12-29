#include "coordination/deadlocks/Resolution.hpp"
#include "coordination/deadlocks/Dependencies.hpp"
#include "coordination/deadlocks/Escape.hpp"
#include "coordination/deadlocks/WaitGraph.hpp"
#include <algorithm>

namespace traffic_planning_core::deadlocks {

void resolve(const PlanningRequest& request, PlanningResult& result, const CheckMoves& check) {
    auto& report = result.waiting;
    report.dependencies = dependencies(request, result);
    report.clearances = clearance_requests(request, result);
    const auto components = cycles(report.dependencies);
    if (components.empty()) return;

    const flow::Traffic traffic(request, result);
    EscapeSearch search(traffic, result, check);
    // Участнику цикла может потребоваться больше пути, чтобы освободить проезд.
    // Повторяем совместную проверку до первого такого места на его текущем маршруте.
    if (request.admission && request.admission->horizon) {
        flow::Manoeuvres exits;
        for (const auto& members : components) search.require_clear_exit(members, exits);
        if (!exits.empty()) result.flow = flow::review(request, result, {}, exits);
    }
    std::set<std::string> hold;
    for (const auto& members : components) {
        const auto& cycle = report.cycles.emplace_back(search.resolve(members));
        for (const auto& id : members) {
            if (cycle.action == CycleAction::Advance && id == cycle.robot_id) continue;
            if (result.flow.limits.contains(id)) hold.insert(id);
        }
    }
    // Не оставляем в пакете пробный подъезд к тупику, если цикл не имеет проверенного выхода.
    for (const auto& id : hold) {
        auto& limit = result.flow.limits.at(id);
        if (!limit.through || *limit.through <= limit.base_end) continue;
        limit.through = limit.base_end;
        limit.reason = FlowReason::WaitCycle;
        limit.blocker.reset();
    }
    for (auto& section : result.flow.sections) {
        std::erase_if(section.entries, [&](const auto& id) { return hold.contains(id); });
    }
}

} // namespace traffic_planning_core::deadlocks
