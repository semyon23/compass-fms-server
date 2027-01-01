#include "missions/MissionCatalog.hpp"
#include "missions/MissionLifecycle.hpp"

#include <algorithm>
#include <utility>

bool MissionCatalog::accept(Mission mission) {
    if (!mission_lifecycle::valid_active(mission) || latest(mission.id)) return false;
    const auto id = mission.id;
    active_.emplace(id, Entry{mission, std::move(mission)});
    return true;
}

Mission* MissionCatalog::find(const std::string& id) {
    auto entry = active_.find(id);
    return entry == active_.end() ? nullptr : &entry->second.current;
}

const Mission* MissionCatalog::latest(const std::string& id) const {
    if (auto entry = active_.find(id); entry != active_.end()) return &entry->second.current;
    if (auto next = pending_.find(id); next != pending_.end()) return &next->second.mission;
    if (auto sent = writing_.find(id); sent != writing_.end()) return &sent->second.mission;
    return nullptr;
}

std::vector<Mission*> MissionCatalog::queue() {
    std::vector<Mission*> result;
    for (auto& [id, entry] : active_)
        if (entry.current.state == "QUEUED") result.push_back(&entry.current);
    std::ranges::sort(result, [](const Mission* a, const Mission* b) {
        return mission_lifecycle::queue_before(*a, *b);
    });
    return result;
}

std::vector<Mission*> MissionCatalog::active() {
    std::vector<Mission*> result;
    result.reserve(active_.size());
    for (auto& [id, entry] : active_) result.push_back(&entry.current);
    return result;
}

std::set<std::string> MissionCatalog::busy_robots() const {
    std::set<std::string> robots;
    for (const auto& [id, entry] : active_)
        if (!entry.current.robot_id.empty()) robots.insert(entry.current.robot_id);
    return robots;
}

void MissionCatalog::remember_visit(const Mission& mission) {
    if (mission.state != "COMPLETED" || !mission.finished_at_ms || mission.robot_id.empty() || mission.steps.empty())
        return;
    if (const auto* visit = last_visit(mission.robot_id); visit && visit->completed_at > *mission.finished_at_ms)
        return;
    visits_.insert_or_assign(mission.robot_id, MissionVisit{
        mission.map_id, mission.steps.back().node_id, *mission.finished_at_ms, mission.transit_yield});
}

const MissionVisit* MissionCatalog::last_visit(const std::string& robot) const {
    auto visit = visits_.find(robot);
    return visit == visits_.end() ? nullptr : &visit->second;
}

void MissionCatalog::publish(Mission& mission, std::int64_t now, const std::string& why,
                             std::uint64_t final_version) {
    const auto id = mission.id;
    auto& previous = active_.at(id).published;
    mission.updated_at_ms = now;
    auto& write = pending_[id];
    write.mission = mission;
    write.dispatch_final_version = final_version;
    auto events = mission_events(&previous, mission, why);
    if (!events.empty()) write.history.push_back({now, std::move(events)});
    if (mission.finished()) {
        if (final_version) remember_visit(mission);
        active_.erase(id);
    } else {
        previous = mission;
    }
}

const std::map<std::string, MissionCatalog::Write>& MissionCatalog::begin_batch() {
    // merge оставляет новые изменения в pending_, если прежняя запись того же ID ещё не подтверждена.
    writing_.merge(pending_);
    return writing_;
}

void MissionCatalog::acknowledge(const std::string& id) {
    writing_.erase(id);
}
