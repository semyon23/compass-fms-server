#include "missions/MissionCatalog.hpp"
#include "missions/MissionTrace.hpp"
#include "missions/MissionLifecycle.hpp"
#include "missions/MissionLoads.hpp"

#include <algorithm>
#include <utility>

namespace {

std::uint32_t current_attempt(const Mission& job) {
    if (!job.current_step || *job.current_step < 0 || !std::cmp_less(*job.current_step, job.step_states.size()))
        return 0;
    return job.step_states[*job.current_step].attempts;
}

} // namespace

bool MissionCatalog::accept(Mission mission) {
    if (!mission_lifecycle::valid_active(mission) || latest(mission.id)) return false;
    const auto id = mission.id;
    ++revisions_[mission.map_id];
    active_.emplace(id, Entry{mission, std::move(mission)});
    return true;
}

std::uint64_t MissionCatalog::revision(const std::string& map) const {
    const auto found = revisions_.find(map);
    return found == revisions_.end() ? 0 : found->second;
}

std::vector<const Mission*> MissionCatalog::queued_on(const std::string& map) const {
    std::vector<const Mission*> jobs;
    for (const auto& [id, entry] : active_) {
        const auto& job = entry.current;
        if (job.map_id == map && job.state == "QUEUED" && job.yield_from.empty())
            jobs.push_back(&job);
    }
    return jobs;
}

std::vector<const Mission*> MissionCatalog::services_on(const std::string& map) const {
    std::vector<const Mission*> jobs;
    for (const auto& [id, entry] : active_)
        if (entry.current.map_id == map && entry.current.service) jobs.push_back(&entry.current);
    return jobs;
}

bool MissionCatalog::bind(const Decisions& decisions) {
    if (decisions.assignments.empty() || decisions.revision != revision(decisions.map)) return false;
    auto busy = busy_robots();
    std::map<std::string, Mission> prepared;
    const auto stage = [&](const auto& change) -> Mission* {
        const auto* job = find(change.mission);
        if (!job || job->map_id != decisions.map || job->queued_at() != change.queued_at ||
            job->state != "QUEUED" || !job->yield_from.empty() || decisions.at < job->queued_at())
            return nullptr;
        auto [it, inserted] = prepared.try_emplace(job->id, *job);
        return inserted ? &it->second : nullptr;
    };
    for (const auto& pair : decisions.assignments) {
        auto* job = stage(pair);
        if (!job || !busy.insert(pair.robot).second ||
            !mission_lifecycle::assign(*job, pair.robot, decisions.at)) return false;
        job->trace.registration = pair.registration;
        job->trace.map_instance = pair.map_instance;
        job->trace.map_version = pair.map_version;
    }
    for (const auto& skip : decisions.skips) {
        auto* job = stage(skip);
        if (!job || !skip.count || skip.count < job->confirmed_skips) return false;
        job->confirmed_skips = skip.count;
    }

    // Сначала проверяем всю группу на копиях. До конца публикации цикл Control не отдаёт управление.
    for (auto& [id, job] : prepared) {
        auto& current = active_.at(id).current;
        current = std::move(job);
        publish(current, decisions.at, {}, 0);
    }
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

std::vector<const Mission*> MissionCatalog::active_on(const std::string& map) const {
    std::vector<const Mission*> result;
    for (const auto& [id, entry] : active_)
        if (entry.current.map_id == map && !entry.current.finished()) result.push_back(&entry.current);
    return result;
}

std::set<std::string> MissionCatalog::busy_robots() const {
    std::set<std::string> robots;
    for (const auto& [id, entry] : active_)
        if (!entry.current.robot_id.empty()) robots.insert(entry.current.robot_id);
    return robots;
}

const Mission* MissionCatalog::drop_source(const std::string& id) const {
    if (const auto* job = latest(id)) return job;
    const auto found = drops_.find(id);
    return found == drops_.end() ? nullptr : &found->second;
}

bool MissionCatalog::needs_drop(const std::string& id) const {
    for (const auto& [key, entry] : active_)
        for (const auto& step : entry.current.steps)
            if (mission_loads::drop_source(step) == id) return true;
    return false;
}

bool MissionCatalog::remember_drop(const Mission& source) {
    if (!source.finished() || drops_.contains(source.id) || !needs_drop(source.id)) return false;
    drops_.emplace(source.id, source);
    ++revisions_[source.map_id];
    return true;
}

void MissionCatalog::remember_visit(const Mission& mission) {
    if (mission.state != "COMPLETED" || !mission.finished_at_ms || mission.robot_id.empty() || mission.steps.empty())
        return;
    if (const auto* visit = last_visit(mission.robot_id); visit && visit->completed_at > *mission.finished_at_ms)
        return;
    if (mission.service) last_services_.insert_or_assign(mission.robot_id, mission);
    else last_services_.erase(mission.robot_id);
    visits_.insert_or_assign(mission.robot_id, MissionVisit{
        mission.map_id, mission.steps.back().node_id, *mission.finished_at_ms, mission.transit_yield,
        mission.id, mission.trace.registration, mission.trace.map_instance, mission.trace.map_version});
}

const Mission* MissionCatalog::last_service(const std::string& robot, const std::string& mission) const {
    const auto found = last_services_.find(robot);
    if (found == last_services_.end() || found->second.id != mission) return nullptr;
    return &found->second;
}

const MissionVisit* MissionCatalog::last_visit(const std::string& robot) const {
    auto visit = visits_.find(robot);
    return visit == visits_.end() ? nullptr : &visit->second;
}

void MissionCatalog::stage_write(Mission& mission, const Mission& previous, std::int64_t now,
                                 const std::string& why, std::uint64_t final_version) {
    ++mission.trace.revision;
    mission.updated_at_ms = now;
    auto& write = pending_[mission.id];
    write.mission = mission;
    write.dispatch_final_version = final_version;
    auto events = mission_trace::history(&previous, mission, why);
    if (!events.empty()) write.history.push_back({now, std::move(events)});
}

void MissionCatalog::record_trace(Mission& mission, std::int64_t now) {
    auto& previous = active_.at(mission.id).published;
    stage_write(mission, previous, now, {}, 0);
    previous = mission;
}

void MissionCatalog::publish(Mission& mission, std::int64_t now, const std::string& why,
                             std::uint64_t final_version) {
    const auto id = mission.id;
    auto& previous = active_.at(id).published;
    if (mission.current_step != previous.current_step || current_attempt(mission) != current_attempt(previous) ||
        mission.state != previous.state || mission.state == "QUEUED" || mission.finished() ||
        previous.robot_id != mission.robot_id)
        ++revisions_[mission.map_id];
    mission_trace::transition(previous, mission, now);
    stage_write(mission, previous, now, why, final_version);
    if (mission.finished()) {
        if (final_version && mission.service && !mission.robot_id.empty() && mission.state != "COMPLETED")
            last_services_.insert_or_assign(mission.robot_id, mission);
        if (final_version) remember_visit(mission);
        active_.erase(id);
        remember_drop(pending_.at(id).mission);
        for (const auto& step : pending_.at(id).mission.steps) {
            const auto& source = mission_loads::drop_source(step);
            if (!source.empty() && !needs_drop(source)) drops_.erase(source);
        }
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
    if (const auto sent = writing_.find(id); sent != writing_.end()) {
        remember_drop(sent->second.mission);
        writing_.erase(sent);
    }
}
