#include "fleet/PlanningFleet.hpp"

#include "fleet/PlanningObservations.hpp"

#include <utility>
#include <variant>

namespace fleet_control::planning {
namespace {

namespace db = fms::database::v1;
namespace mission = mission_planning_core;

bool same_registration(const db::RobotSpec& a, const db::RobotSpec& b) {
    return a.robot_id() == b.robot_id() && a.manufacturer() == b.manufacturer() &&
           a.serial_number() == b.serial_number() && a.created_at().seconds() == b.created_at().seconds() &&
           a.created_at().nanos() == b.created_at().nanos();
}

snapshots::AssignmentAccess access_for(const db::RobotAvailability& value) {
    using enum mission::Availability;
    switch (value.state()) {
    case db::AVAILABILITY_STATE_IDLE:
        return {Ready, {}, {mission::MissionType::Work, mission::MissionType::ClearPath,
                            mission::MissionType::Parking, mission::MissionType::Charging}};
    case db::AVAILABILITY_STATE_NOT_READY:
        // Этот единственный отказ старого трекера не запрещает поездку к зарядной станции.
        if (value.reasons_size() == 1 && value.reasons(0).code() == "LOW_BATTERY")
            return {Ready, "LOW_BATTERY", {mission::MissionType::Charging}};
        return {Unavailable, value.reasons_size() ? value.reasons(0).code() : "NOT_READY", {}};
    case db::AVAILABILITY_STATE_BUSY: return {Busy, "BUSY", {}};
    case db::AVAILABILITY_STATE_CHARGING: return {Charging, "CHARGING", {}};
    default:
        return {Unavailable, value.reasons_size() ? value.reasons(0).code() : db::AvailabilityState_Name(value.state()), {}};
    }
}

std::optional<robot::Revision> announced(const fms::v1::RobotStatus& status) {
    if (!status.has_factsheet_received_at()) return {};
    return robot::factsheet_revision(status.factsheet_received_at());
}

} // namespace

PlanningFleet::PlanningFleet(PlanningMaps& maps, snapshots::Milliseconds timeout, Clock now,
                             RequestProfile request, PlanningMaps::Report report)
    : maps_(maps), timeout_(timeout), now_(std::move(now)), request_(std::move(request)), report_(std::move(report)) {}

void PlanningFleet::open_stream(std::string instance) {
    registry_ready(false);
    instance_ = std::move(instance);
    for (auto& [id, member] : members_) {
        if (member.excluded && member.map_id.empty()) continue;
        member.live.reset();
        member.loading = 0;
        member.access = {};
        member.retry_on_sync = false;
        member.awaiting_fresh = true;
        wait(id, member);
    }
}

void PlanningFleet::registry_ready(bool ready) {
    synchronized_ = ready;
    refresh_registry();
}

void PlanningFleet::refresh_registry() {
    maps_.set_registry_ready(synchronized_ && !instance_.empty() && unlocated_.empty());
}

void PlanningFleet::wait(const std::string& id, Member& member) {
    if (!member.map_id.empty()) maps_.wait_for(member.map_id, id);
    else if (unlocated_.insert(id).second) refresh_registry();
}

void PlanningFleet::change_registration(const std::string& id, Member& member) {
    wait(id, member);
    const auto* previous = maps_.context(member.map_id);
    const bool occupied = member.needs_reconciliation || (previous && previous->tracks_robot(id));
    auto map = std::move(member.map_id);
    member = {};
    if (occupied) {
        member.map_id = std::move(map);
        member.needs_reconciliation = true;
        report_(id, "registration changed while the former robot still occupies a map");
    }
}

void PlanningFleet::registered(const db::RobotSpec& spec) {
    const auto& id = spec.robot_id();
    auto& member = members_[id];
    if (spec.lifecycle() != db::ROBOT_LIFECYCLE_ACTIVE) {
        exclude(id);
        return;
    }
    if (member.spec) {
        if (!same_registration(*member.spec, spec)) change_registration(id, member);
        else if (!member.excluded && !member.retry_on_sync) return;
    }
    member.spec = spec;
    member.excluded = false;
    member.retry_on_sync = false;
    update(id, member);
}

void PlanningFleet::exclude(const std::string& id) {
    auto& member = members_[id];
    member.excluded = true;
    member.awaiting_fresh = true;
    member.live.reset();
    member.loading = 0;
    member.access = {mission::Availability::Unavailable, "EXCLUDED", {}};
    // Удаление регистрационной записи само по себе не подтверждает освобождение места.
    wait(id, member);
}

void PlanningFleet::keep_only(const std::set<std::string>& roster) {
    for (auto& [id, member] : members_) {
        if (roster.contains(id)) continue;
        if (!member.excluded) exclude(id);
    }
    // Удалённая регистрация без единого наблюдения не оставляет места на карте.
    std::erase_if(members_, [&](const auto& entry) {
        const auto& [id, member] = entry;
        if (roster.contains(id) || !member.map_id.empty()) return false;
        unlocated_.erase(id);
        return true;
    });
    refresh_registry();
}

void PlanningFleet::availability(const std::string& id, const db::RobotAvailability& value) {
    auto& member = members_[id];
    if (member.excluded) return;
    member.access = access_for(value);
    if (!member.live || !member.profile || member.map_id.empty()) return;
    if (auto* context = maps_.context(member.map_id)) {
        if (context->observation(id) && !context->set_access(id, member.access)) wait(id, member);
    }
}

bool PlanningFleet::locate(const std::string& id, Member& member, const std::string& map) {
    if (map.empty() || member.map_id == map) return true;
    maps_.wait_for(map, id);
    if (!member.map_id.empty()) {
        // Переход на другую карту требует сверки прежнего исполнения и общей зоны.
        wait(id, member);
        if (!member.needs_reconciliation) report_(id, "change of map requires reconciliation");
        member.needs_reconciliation = true;
        return false;
    }
    member.map_id = map;
    if (unlocated_.erase(id)) refresh_registry();
    return true;
}

void PlanningFleet::status(const fms::v1::RobotStatus& status) {
    if (instance_.empty() || status.robot_id().empty()) return;
    const auto& id = status.robot_id();
    auto& member = members_[id];
    if (member.live && snapshots::older_reading(status, *member.live)) return;
    if (!locate(id, member, status.pose().map_id())) return;
    const auto next = announced(status);
    if (next && member.revision > next) {
        member.awaiting_fresh = true;
        member.live.reset();
        member.loading = 0;
        return wait(id, member);
    }
    if (next && next != member.revision) {
        member.awaiting_fresh = member.revision.has_value() || member.awaiting_fresh;
        member.revision = next;
        member.loading = 0;
        member.profile.reset();
        member.retry_on_sync = false;
    }
    member.live = status;
    update(id, member);
}

void PlanningFleet::profile_received(const ProfileRequest& request, ProfileResult result) {
    const auto& id = request.spec.robot_id();
    const auto found = members_.find(id);
    if (found == members_.end()) return;
    auto& member = found->second;
    if (!request.token || member.loading != request.token || !member.spec || member.excluded ||
        !same_registration(*member.spec, request.spec)) return;
    member.loading = 0;
    if (!result || result->identity.factsheet_at != request.revision || result->identity.robot_id != id ||
        result->identity.manufacturer != request.spec.manufacturer() ||
        result->identity.serial_number != request.spec.serial_number()) {
        member.retry_on_sync = true;
        report_(id, result ? "factsheet revision mismatch" : "factsheet unavailable or invalid: " + result.error().field);
        return;
    }
    member.profile = std::move(*result);
    update(id, member);
}

void PlanningFleet::map_loaded(const std::string& id) {
    for (auto& [robot, member] : members_) {
        if (member.map_id == id) update(robot, member);
    }
}

void PlanningFleet::update(const std::string& id, Member& member) {
    if (!member.spec || !member.live || member.excluded || member.needs_reconciliation || member.map_id.empty() ||
        member.live->pose().map_id() != member.map_id) return wait(id, member);
    const auto at = announced(*member.live);
    if (!at) {
        member.awaiting_fresh = true;
        return wait(id, member);
    }
    if (member.loading || member.retry_on_sync) return wait(id, member);
    if (!member.profile || member.profile->identity.factsheet_at != *at) {
        wait(id, member);
        member.loading = ++request_sequence_;
        request_({*member.spec, *at, member.loading});
        return;
    }
    auto state = snapshots::read_live_state(instance_, *member.profile, *member.live);
    if (!state) {
        if (const auto* issue = std::get_if<robot::RobotIssue>(&state.error())) {
            if (member.invalid_field != issue->field) report_(id, "invalid robot field " + issue->field);
            member.invalid_field = issue->field;
        }
        member.awaiting_fresh = true;
        return wait(id, member);
    }
    auto* context = maps_.with_profile(member.map_id, id, member.profile->geometry);
    if (!context) return wait(id, member);
    const auto accepted = context->observe(std::move(*state), now_(), timeout_);
    if (!accepted || *accepted == snapshots::Change::OutOfOrder ||
        (member.awaiting_fresh && *accepted == snapshots::Change::Duplicate)) return wait(id, member);
    if (!context->set_access(id, member.access)) return wait(id, member);
    member.invalid_field.clear();
    member.awaiting_fresh = false;
    maps_.received(member.map_id, id);
}

} // namespace fleet_control::planning
