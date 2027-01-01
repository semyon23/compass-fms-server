#include "fleet/PlanningFleet.hpp"

#include "fleet/PlanningObservations.hpp"
#include "fleet/RobotMapPolicy.hpp"

#include <utility>
#include <variant>

namespace fleet_control::planning {
namespace {

namespace db = fms::database::v1;
namespace mission = mission_planning_core;

bool same_registration(const db::RobotSpec& a, const db::RobotSpec& b) {
    return a.registration_id() == b.registration_id() && a.robot_id() == b.robot_id() && a.manufacturer() == b.manufacturer() &&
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
        // Этот единственный отказ не запрещает поездку к зарядной станции.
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
    member.submitted = 0;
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
        else if (member.spec->config_revision() > spec.config_revision()) return;
        else if (member.spec->assigned_map_id() != spec.assigned_map_id()) {
            member.access = {mission::Availability::Unavailable, "WAITING_FOR_STATE", {}};
            if (auto* map = maps_.context(member.map_id)) restore_access(*map, id);
        } else if (!member.excluded && !member.retry_on_sync) {
            member.spec = spec;
            return;
        }
    }
    if (member.live && member.live->registration_id() != spec.registration_id()) change_registration(id, member);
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
    if (member.spec) {
        const auto issue = robot_map::restriction(*member.spec, member.live ? &*member.live : nullptr);
        if (!issue.empty()) member.access = {mission::Availability::Unavailable, issue, {}};
    }
    if (!member.live || !member.profile || member.map_id.empty() || !member.previous_map.empty()) return;
    if (auto* context = maps_.context(member.map_id)) {
        if (!context->recovering(id) && context->observation(id) && !context->set_access(id, member.access)) wait(id, member);
    }
}

TrafficRoster PlanningFleet::traffic_roster(const std::string& map) const {
    TrafficRoster result{instance_, {}, synchronized_ && !instance_.empty() && unlocated_.empty()};
    for (const auto& [id, member] : members_) {
        const bool present = member.map_id == map || member.previous_map == map;
        if (member.excluded || !member.spec || member.spec->registration_id().empty()) {
            if (present) result.complete = false;
            continue;
        }
        const auto& spec = *member.spec;
        const bool observed = member.live && member.live->has_pose() && member.live->pose().map_id() == map;
        if (!present && !observed && spec.assigned_map_id() != map) continue;
        auto& item = result.members[id];
        item.registration = spec.registration_id();
        item.profile_error = member.profile_error;
        item.assigned_map = spec.assigned_map_id();
        if (member.live && member.live->registration_id() == item.registration) item.status = member.live;
        // При повторной регистрации нельзя приписать новой машине защиту прежней.
        item.linked = present && !member.needs_reconciliation && member.previous_map.empty();
        item.synchronized = item.linked && confirmed_on(id, map) && observed && member.submitted != 0;
        if (!item.synchronized) result.complete = false;
    }
    return result;
}

bool PlanningFleet::confirmed_on(const std::string& id, const std::string& map) const {
    const auto it = members_.find(id);
    return it != members_.end() && !it->second.excluded && !it->second.needs_reconciliation &&
           it->second.previous_map.empty() && it->second.map_id == map && !it->second.awaiting_fresh;
}

bool PlanningFleet::may_reassign(const std::string& id) const {
    const auto it = members_.find(id);
    if (!synchronized_ || it == members_.end()) return false;
    const auto& member = it->second;
    if (member.excluded || member.needs_reconciliation || !member.previous_map.empty()) return false;
    if (member.map_id.empty()) return !member.live || !member.live->has_last_state_at();
    const auto* context = maps_.context(member.map_id);
    return context && context->can_change_map(id);
}

bool PlanningFleet::locate(const std::string& id, Member& member, const fms::v1::RobotStatus& status) {
    const auto& map = status.pose().map_id();
    if (map.empty() || member.map_id == map) return true;
    if (!member.map_id.empty() && member.spec && member.spec->assigned_map_id() == map &&
        !robot_map::after_assignment(*member.spec, status)) return false;
    maps_.wait_for(map, id);
    if (!member.map_id.empty()) {
        // Старую позицию сохраняем до приёма нового наблюдения контекстом целевой карты.
        if (member.spec && member.spec->assigned_map_id() == map && robot_map::after_assignment(*member.spec, status) &&
            status.localized() && status.connection() == fms::v1::CONNECTION_STATE_ONLINE &&
            status.observed_order().idle() && !robot_map::busy(status) && may_reassign(id)) {
            wait(id, member);
            member.previous_map = member.map_id;
            member.map_id = map;
            member.access = {mission::Availability::Unavailable, "WAITING_FOR_STATE", {}};
            return true;
        }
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
    if (member.spec && member.spec->registration_id() != status.registration_id()) return;
    if (member.excluded) return;
    if (member.live && snapshots::older_reading(status, *member.live)) return;
    if (!locate(id, member, status)) return;
    if (status.has_order_timing()) {
        const auto& timing = status.order_timing();
        const bool changed = !member.live || !member.live->has_order_timing() ||
            member.live->order_timing().queued_tick_us() != timing.queued_tick_us() ||
            member.live->order_timing().has_acknowledged_tick_us() != timing.has_acknowledged_tick_us();
        if (changed) {
            auto* map = maps_.context(member.map_id);
            const auto event = snapshots::order_timing(instance_, status);
            if (map && event) map->order_timing(id, *event);
        }
    }
    const auto next = announced(status);
    const auto document = status.factsheet_revision();
    if (next && (member.document_revision > document || (!document && member.revision > next))) {
        member.awaiting_fresh = true;
        member.live.reset();
        member.loading = 0;
        return wait(id, member);
    }
    if (next && (next != member.revision || document != member.document_revision)) {
        member.document_revision = document;
        member.awaiting_fresh = member.revision.has_value() || member.awaiting_fresh;
        member.revision = next;
        member.loading = 0;
        member.profile.reset();
        member.profile_error.clear();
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
        result->identity.document_revision != request.document_revision ||
        result->identity.manufacturer != request.spec.manufacturer() ||
        result->identity.serial_number != request.spec.serial_number()) {
        member.retry_on_sync = true;
        member.profile_error = result ? "factsheetRevision" : result.error().field;
        report_(id, result ? "factsheet revision mismatch" : "factsheet unavailable or invalid: " + result.error().field);
        return;
    }
    member.profile_error.clear();
    member.profile = std::move(*result);
    if (on_profile) on_profile(id);
    update(id, member);
}

const robot::RobotProfile* PlanningFleet::profile(const std::string& id) const {
    const auto it = members_.find(id);
    if (it == members_.end() || it->second.excluded || !it->second.profile) return nullptr;
    return &*it->second.profile;
}

double PlanningFleet::critical_level(const std::string& id) const {
    const auto* data = profile(id);
    return data ? data->charging.critical_percent.value_or(0.) : 0.;
}

std::vector<std::string> PlanningFleet::roster(const std::string& map) const {
    std::vector<std::string> robots;
    for (const auto& [id, member] : members_)
        if ((member.map_id == map || member.previous_map == map) && !member.excluded) robots.push_back(id);
    return robots;
}

void PlanningFleet::restore_access(MapPlanningContext& map, const std::string& id) {
    auto it = members_.find(id);
    if (it == members_.end() || it->second.map_id != map.environment().id.map_id ||
        map.recovering(id) || !map.observation(id)) return;
    if (!finish_transfer(id, it->second, map) || !map.set_access(id, it->second.access)) wait(id, it->second);
}

void PlanningFleet::map_loaded(const std::string& id) {
    for (auto& [robot, member] : members_) {
        if (member.map_id == id) update(robot, member);
    }
}

void PlanningFleet::update(const std::string& id, Member& member) {
    // Свежая регистрация ещё не получила ни одного State. Не останавливаем чужие карты.
    if (member.spec && member.spec->has_assigned_at() && member.map_id.empty() && member.live &&
        !member.live->has_last_state_at() && !member.live->has_pose() && !member.needs_reconciliation) {
        if (unlocated_.erase(id)) refresh_registry();
        return;
    }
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
        request_({*member.spec, *at, member.loading, member.document_revision});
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
    // Сначала соберём паспорта и полный список. До restart у карты нет сессии Dispatch.
    // Первый State пройдёт через канал после установки защиты, с исходной отметкой времени.
    if (submit && context->dispatch_instance().empty() && !context->inventory_ready()) {
        maps_.received(member.map_id, id);
        return;
    }
    const auto token = member.submitted = ++request_sequence_;
    if (!submit) {
        const auto result = context->observe(*state, now_(), timeout_);
        return accepted(*context, *state, result, token);
    }
    auto finish = [this, sample = *state, token](MapPlanningContext& map, const std::string&,
                                                 const MapResult<snapshots::Change>& result) {
        accepted(map, sample, result, token);
    };
    if (!submit(std::move(*state), std::move(finish))) wait(id, member);
}

bool PlanningFleet::finish_transfer(const std::string& id, Member& member, MapPlanningContext& map) {
    if (member.previous_map.empty()) return true;
    const auto* reading = map.observation(id);
    if (!reading || !member.spec || !member.live || member.spec->assigned_map_id() != member.map_id ||
        !robot_map::after_assignment(*member.spec, *member.live)) return false;
    const auto& facts = reading->state.facts;
    if (!facts.idle || facts.driving || facts.operating || facts.route_pending || facts.next_edge ||
        !facts.mission_id.empty() || facts.map_id != member.map_id ||
        !map.environment().network().nodes.contains(facts.node_id)) return false;
    auto* prior = maps_.context(member.previous_map);
    if (!prior || !prior->confirm_departure(id)) return false;
    const auto previous = std::exchange(member.previous_map, std::string{});
    maps_.received(previous, id);
    if (on_departure) on_departure(previous, id);
    return true;
}

void PlanningFleet::accepted(MapPlanningContext& map, const snapshots::LiveState& state,
                             const MapResult<snapshots::Change>& result, std::uint64_t token) {
    const auto& id = state.robot.motion.robot_id;
    const auto it = members_.find(id);
    if (it == members_.end() || state.stamp.session.dispatch_instance != instance_) return;
    auto& member = it->second;
    if (member.excluded || member.needs_reconciliation || member.map_id != state.facts.map_id ||
        member.submitted == 0) return;
    // Промежуточный State участвует в сверке, но не открывает карту за более поздний ввод.
    if (member.submitted != token) {
        if (on_sample && (map.recovering(id) || result)) on_sample(map, state);
        return;
    }
    if (!map.recovering(id)) {
        if (!result || *result == snapshots::Change::OutOfOrder ||
            (member.awaiting_fresh && *result == snapshots::Change::Duplicate)) return wait(id, member);
        if (!finish_transfer(id, member, map)) return wait(id, member);
        if (!map.set_access(id, member.access)) return wait(id, member);
    } else if (!on_sample) {
        return wait(id, member);
    }
    member.invalid_field.clear();
    member.awaiting_fresh = false;
    maps_.received(member.map_id, id);
    if (on_sample) on_sample(map, state);
}

} // namespace fleet_control::planning
