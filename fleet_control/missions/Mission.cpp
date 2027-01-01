#include "Mission.hpp"
#include "missions/Visits.hpp"

#include <array>
#include <chrono>
#include <cstdio>
#include <format>
#include <limits>
#include <set>
#include <stdexcept>

using nlohmann::json;

namespace {

constexpr std::array<const char*, 4> kPriorities = {"LOW", "NORMAL", "HIGH", "CRITICAL"};

// мс → "2026-11-08T10:00:00.123Z"
std::string iso(int64_t ms) {
    std::chrono::sys_time<std::chrono::milliseconds> point{std::chrono::milliseconds{ms}};
    return std::format("{:%FT%T}Z", point);
}

int64_t parse_iso(const std::string& text) {
    int year = 0, month = 0, day = 0, hour = 0, minute = 0, second = 0, millis = 0;
    if (std::sscanf(text.c_str(), "%4d-%2d-%2dT%2d:%2d:%2d.%3dZ", &year, &month, &day, &hour, &minute, &second,
                    &millis) != 7) {
        throw std::runtime_error("bad time: " + text);
    }
    using namespace std::chrono;
    const sys_days date = year_month_day{std::chrono::year{year}, std::chrono::month{static_cast<unsigned>(month)},
                                         std::chrono::day{static_cast<unsigned>(day)}};
    const auto point = date + hours{hour} + minutes{minute} + seconds{second} + milliseconds{millis};
    const auto value = point.time_since_epoch().count();
    if (iso(value) != text) throw std::invalid_argument("invalid mission timestamp " + text);
    return value;
}

json time_or_null(const std::optional<int64_t>& ms) {
    return ms ? json(iso(*ms)) : json(nullptr);
}

std::optional<int64_t> time_from(const json& value) {
    if (value.is_null()) {
        return std::nullopt;
    }
    return parse_iso(value.get<std::string>());
}

json string_or_null(const std::string& text) {
    return text.empty() ? json(nullptr) : json(text);
}

std::string string_from(const json& value) {
    return value.is_null() ? std::string{} : value.get<std::string>();
}

} // namespace

const char* service_name(ServiceKind kind) {
    switch (kind) {
    case ServiceKind::ClearPath: return "CLEAR_PATH";
    case ServiceKind::Parking: return "PARKING";
    case ServiceKind::Charging: return "CHARGING";
    }
    throw std::invalid_argument("invalid service kind");
}

namespace {

ServiceOrder read_service(const json& value) {
    const auto& type = value.at("type");
    for (const auto kind : {ServiceKind::ClearPath, ServiceKind::Parking, ServiceKind::Charging}) {
        if (type != service_name(kind)) continue;
        const auto& version = value.at("mapVersion");
        if (!version.is_number_unsigned() || version == 0) break;
        return {kind, value.at("approach").get<std::string>(), value.at("waitingFor").get<std::string>(),
                version.get<std::uint64_t>()};
    }
    throw std::invalid_argument("invalid service order");
}

}  // namespace

const char* priority_name(uint32_t priority) {
    return priority < kPriorities.size() ? kPriorities[priority] : "NORMAL";
}

std::optional<uint32_t> priority_from_name(const std::string& name) {
    for (uint32_t i = 0; i < kPriorities.size(); ++i) {
        if (name == kPriorities[i]) {
            return i;
        }
    }
    return std::nullopt;
}

bool valid_equipment(const std::vector<std::string>& codes) {
    std::set<std::string> seen;
    for (const auto& code : codes) {
        if (code.empty() || code.find_first_of(",\r\n") != std::string::npos ||
            code.find_first_not_of(" \t") != 0 || code.find_last_not_of(" \t") != code.size() - 1 ||
            !seen.insert(code).second) return false;
    }
    return true;
}

bool same_request(const Mission& a, const Mission& b) {
    if (visits::has_exchange(a) || visits::has_exchange(b))
        return same_request(visits::display(a), visits::display(b));
    if (a.trace.external_order != b.trace.external_order || a.trace.due_at != b.trace.due_at ||
        (!a.service && a.yield_from.empty() && !a.transit_yield && a.trace.source != b.trace.source) ||
        a.service != b.service || a.name != b.name || a.map_id != b.map_id || a.priority != b.priority ||
        a.required_equipment != b.required_equipment ||
        a.requested_robot_id != b.requested_robot_id || a.yield_from != b.yield_from ||
        a.transit_yield != b.transit_yield || a.steps.size() != b.steps.size()) {
        return false;
    }
    for (size_t i = 0; i < a.steps.size(); ++i) {
        if (a.steps[i].actions.size() != b.steps[i].actions.size()) return false;
        for (std::size_t j = 0; j < a.steps[i].actions.size(); ++j) {
            auto left = a.steps[i].actions[j];
            auto right = b.steps[i].actions[j];
            left.erase("actionId");
            right.erase("actionId");
            if (left != right) return false;
        }
        if (a.steps[i].node_id != b.steps[i].node_id ||
            a.steps[i].after_drop_mission_id != b.steps[i].after_drop_mission_id) {
            return false;
        }
    }
    return true;
}

namespace {

void write_trace(json& document, const Mission& job) {
    const auto& trace = job.trace;
    const auto legacy_service = !job.yield_from.empty() || job.transit_yield.has_value();
    document["kind"] = job.service ? service_name(job.service->kind) : legacy_service ? "CLEAR_PATH" : "PRODUCTION";
    document["source"] = job.service || legacy_service ? "SYSTEM" : trace.source;
    document["externalOrderId"] = string_or_null(trace.external_order);
    document["dueAt"] = string_or_null(trace.due_at);
    if (job.service) {
        switch (job.service->kind) {
        case ServiceKind::ClearPath: document["serviceReasonCode"] = "BLOCKING_ROUTE"; break;
        case ServiceKind::Parking: document["serviceReasonCode"] = "IDLE"; break;
        case ServiceKind::Charging: document["serviceReasonCode"] = "LOW_BATTERY"; break;
        }
    }
    document["relatedMissionId"] = job.service ? string_or_null(job.service->waiting_for)
        : job.transit_yield ? string_or_null(job.transit_yield->waiting_mission) : json(nullptr);
    document["queuedAt"] = iso(job.queued_at());
    document["assignmentMode"] = job.requested_robot_id.empty() ? "AUTOMATIC" : "REQUESTED";
    document["assignmentAttemptId"] = string_or_null(trace.attempt_id);
    document["assignmentAttempts"] = trace.attempts;
    document["registrationId"] = string_or_null(trace.registration);
    document["robotRegistrationId"] = document["registrationId"];
    document["mapInstanceId"] = string_or_null(trace.map_instance);
    document["mapVersion"] = trace.map_version ? json(trace.map_version) : json(nullptr);
    document["assignment"] = trace.assignment;
    document["lastCommand"] = trace.command;
    document["missionRevision"] = trace.revision;
    document["wait"] = nullptr;
    if (const auto& wait = trace.wait)
        document["wait"] = {{"since", iso(wait->since)}, {"reasonSince", iso(wait->reason_since)},
                            {"reasonCode", wait->reason}, {"waitId", string_or_null(wait->id)}};
}

MissionTrace read_trace(const json& doc) {
    MissionTrace result;
    result.source = doc.value("source", "UNKNOWN");
    result.external_order = string_from(doc.value("externalOrderId", json(nullptr)));
    result.due_at = string_from(doc.value("dueAt", json(nullptr)));
    result.queued_at = time_from(doc.value("queuedAt", json(nullptr)));
    result.attempts = doc.value("assignmentAttempts", std::uint64_t{});
    result.attempt_id = string_from(doc.value("assignmentAttemptId", json(nullptr)));
    result.registration = string_from(doc.value("registrationId", json(nullptr)));
    result.map_instance = string_from(doc.value("mapInstanceId", json(nullptr)));
    if (doc.contains("mapVersion") && !doc.at("mapVersion").is_null())
        result.map_version = doc.at("mapVersion").get<std::uint64_t>();
    result.assignment = doc.value("assignment", json(nullptr));
    result.command = doc.value("lastCommand", json(nullptr));
    result.revision = doc.value("missionRevision", std::uint64_t{});
    if (const auto it = doc.find("_assignmentCandidates"); it != doc.end() && it->is_array())
        result.candidates = std::make_shared<const json>(*it);
    if (const auto it = doc.find("wait"); it != doc.end() && it->is_object())
        result.wait = MissionWait{it->at("reasonCode").get<std::string>(),
                                  parse_iso(it->at("since").get<std::string>()),
                                  parse_iso(it->at("reasonSince").get<std::string>()),
                                  string_from(it->at("waitId"))};
    return result;
}

} // namespace

json execution_json(const Mission& mission) {
    json steps = json::array();
    for (const auto& step : mission.steps) {
        steps.push_back({{"nodeId", step.node_id}, {"actions", step.actions}});
        if (step.exchange_pick) steps.back()["exchangePick"] = true;
        if (!step.after_drop_mission_id.empty()) steps.back()["afterDropMissionId"] = step.after_drop_mission_id;
        if (!step.inferred_drop_mission_id.empty()) steps.back()["inferredDropMissionId"] = step.inferred_drop_mission_id;
    }
    json step_states = json::array();
    for (const auto& step : mission.step_states) {
        step_states.push_back({{"state", step.state},
                               {"startedAt", time_or_null(step.started_at_ms)},
                               {"finishedAt", time_or_null(step.finished_at_ms)},
                               {"waitingForTraffic", step.waiting_for_traffic},
                               {"actions", step.actions}});
        if (step.attempts) step_states.back()["attempts"] = step.attempts;
    }
    json document = {
        {"id", mission.id},
        {"name", mission.name},
        {"mapId", mission.map_id},
        {"priority", priority_name(mission.priority)},
        {"requestedRobotId", string_or_null(mission.requested_robot_id)},
        {"robotId", string_or_null(mission.robot_id)},
        {"steps", steps},
        {"state", mission.state},
        {"currentStep", mission.current_step ? json(*mission.current_step) : json(nullptr)},
        {"stepStates", step_states},
        {"error", mission.error ? json{{"code", mission.error->code}, {"message", mission.error->message}}
                                : json(nullptr)},
        {"createdAt", iso(mission.created_at_ms)},
        {"assignedAt", time_or_null(mission.assigned_at_ms)},
        {"startedAt", time_or_null(mission.started_at_ms)},
        {"finishedAt", time_or_null(mission.finished_at_ms)},
        {"updatedAt", iso(mission.updated_at_ms)},
        {"createdBy", nullptr},   // авторизации пока нет
    };
    write_trace(document, mission);
    if (const auto& trip = mission.service)
        document["service"] = {{"type", service_name(trip->kind)}, {"approach", trip->approach},
                               {"waitingFor", trip->waiting_for}, {"mapVersion", trip->map_version}};
    if (!mission.required_equipment.empty()) document["requiredEquipment"] = mission.required_equipment;
    if (mission.confirmed_skips) document["confirmedSkips"] = mission.confirmed_skips;
    if (!mission.yield_from.empty()) document["yieldFrom"] = mission.yield_from;
    if (const auto& yield = mission.transit_yield) {
        document["transitYield"] = {{"waitingMissionId", yield->waiting_mission}, {"base", yield->base},
                                    {"revision", yield->revision}, {"untilMs", yield->until_ms}};
    }
    return document;
}

json mission_json(const Mission& mission) {
    return visits::has_exchange(mission) ? execution_json(visits::display(mission)) : execution_json(mission);
}

Mission mission_from_json(const json& doc) {
    const auto& execution = doc.contains("_execution") ? doc.at("_execution") : doc;
    Mission mission;
    mission.id = doc.at("id").get<std::string>();
    mission.name = doc.at("name").get<std::string>();
    if (doc.contains("service")) mission.service = read_service(doc.at("service"));
    mission.map_id = doc.at("mapId").get<std::string>();
    const auto priority = priority_from_name(doc.at("priority").get<std::string>());
    if (!priority) throw std::invalid_argument("invalid mission priority");
    mission.priority = *priority;
    if (!execution.at("steps").is_array() || !execution.at("stepStates").is_array())
        throw std::invalid_argument("invalid mission steps");
    mission.requested_robot_id = string_from(doc.at("requestedRobotId"));
    mission.required_equipment = doc.value("requiredEquipment", std::vector<std::string>{});
    if (!valid_equipment(mission.required_equipment)) throw std::invalid_argument("invalid requiredEquipment");
    if (const auto count = doc.find("confirmedSkips"); count != doc.end()) {
        if (!count->is_number_integer() || *count < 0 ||
            count->get<std::uint64_t>() > std::numeric_limits<std::size_t>::max())
            throw std::invalid_argument("invalid confirmedSkips");
        mission.confirmed_skips = count->get<std::size_t>();
    }
    mission.robot_id = string_from(doc.at("robotId"));
    mission.yield_from = doc.value("yieldFrom", std::string{});
    if (const auto yield = doc.find("transitYield"); yield != doc.end()) {
        mission.transit_yield = TransitYieldContext{yield->at("waitingMissionId").get<std::string>(),
            yield->at("base").get<std::string>(), yield->at("revision").get<std::uint32_t>(),
            yield->at("untilMs").get<std::int64_t>()};
    }
    for (const auto& step : execution.at("steps")) {
        mission.steps.push_back({step.at("nodeId").get<std::string>(), step.at("actions"),
                                 step.value("afterDropMissionId", std::string{}),
                                 step.value("inferredDropMissionId", std::string{}), step.value("exchangePick", false)});
        const auto& pick = mission.steps.back();
        if (pick.exchange_pick) {
            if (mission.steps.size() < 2) throw std::invalid_argument("orphaned exchange pick");
            const auto& drop = mission.steps[mission.steps.size() - 2];
            if (drop.exchange_pick || drop.node_id != pick.node_id || drop.actions.size() != 1 ||
                pick.actions.size() != 1 || drop.actions.at(0).at("actionType") != "drop" ||
                pick.actions.at(0).at("actionType") != "pick")
                throw std::invalid_argument("invalid exchange steps");
            auto combined = drop;
            combined.actions.push_back(pick.actions.front());
            if (!visits::exchange_error(combined).empty()) throw std::invalid_argument("invalid exchange actions");
        }
    }
    mission.state = doc.at("state").get<std::string>();
    if (!execution.at("currentStep").is_null()) {
        const auto& index = execution.at("currentStep");
        if (!index.is_number_integer() || index < 0 || index > std::numeric_limits<int>::max())
            throw std::invalid_argument("invalid current step");
        mission.current_step = index.get<int>();
    }
    for (const auto& step : execution.at("stepStates")) {
        StepState state;
        state.state = step.at("state").get<std::string>();
        state.started_at_ms = time_from(step.at("startedAt"));
        state.finished_at_ms = time_from(step.at("finishedAt"));
        state.waiting_for_traffic = step.at("waitingForTraffic").get<bool>();
        state.actions = step.at("actions");
        if (const auto count = step.find("attempts"); count != step.end()) {
            if (!count->is_number_integer() || *count < 0 || *count > std::numeric_limits<std::uint32_t>::max())
                throw std::invalid_argument("invalid step attempts");
            state.attempts = count->get<std::uint32_t>();
        }
        mission.step_states.push_back(std::move(state));
    }
    if (const json& error = doc.at("error"); !error.is_null()) {
        mission.error = MissionError{error.at("code").get<std::string>(), error.at("message").get<std::string>()};
    }
    mission.trace = read_trace(doc);
    mission.created_at_ms = parse_iso(doc.at("createdAt").get<std::string>());
    mission.assigned_at_ms = time_from(doc.at("assignedAt"));
    mission.started_at_ms = time_from(doc.at("startedAt"));
    mission.finished_at_ms = time_from(doc.at("finishedAt"));
    mission.updated_at_ms = parse_iso(doc.at("updatedAt").get<std::string>());
    return mission;
}

std::vector<MissionEvent> mission_events(const Mission* before, const Mission& after, const std::string& why) {
    if (visits::has_exchange(after)) {
        const auto prior = before ? std::optional{visits::display(*before)} : std::nullopt;
        return mission_events(prior ? &*prior : nullptr, visits::display(after), why);
    }
    // Робот события — назначенный; сняли (вернулась в очередь) — тот, от которого она ушла
    const std::string robot = after.robot_id.empty() && before ? before->robot_id : after.robot_id;

    std::vector<MissionEvent> state;
    if (!before || before->state != after.state) {
        json details = {{"state", after.state}};
        if (!why.empty()) {
            details["reason"] = why;
        }
        if (after.state == "FAILED" && after.error) {
            details["error"] = {{"code", after.error->code}, {"message", after.error->message}};
        }
        state.push_back({"STATE", robot, details});
    }

    std::vector<MissionEvent> steps;
    for (size_t i = 0; i < after.step_states.size(); ++i) {
        const StepState& now = after.step_states[i];
        const StepState* was = before && i < before->step_states.size() ? &before->step_states[i] : nullptr;
        const int index = static_cast<int>(i);
        // Старые документы не хранят attempts. Первое уточнение счётчика не повторяет историю.
        const bool new_attempt = was && was->attempts && was->attempts != now.attempts;

        // Действия: новый статус — событие. WAITING — ещё не начиналось, не событие
        std::vector<MissionEvent> actions;
        for (const json& action : now.actions) {
            const std::string status = action.value("status", "");
            const std::string id = action.value("actionId", "");
            if (status.empty() || status == "WAITING") {
                continue;
            }
            bool same = false;
            if (was && !new_attempt) {
                for (const json& old : was->actions) {
                    if (old.value("actionId", "") == id && old.value("status", "") == status) {
                        same = true;
                    }
                }
            }
            if (!same) {
                actions.push_back({"ACTION", robot, {{"stepIndex", index}, {"actionId", id},
                                                     {"actionType", action.value("actionType", "")},
                                                     {"status", status}}});
                if (now.attempts) actions.back().details["attempts"] = now.attempts;
            }
        }

        // Шаг: новое состояние — событие. Не начинался и отменён вместе с миссией — не событие: это видно по миссии
        const std::string old_state = was ? was->state : "PENDING";
        const bool restarted = new_attempt && now.state == "RUNNING";
        const bool step_changed = restarted || (old_state != now.state &&
            !(old_state == "PENDING" && now.state == "CANCELED"));
        MissionEvent step{"STEP", robot, {{"stepIndex", index}, {"state", now.state}}};
        if (now.attempts) step.details["attempts"] = now.attempts;
        if (step_changed && now.state == "RUNNING") {
            steps.push_back(step);   // шаг начался — до его действий
        }
        steps.insert(steps.end(), actions.begin(), actions.end());
        if (step_changed && now.state != "RUNNING") {
            steps.push_back(step);   // шаг закончился — после его действий
        }
    }

    // Миссия закончилась — её событие последним, иначе (началась, идёт) — первым
    if (after.finished()) {
        steps.insert(steps.end(), state.begin(), state.end());
        return steps;
    }
    state.insert(state.end(), steps.begin(), steps.end());
    return state;
}
