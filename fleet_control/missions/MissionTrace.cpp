#include "missions/MissionTrace.hpp"
#include "missions/Visits.hpp"

#include <utility>

namespace mission_trace {
namespace {

using nlohmann::json;

json text(const std::string& value) {
    return value.empty() ? json(nullptr) : json(value);
}

json links(const Mission& job) {
    const auto& trace = job.trace;
    json result{{"mapId", job.map_id}, {"mapInstanceId", text(trace.map_instance)},
                {"mapVersion", trace.map_version ? json(trace.map_version) : json(nullptr)},
                {"registrationId", text(trace.registration)}, {"assignmentAttemptId", text(trace.attempt_id)},
                {"stepIndex", job.current_step ? json(visits::index(job, *job.current_step)) : json(nullptr)}};
    if (job.service && !job.steps.empty()) {
        result["stationId"] = job.steps.front().node_id;
        result["arrivalNodeId"] = job.service->approach;
        result["serviceType"] = service_name(job.service->kind);
    }
    if (trace.command.is_object()) result.update(trace.command);
    if (job.state == "ASSIGNED" && !job.current_step) result["stepIndex"] = 0;
    const auto& step = result.at("stepIndex");
    if (step.is_number_integer()) {
        const auto index = static_cast<std::size_t>(job.current_step.value_or(0));
        if (index < job.steps.size()) result["targetId"] = job.steps[index].node_id;
    }
    return result;
}

std::string execution_wait(const Mission& job) {
    if (job.finished()) return {};
    if (job.state == "CANCELING") return "CANCEL_CONFIRMATION";
    if (job.state == "PAUSED") return "PAUSED";
    if (job.trace.command.is_object()) {
        const auto status = job.trace.command.value("outcome", "");
        if (status == "ORDER_UNKNOWN" || status == "ORDER_SENT") return "ORDER_CONFIRMATION";
        if (status == "ORDER_REJECTED") return "ORDER_REJECTED";
    }
    if (job.current_step && *job.current_step >= 0 && std::cmp_less(*job.current_step, job.step_states.size())) {
        const auto& step = job.step_states[*job.current_step];
        if (step.waiting_for_traffic) return "TRAFFIC";
        for (const auto& action : step.actions) {
            const auto state = action.value("status", "");
            const auto next = static_cast<std::size_t>(*job.current_step) + 1;
            if (state == "FINISHED" && next < job.steps.size() && job.steps[next].exchange_pick)
                return "DROP_CONFIRMATION";
            if (state == "RETRIABLE" || state == "FAILED") return "ACTION_ERROR";
            if (state == "RUNNING" || state == "INITIALIZING" || state == "PAUSED" || state == "WAITING")
                return "ACTION";
        }
    }
    if (job.trace.wait && !job.trace.wait->id.empty()) return "TRAFFIC";
    return {};
}

} // namespace

void wait(Mission& job, std::string reason, std::int64_t now, std::string id) {
    auto& current = job.trace.wait;
    if (reason.empty()) {
        current.reset();
        return;
    }
    if (current && current->reason == reason && current->id == id) return;
    const auto since = current && current->id == id ? current->since : now;
    current = MissionWait{std::move(reason), since, now, std::move(id)};
}

void enqueue(Mission& job, std::int64_t now) {
    auto& trace = job.trace;
    trace.queued_at = now;
    if (!job.service) trace.registration.clear();
    trace.attempt_id.clear();
    trace.assignment = nullptr;
    trace.candidates.reset();
    trace.command = nullptr;
    trace.wait.reset();
    job.confirmed_skips = 0;
    wait(job, job.requested_robot_id.empty() ? "AWAITING_ASSIGNMENT" : "WAITING_FOR_REQUESTED_ROBOT", now);
}

void transition(const Mission& before, Mission& job, std::int64_t now) {
    if (job.state == "QUEUED") {
        if (before.state != job.state) enqueue(job, now);
        return;
    }
    const auto step = before.current_step;
    const bool retry = step && step == job.current_step && *step >= 0 &&
                       std::cmp_less(*step, before.step_states.size()) && std::cmp_less(*step, job.step_states.size()) &&
                       before.step_states[*step].attempts != job.step_states[*step].attempts;
    if (!job.finished() && step && (step != job.current_step || retry)) {
        job.trace.command = nullptr;
        job.trace.wait.reset();
    }
    refresh_wait(job, now);
}

void refresh_wait(Mission& job, std::int64_t now) {
    auto reason = execution_wait(job);
    if (reason == "TRAFFIC" && job.trace.wait && !job.trace.wait->id.empty()) return;
    wait(job, std::move(reason), now);
}

std::vector<MissionEvent> history(const Mission* before, const Mission& job, const std::string& why) {
    auto events = mission_events(before, job, why);
    const auto& previous = before ? *before : job;
    const auto& context = job.trace.attempt_id.empty() && !previous.trace.attempt_id.empty() ? previous : job;
    for (auto& event : events) {
        auto details = links(context);
        details.update(event.details);
        event.details = std::move(details);
    }
    const auto add = [&](const Mission& owner, const std::string& type, json details) {
        auto data = links(owner);
        data.update(details);
        events.push_back({type, owner.robot_id, std::move(data)});
    };
    if (!job.trace.attempt_id.empty() && job.trace.assignment.is_object() &&
        (!before || job.trace.assignment != before->trace.assignment))
        add(job, "ASSIGNMENT_DECIDED", {{"assignment", job.trace.assignment}});
    const auto old = before ? before->trace.wait : std::nullopt;
    const auto& current = job.trace.wait;
    const bool changed = old && current && old->since == current->since && old->id == current->id &&
                         previous.trace.attempt_id == job.trace.attempt_id;
    if (old && old != current && !changed)
        add(previous.trace.attempt_id.empty() ? job : previous, "WAIT_ENDED",
            {{"reasonCode", old->reason}, {"waitId", text(old->id)}});
    if (current && old != current)
        add(job, changed ? "WAIT_CHANGED" : "WAIT_STARTED",
            {{"reasonCode", current->reason}, {"waitId", text(current->id)}});
    if (job.trace.command.is_object() && (!before || job.trace.command != before->trace.command))
        add(job, job.trace.command.at("outcome").get<std::string>(), json::object());
    for (auto& event : events) event.details["missionRevision"] = job.trace.revision;
    return events;
}

} // namespace mission_trace
