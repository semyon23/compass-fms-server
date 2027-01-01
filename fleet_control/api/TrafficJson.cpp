#include "api/TrafficResources.hpp"
#include "api/ServiceJson.hpp"
#include "api_json.hpp"

#include <google/protobuf/util/time_util.h>

#include <algorithm>
#include <chrono>
#include <format>
#include <set>

namespace fleet_control::planning::api {
namespace {

namespace traffic = traffic_planning_core;
using google::protobuf::util::TimeUtil;
using nlohmann::json;

json text_or_null(const std::string& value) {
    return value.empty() ? json(nullptr) : json(value);
}

const char* outcome(traffic::CommandOutcome value) {
    using enum traffic::CommandOutcome;
    switch (value) {
    case Installed: return "INSTALLED";
    case Unknown: return "UNKNOWN";
    case Accepted: return "ACCEPTED";
    case Rejected: return "REJECTED";
    case CancelledBeforeSend: return "CANCELLED_BEFORE_SEND";
    case NotIssued: return "NOT_ISSUED";
    }
    return "UNKNOWN";
}

} // namespace

const char* decision(traffic::Decision value) {
    using enum traffic::Decision;
    switch (value) {
    case Start: return "START";
    case Extend: return "EXTEND";
    case Keep: return "KEEP";
    case Reroute: return "REROUTE";
    case Wait: return "WAIT";
    case Blocked: return "BLOCKED";
    case NoRoute: return "NO_ROUTE";
    case InsufficientData: return "INSUFFICIENT_DATA";
    case SearchLimitReached: return "SEARCH_LIMIT_REACHED";
    }
    return "UNKNOWN";
}

const char* flow_reason(traffic::FlowReason value) {
    using enum traffic::FlowReason;
    switch (value) {
    case EndOfRoute: return "END_OF_ROUTE";
    case NoStop: return "NO_STOP";
    case UnsafeBase: return "UNSAFE_BASE";
    case InsufficientData: return "INSUFFICIENT_DATA";
    case PendingCommand: return "PENDING_COMMAND";
    case Occupied: return "OCCUPIED";
    case Spacing: return "SPACING";
    case Opposing: return "OPPOSING";
    case Draining: return "DRAINING";
    case Capacity: return "CAPACITY";
    case InconsistentFlow: return "INCONSISTENT_FLOW";
    case RequiredExit: return "REQUIRED_EXIT";
    case PlanChanged: return "PLAN_CHANGED";
    case ScheduledWait: return "SCHEDULED_WAIT";
    case WaitCycle: return "WAIT_CYCLE";
    case CommandLimit: return "COMMAND_LIMIT";
    case PassageOrder: return "PASSAGE_ORDER";
    case NoSchedule: return "NO_SCHEDULE";
    case BaseSufficient: return "BASE_SUFFICIENT";
    case TargetDistance: return "TARGET_DISTANCE";
    case BeforeCrossing: return "BEFORE_CROSSING";
    }
    return "UNKNOWN";
}

const char* held(movement::Hold value) {
    using enum movement::Hold;
    switch (value) {
    case EnvironmentChanged: return "ENVIRONMENT_CHANGED";
    case InvalidApproach: return "INVALID_APPROACH";
    case InvalidWindow: return "INVALID_WINDOW";
    case StaleState: return "STALE_STATE";
    case Unavailable: return "UNAVAILABLE";
    case PendingCommand: return "PENDING_COMMAND";
    case AwaitingProgress: return "AWAITING_PROGRESS";
    case PendingLoad: return "PENDING_LOAD";
    case Unreconciled: return "UNRECONCILED";
    case Stopped: return "STOPPED";
    case AtApproach: return "AT_APPROACH";
    case CoveredByBase: return "COVERED_BY_BASE";
    }
    return "UNKNOWN";
}

json base_reasons(traffic::Decision choice, const std::optional<traffic::BaseReview>& base) {
    json reasons = json::array();
    if (choice == traffic::Decision::Start) reasons.push_back("START");
    if (base) {
        if (base->threshold_reached) reasons.push_back("THRESHOLD");
        if (base->threshold_ahead) reasons.push_back("THRESHOLD_AHEAD");
        if (base->requested) reasons.push_back("NEW_BASE_REQUEST");
        if (base->last_chance()) reasons.push_back("LAST_CHANCE");
    }
    return reasons;
}

namespace {
json review_json(const TrafficSnapshot& snapshot, const movement::ReviewRecord& review) {
    return {{"at", utc(snapshot, review.at)}, {"result", decision(review.decision)},
            {"reasons", base_reasons(review.decision, review.base)}};
}

json issue_json(const TrafficSnapshot& snapshot, const movement::IssueRecord& issue) {
    json result{{"commandId", issue.command_id}, {"orderId", issue.order_id}, {"orderUpdateId", issue.order_update},
                {"sentAt", utc(snapshot, issue.sent_at)}, {"outcome", outcome(issue.outcome)},
                {"acknowledgedAt", nullptr}, {"beforeM", nullptr}, {"afterM", nullptr}};
    result["beforeEndSequenceId"] = issue.before_end ? json(2 * *issue.before_end) : json(nullptr);
    result["requestedEndSequenceId"] = 2 * issue.requested_end;
    result["afterEndSequenceId"] = issue.outcome == traffic::CommandOutcome::Accepted
        ? json(2 * issue.requested_end) : json(nullptr);
    if (issue.acknowledged_at) result["acknowledgedAt"] = utc(snapshot, *issue.acknowledged_at);
    if (issue.before_m) result["beforeM"] = *issue.before_m;
    if (issue.after_m) result["afterM"] = *issue.after_m;
    return result;
}

// Не у каждого решения есть путь. Например, поиск мог исчерпать лимит или команда была отклонена.
json decisions(const TrafficSnapshot& snapshot) {
    const auto& frame = snapshot.frame;
    auto items = json::array();
    for (const auto& [id, journey] : frame.journeys) {
        const auto* member = linked(snapshot, id);
        if (!member) continue;
        json item{{"registrationId", member->registration}, {"missionId", journey.mission},
                  {"assignmentAttemptId", snapshot.attempt(journey.mission)},
                  {"stepIndex", journey.step}, {"decision", nullptr}, {"reasonCode", nullptr},
                  {"lastReview", nullptr}, {"lastIssue", nullptr}};
        if (journey.history.review) item["lastReview"] = review_json(snapshot, *journey.history.review);
        if (journey.history.issue) item["lastIssue"] = issue_json(snapshot, *journey.history.issue);
        if (frame.review) {
            const auto& holds = frame.review->holds;
            if (const auto hold = holds.find(id); hold != holds.end()) item["reasonCode"] = held(hold->second);
            for (const auto& plan : frame.review->result().plans) {
                if (plan.robot_id != id || plan.request_id != journey.mission) continue;
                item["decision"] = decision(plan.decision);
                if (!holds.contains(id)) item["reasonCode"] = flow_reason(plan.reason);
                break;
            }
        }
        items.push_back(std::move(item));
    }
    return items;
}

json participant(const std::string& robot, const TrafficMember& member) {
    json result{{"robotId", robot}, {"registrationId", member.registration},
                {"assignedMapId", text_or_null(member.assigned_map)}, {"mapId", nullptr},
                {"positionAt", nullptr}, {"lastStateAt", nullptr}, {"connection", "UNKNOWN"},
                {"loadsKnown", false}, {"loads", nullptr}, {"confirmedMapVersion", nullptr}};
    if (!member.status) return result;
    const auto& live = *member.status;
    result["factsheetRevision"] = live.factsheet_revision() ? json(std::to_string(live.factsheet_revision())) : json(nullptr);
    result["profileErrorField"] = text_or_null(member.profile_error);
    auto connection = fms::v1::ConnectionState_Name(live.connection());
    if (connection.starts_with("CONNECTION_STATE_")) connection.erase(0, 17);
    result["connection"] = connection.empty() ? "UNKNOWN" : connection;
    if (live.has_last_state_at()) result["lastStateAt"] = TimeUtil::ToString(live.last_state_at());
    if (live.has_pose()) {
        result["mapId"] = text_or_null(live.pose().map_id());
        if (live.localized()) result["positionAt"] = result.at("lastStateAt");
    }
    if (live.observed_order().has_sample()) {
        const auto& sample = live.observed_order().sample();
        result["observationEpoch"] = sample.observation_epoch();
        result["headerId"] = sample.header_id();
        result["actionActive"] = sample.action_active();
        result["newBaseRequest"] = sample.new_base_request();
        result["lastNodeId"] = text_or_null(live.last_node_id());
        result["lastNodeSequenceId"] = live.observed_order().node_sequence();
    }
    result.update(inventory_json(live));
    result["loadsKnown"] = live.loads_observed();
    if (!live.loads_observed() && live.loads().empty()) result["loads"] = nullptr;
    for (auto& item : result["loads"]) {
        if (item.contains("loadPosition")) item["position"] = item.at("loadPosition");
        if (item.contains("massKg")) item["weightKg"] = item.at("massKg");
        if (item.at("loadId") == "") item["loadId"] = nullptr;
        if (item.at("loadType") == "") item["loadType"] = nullptr;
    }
    return result;
}

bool current_sample(const TrafficSnapshot& snapshot, const std::string& id, const TrafficMember& member) {
    if (!member.synchronized || !member.linked || !member.status || snapshot.frame.recovering.contains(id)) return false;
    if (!member.status->localized() || member.status->robot_id() != id ||
        member.status->registration_id() != member.registration ||
        member.status->pose().map_id() != snapshot.frame.environment->id.map_id) return false;
    const auto& live = *member.status;
    const auto seen = snapshot.frame.samples.find(id);
    if (seen == snapshot.frame.samples.end() || live.connection() != fms::v1::CONNECTION_STATE_ONLINE ||
        !live.has_last_state_at() || !live.observed_order().has_sample()) return false;
    const auto& stamp = seen->second;
    const auto& sample = live.observed_order().sample();
    return sample.factsheet_revision() == live.factsheet_revision() &&
           stamp.session.dispatch_instance == snapshot.roster.dispatch_instance &&
           stamp.session.observation_epoch == sample.observation_epoch() && stamp.header_id == sample.header_id() &&
           stamp.received_at.time_since_epoch().count() == TimeUtil::TimestampToMilliseconds(live.last_state_at()) &&
           stamp.received_at <= snapshot.captured.wall && snapshot.captured.wall - stamp.received_at < snapshot.timeout;
}

json visits(const std::vector<std::string>& nodes) {
    auto result = json::array();
    for (std::size_t i = 0; i < nodes.size(); ++i)
        result.push_back({{"nodeId", nodes[i]}, {"sequenceId", 2 * i}});
    return result;
}

void path_json(json& result, const traffic::TransportNetwork& network, const movement::Journey& journey,
               const movement::Route& route) {
    const auto* path = journey.pending ? &journey.pending->command->next :
                       journey.confirmed ? &journey.confirmed->issued : nullptr;
    auto nodes = route.nodes;
    auto edges = route.edges;
    if (path) {
        nodes = {path->origin};
        edges = path->edges;
        for (const auto& edge : edges) nodes.push_back(network.edges.at(edge).edge.to);
        result["executionId"] = path->id.order_id;
        result["executionRevision"] = path->id.revision;
        auto limits = json::array();
        for (const auto& speed : path->issued_speed_limits_mps)
            limits.push_back(speed ? json(*speed) : json(nullptr));
        const auto boundary = journey.confirmed ? journey.confirmed->issued.base_end : 0;
        result["issuedLimitsMps"] = json::array();
        result["pendingLimitsMps"] = json::array();
        for (std::size_t i = 0; i < limits.size(); ++i)
            result[i < boundary ? "issuedLimitsMps" : "pendingLimitsMps"].push_back(limits[i]);
    } else {
        if (!route.planned_nodes.empty())
            nodes.insert(nodes.end(), route.planned_nodes.begin() + 1, route.planned_nodes.end());
        edges.insert(edges.end(), route.planned_edges.begin(), route.planned_edges.end());
    }
    auto ordered = visits(nodes);
    if (journey.confirmed) {
        const auto& move = *journey.confirmed;
        result["confirmedEnd"] = ordered.at(move.issued.base_end);
        result["lastNodeId"] = move.confirmed_node;
        result["lastNodeSequenceId"] = 2 * move.confirmed_visit;
        result["confirmedOrderUpdateId"] = move.order_update;
    }
    if (journey.pending) {
        const auto& command = *journey.pending->command;
        result["pendingEnd"] = ordered.at(command.next.base_end);
        result["command"] = {{"commandId", journey.pending->command_id}, {"orderId", command.next.id.order_id},
                             {"orderUpdateId", command.order_update}, {"sentAt", nullptr}, {"acknowledgedAt", nullptr},
                             {"outcome", journey.unknown ? "UNKNOWN" : "INSTALLED"}};
    }
    result["visits"] = std::move(ordered);
    result["edgeIds"] = std::move(edges);
}

json route_json(const TrafficSnapshot& snapshot, const movement::Route& route,
                const movement::Journey& journey, const TrafficMember& member, bool fresh) {
    json result{{"robotId", route.robot_id}, {"registrationId", member.registration},
                {"missionId", route.mission_id}, {"stepIndex", route.step_index}, {"stepAttempt", journey.attempt},
                {"assignmentAttemptId", snapshot.attempt(journey.mission)}, {"executionId", nullptr}, {"goals", route.goals},
                {"arrivalNodeId", text_or_null(journey.arrival)}, {"confirmedEnd", nullptr}, {"pendingEnd", nullptr},
                {"progressSource", fresh ? route.progress_source : "last_known"}, {"command", nullptr},
                {"lastNodeId", nullptr}, {"lastNodeSequenceId", nullptr}, {"remainingBaseM", nullptr},
                {"calculatedAt", nullptr}, {"lastReview", nullptr}, {"lastIssue", nullptr}};
    path_json(result, snapshot.frame.environment->network(), journey, route);
    if (journey.history.review) result["lastReview"] = review_json(snapshot, *journey.history.review);
    if (const auto& issue = journey.history.issue) {
        result["lastIssue"] = issue_json(snapshot, *issue);
        if (!journey.pending || issue->command_id == journey.pending->command_id)
            result["command"] = result.at("lastIssue");
    }
    if (fresh && journey.confirmed && snapshot.frame.review) {
        const auto& review = snapshot.frame.review->result();
        for (const auto& motion : review.motion) {
            const auto distance = movement::remaining_base(motion, journey.confirmed->issued);
            if (!distance) continue;
            result["remainingBaseM"] = *distance;
            result["calculatedAt"] = utc(snapshot, review.now);
            break;
        }
    }
    return result;
}

} // namespace

std::string utc(snapshots::WallTime time) {
    return TimeUtil::ToString(TimeUtil::MillisecondsToTimestamp(time.time_since_epoch().count()));
}

std::string utc(const TrafficSnapshot& snapshot, snapshots::Milliseconds elapsed) {
    return utc(snapshot.captured.wall + (elapsed - snapshot.captured.elapsed));
}

const TrafficMember* linked(const TrafficSnapshot& snapshot, const std::string& robot) {
    const auto& members = snapshot.roster.members;
    auto found = members.find(robot);
    if (found == members.end() || !found->second.linked || found->second.registration.empty()) return nullptr;
    return &found->second;
}

nlohmann::json traffic_json(const TrafficSnapshot& snapshot) {
    const auto& frame = snapshot.frame;
    const auto& map = frame.environment->id;
    const auto now = snapshot.captured.wall;
    constexpr auto lifetime = std::chrono::seconds{2};
    auto until = now + lifetime;
    bool complete = frame.complete && snapshot.roster.complete;
    std::set<std::string> fresh;
    const auto source = frame.state->last_applied;
    auto participants = json::array();
    for (const auto& [id, member] : snapshot.roster.members) {
        auto item = participant(id, member);
        const bool current = current_sample(snapshot, id, member);
        item["chargingNow"] = current && member.status->has_power() ? json(member.status->power().charging()) : json(nullptr);
        item["stateOfCharge"] = member.status && member.status->has_power()
            ? json(member.status->power().state_of_charge()) : json(nullptr);
        if (current) {
            fresh.insert(id);
            until = std::min(until, frame.samples.at(id).received_at + snapshot.timeout);
            item["reconciliation"] = "CURRENT";
        } else {
            complete = false;
            item["reconciliation"] = frame.recovering.contains(id) ? "RECOVERING" : "AWAITING_CONFIRMATION";
        }
        if (const auto loss = frame.interruptions.find(id); loss != frame.interruptions.end() && member.linked) {
            const auto& event = loss->second->loss;
            item["recoveryId"] = std::format("{}/{}/{}/{}", snapshot.instance, snapshot.map_instance,
                                             member.registration, event.source.sequence);
            item["interruptedAt"] = utc(snapshot, event.at);
        }
        participants.push_back(std::move(item));
    }
    for (const auto& [id, record] : frame.state->reservations.robots)
        if (!fresh.contains(id) || record.unbounded) complete = false;
    for (const auto& [id, stamp] : frame.samples)
        if (!fresh.contains(id)) complete = false;
    auto routes = json::array();
    for (const auto& route : frame.status.routes) {
        const auto* member = linked(snapshot, route.robot_id);
        const auto journey = frame.journeys.find(route.robot_id);
        if (!member || journey == frame.journeys.end() || journey->second.mission != route.mission_id ||
            journey->second.step != static_cast<std::size_t>(route.step_index)) {
            complete = false;
            continue;
        }
        routes.push_back(route_json(snapshot, route, journey->second, *member, fresh.contains(route.robot_id)));
    }
    return {{"mapId", map.map_id}, {"mapInstanceId", snapshot.map_instance}, {"mapVersion", map.map_version},
            {"planningSequence", source ? json(source->sequence) : json(nullptr)},
            {"environmentRevision", map.revision}, {"instanceId", snapshot.instance}, {"revision", snapshot.revision},
            {"dispatchInstanceId", text_or_null(snapshot.roster.dispatch_instance)},
            {"capturedAt", utc(now)}, {"validUntil", utc(complete ? until : now)}, {"complete", complete},
            {"automation", automation_json(snapshot, complete)},
            {"visitsComplete", complete && snapshot.visits_complete}, {"stations", station_summary(snapshot, complete)},
            {"participants", std::move(participants)}, {"routes", std::move(routes)}, {"decisions", decisions(snapshot)},
            {"reservations", reservations_json(snapshot)}, {"waits", complete ? waits_json(snapshot) : json(nullptr)}};
}

} // namespace fleet_control::planning::api
