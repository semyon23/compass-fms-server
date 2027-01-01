#include "api/PlanningMetricsJson.hpp"
#include "api/TrafficResources.hpp"

#include <google/protobuf/util/time_util.h>

#include <algorithm>
#include <charconv>
#include <numeric>

namespace fleet_control::planning::api {
namespace {
using nlohmann::json;
using google::protobuf::util::TimeUtil;
using snapshots::WallTime;
namespace traffic = traffic_planning_core;

std::optional<WallTime> parse_time(const std::string& value) {
    google::protobuf::Timestamp time;
    if (!TimeUtil::FromString(value, &time) || time.seconds() < 0 || time.nanos() % 1'000'000) return {};
    return WallTime{snapshots::Milliseconds{TimeUtil::TimestampToMilliseconds(time)}};
}

std::string cycle_id(std::uint64_t number) { return "p" + std::to_string(number); }

const char* trigger(metrics::Trigger cause) {
    using enum metrics::Trigger;
    switch (cause) {
    case State: return "STATE";
    case Deadline: return "MOTION_DEADLINE";
    case Expired: return "STATE_EXPIRED";
    case Validation: return "REVALIDATION";
    case Recovery: return "RECOVERY";
    case Inputs: return "INPUTS_CHANGED";
    }
    return "UNKNOWN";
}

const char* completion(metrics::Completion result) {
    using enum metrics::Completion;
    switch (result) {
    case Applied: return "APPLIED";
    case Outdated: return "OUTDATED";
    case Failed: return "FAILED";
    }
    return "UNKNOWN";
}

json failure(const metrics::Group& group) {
    if (!group.failure) return nullptr;
    using enum traffic::PlanningError;
    switch (*group.failure) {
    case SearchLimitReached: return "SEARCH_LIMIT_REACHED";
    case NoCompatibleSchedule: return "NO_COMPATIBLE_SCHEDULE";
    case NoRoute: return "NO_ROUTE";
    case RouteOutOfRange: return "ROUTE_OUT_OF_RANGE";
    case RouteBlocked: return "ROUTE_BLOCKED";
    case StartBlocked: return "START_BLOCKED";
    default: return "PLANNING_ERROR";
    }
}

json sample(const snapshots::StateStamp& stamp) {
    return {{"registrationId", stamp.registration}, {"dispatchInstanceId", stamp.session.dispatch_instance},
            {"observationEpoch", stamp.session.observation_epoch}, {"headerId", stamp.header_id},
            {"receivedAt", utc(stamp.received_at)}};
}

std::optional<double> plan_ms(const metrics::Cycle& cycle) {
    if (!cycle.runtime) return {};
    return std::chrono::duration<double, std::milli>(*cycle.runtime).count();
}

using metrics::Outcome;

const char* label(Outcome value) {
    using enum Outcome;
    switch (value) {
    case None: return "NO_COMMAND";
    case Installed: return "INSTALLED";
    case Cancelled: return "CANCELLED_BEFORE_SEND";
    case Unverified: return "SEND_UNCONFIRMED";
    case Pending: return "AWAITING_ACK";
    case Accepted: return "ACKNOWLEDGED";
    case Rejected: return "REJECTED";
    case VerifiedWithoutTiming: return "ACCEPTED_WITHOUT_TIMING";
    }
    return "UNKNOWN";
}

json participant(const metrics::Cycle& cycle, const std::string& robot, const metrics::Participant& row) {
    json data{{"robotId", robot}, {"missionId", row.mission}, {"registrationId", nullptr},
              {"decision", nullptr}, {"reasonCode", nullptr}, {"baseChecked", row.checked},
              {"baseReasons", json::array()}, {"beforeM", nullptr}, {"afterM", nullptr},
              {"wait", nullptr}, {"outcome", label(outcome(row))}, {"commandId", nullptr},
              {"orderQueuedAt", nullptr}, {"acknowledgedAt", nullptr},
              {"stateToOrderMs", nullptr}, {"orderToAckMs", nullptr}};
    if (row.sample) {
        data["registrationId"] = row.sample->registration;
        data["sample"] = sample(*row.sample);
    }
    if (row.decision) {
        data["decision"] = decision(*row.decision);
        if (row.checked) data["baseReasons"] = base_reasons(*row.decision, row.base);
    }
    if (row.hold) data["reasonCode"] = held(*row.hold);
    else if (row.reason) data["reasonCode"] = flow_reason(*row.reason);
    if (row.remaining_m) data["beforeM"] = *row.remaining_m;
    if (row.wait) {
        data["wait"] = {{"reasonCode", movement::wait_code(*row.wait)}, {"elapsedMs", nullptr}};
        if (cycle.started.elapsed >= row.wait->since)
            data["wait"]["elapsedMs"] = (cycle.started.elapsed - row.wait->since).count();
    }
    if (!row.command) return data;
    const auto& cmd = *row.command;
    data["commandId"] = cmd.id;
    data["orderId"] = cmd.order;
    data["orderUpdateId"] = cmd.update;
    data["executionId"] = cmd.order;
    data["executionRevision"] = cmd.revision;
    data["checkedOn"] = cycle_id(cmd.checked_on);
    data["requestedEnd"] = cmd.end;
    if (cmd.after_m) data["afterM"] = *cmd.after_m;
    if (!cmd.delivery) return data;
    data["orderQueuedAt"] = utc(cmd.delivery->queued_at);
    const auto elapsed = delays(cycle, row);
    if (elapsed.to_order) data["stateToOrderMs"] = *elapsed.to_order;
    if (elapsed.to_ack) {
        data["acknowledgedAt"] = utc(*cmd.delivery->ack_at);
        data["ackHeaderId"] = cmd.delivery->header;
        data["orderToAckMs"] = *elapsed.to_ack;
    }
    return data;
}

json describe(const metrics::Cycle& cycle) {
    json data{{"cycleId", cycle_id(cycle.id.sequence)}, {"startedAt", utc(cycle.started.wall)},
              {"reason", trigger(cycle.trigger)}, {"result", completion(cycle.completion)},
              {"durationMs", nullptr}, {"triggerRobotId", nullptr}, {"states", json::array()},
              {"groups", json::array()}, {"robots", json::array()}};
    if (const auto duration = plan_ms(cycle)) data["durationMs"] = *duration;
    if (!cycle.latest.empty()) data["triggerRobotId"] = cycle.latest;
    for (const auto& [robot, stamp] : cycle.changes) {
        auto event = sample(stamp);
        event["robotId"] = robot;
        data["states"].push_back(std::move(event));
    }
    std::size_t number{};
    for (const auto& group : cycle.groups) {
        data["groups"].push_back({{"groupId", "g" + std::to_string(++number)}, {"members", group.robots},
            {"branches", group.branches}, {"limited", group.limited}, {"branchLimitReached", group.branch_limit},
            {"solutionFound", group.solved}, {"failure", failure(group)}});
    }
    for (const auto& [id, row] : cycle.robots) data["robots"].push_back(participant(cycle, id, row));
    return data;
}

struct Distribution {
    std::vector<double> samples;
    void add(std::optional<double> value) {
        if (value) samples.push_back(*value);
    }
    json report() {
        if (samples.empty()) return {{"count", 0}, {"mean", nullptr}, {"p95", nullptr}, {"max", nullptr}};
        const auto count = samples.size();
        const auto rank = count - count / 20 - 1;
        std::nth_element(samples.begin(), samples.begin() + rank, samples.end());
        return {{"count", count}, {"mean", std::accumulate(samples.begin(), samples.end(), 0.) / count},
                {"p95", samples[rank]}, {"max", *std::max_element(samples.begin(), samples.end())}};
    }
};

} // namespace

std::optional<MetricsQuery> metrics_query(const std::optional<std::string>& from,
    const std::optional<std::string>& to, const std::optional<std::string>& cycle) {
    if (from.has_value() != to.has_value()) return {};
    MetricsQuery query;
    if (from && !(query.from = parse_time(*from))) return {};
    if (to && !(query.to = parse_time(*to))) return {};
    if (query.from && query.to && *query.to <= *query.from) return {};
    if (cycle) {
        if (cycle->size() < 2 || cycle->front() != 'p' || (*cycle)[1] == '0') return {};
        std::uint64_t sequence{};
        const auto* end = cycle->data() + cycle->size();
        const auto parsed = std::from_chars(cycle->data() + 1, end, sequence);
        if (parsed.ec != std::errc{} || parsed.ptr != end || !sequence) return {};
        query.cycle = sequence;
    }
    return query;
}

json planning_metrics(const metrics::Timeline& timeline, const traffic::EnvironmentId& map,
                      const MetricsQuery& query, WallTime now) {
    Distribution plans, validations, to_order, to_ack;
    const metrics::Cycle* selected = nullptr;
    std::size_t no_command{};
    json counts = json::object();
    auto ids = json::array();
    const auto& cycles = timeline.cycles();
    const bool available = !cycles.empty() && cycles.front().id.environment == map;
    const auto first = available ? cycles.front().started.wall : now;
    for (const auto& cycle : cycles) {
        if (cycle.id.environment != map || (query.from && cycle.started.wall < *query.from) ||
            (query.to && cycle.started.wall >= *query.to)) continue;
        ids.push_back(cycle_id(cycle.id.sequence));
        if (!query.cycle || *query.cycle == cycle.id.sequence) selected = &cycle;
        auto& samples = cycle.trigger == metrics::Trigger::Validation ? validations : plans;
        samples.add(plan_ms(cycle));
        if (std::ranges::none_of(cycle.robots, [](const auto& item) { return item.second.command.has_value(); }))
            ++no_command;
        for (const auto& [robot, row] : cycle.robots) {
            const auto time = delays(cycle, row);
            to_order.add(time.to_order);
            to_ack.add(time.to_ack);
            const auto key = label(outcome(row));
            counts[key] = counts.value(key, 0u) + 1;
        }
    }
    return {{"mapId", map.map_id}, {"mapVersion", map.map_version}, {"environmentRevision", map.revision},
            {"from", utc(query.from.value_or(first))}, {"to", utc(query.to.value_or(now))},
            {"capturedAt", utc(now)}, {"oldestAvailableAt", available ? json(utc(first)) : json(nullptr)},
            {"historyTruncated", timeline.evicted() > 0 && (!query.from || *query.from <= first)},
            {"evictedCycles", timeline.evicted()}, {"capacity", metrics::Timeline::capacity},
            {"unit", "ms"}, {"orderBoundary", "DISPATCH_MQTT_QUEUE"}, {"cycleIds", std::move(ids)},
            {"planMs", plans.report()}, {"validationMs", validations.report()},
            {"stateToOrderMs", to_order.report()}, {"orderToAckMs", to_ack.report()},
            {"cyclesWithoutCommand", no_command},
            {"ordersAwaitingAck", counts.value("AWAITING_ACK", 0u)}, {"outcomes", counts},
            {"cycle", selected ? describe(*selected) : json(nullptr)}};
}

} // namespace fleet_control::planning::api
