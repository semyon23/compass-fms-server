#include "fleet/CommandJournal.hpp"

#include "fleet/DispatchRoute.hpp"
#include "move_tail.hpp"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <iterator>
#include <map>
#include <utility>

namespace fleet_control::planning::dispatch {
namespace journal {

constexpr auto route_geometry = "route_geometry";

nlohmann::json saved_tolerance(std::optional<double> tolerance) {
    return tolerance ? nlohmann::json(*tolerance) : nlohmann::json(route_geometry);
}

} // namespace journal
namespace {

namespace db = fms::database::v1;
namespace wire = fms::dispatch::v1;
namespace traffic = traffic_planning_core;
using Json = nlohmann::json;
using Record = db::ControlCommandRecord;
constexpr auto schema = "planning/2";

std::optional<assignment::Step> position(const Json& json, std::size_t count) {
    if (!json.is_object() || !json.contains("step_attempt") || !json.at("step_attempt").is_number_unsigned() ||
        json.at("step_attempt") == 0 || json.at("step_attempt") > UINT32_MAX) return {};
    if (json.at("schema") == "planning/1") {
        if (json.at("step_attempt") != 1 || json.contains("step_index")) return {};
        return assignment::Step{};
    }
    const auto& index = json.at("step_index");
    if (json.at("schema") != schema || !index.is_number_unsigned() || index >= count) return {};
    return assignment::Step{index.get<std::size_t>(), json.at("step_attempt").get<std::uint32_t>()};
}

Json metadata(const Command& command) {
    const auto& binding = command.binding;
    const auto pair = binding.destination().value();
    const auto& path = command.next;
    Json stations = Json::array();
    for (const auto& [visit, id] : path.station_visits) stations.push_back({visit, id});
    Json result{{"schema", schema}, {"environment_revision", path.id.environment.revision},
            {"assignment", binding.source.sequence}, {"target", pair.target_id}, {"arrival", pair.arrival_node_id},
            {"window_ms", binding.waiting_allowance.count()}, {"order", path.id.order_id},
            {"update", command.order_update}, {"step_index", binding.step.index}, {"step_attempt", binding.step.attempt},
            {"confirmed_visit", command.previous ? command.previous->confirmed_visit : 0},
            {"tolerance_m", journal::saved_tolerance(path.position_tolerance_m)}, {"stations", std::move(stations)}};
    if (path.start_position_tolerance_m) result["start_position_tolerance_m"] = *path.start_position_tolerance_m;
    return result;
}

bool number(const Json& value, std::uint64_t maximum) {
    return value.is_number_unsigned() && value.get<std::uint64_t>() <= maximum;
}

struct Entry {
    const Record& row;
    Json json;
    assignment::Step step;
};

bool read_metadata(const Entry& entry, const traffic::PlanningEnvironment& environment,
                   assignment::Binding& binding, journal::Grant& grant) {
    const auto& [row, json, current] = entry;
    if (current.index != binding.step.index || current.attempt != binding.step.attempt ||
        !number(json.at("environment_revision"), UINT64_MAX) ||
        json.at("environment_revision") != environment.id.revision ||
        !number(json.at("assignment"), UINT64_MAX) || json.at("assignment") == 0 ||
        !number(json.at("window_ms"), snapshots::Milliseconds::max().count()) || json.at("window_ms") == 0 ||
        !number(json.at("update"), UINT32_MAX) || !number(json.at("confirmed_visit"), UINT32_MAX) ||
        !json.at("stations").is_array()) return false;
    const auto& job = binding.mission;
    auto& pair = binding.assignment.candidate;
    const auto sequence = json.at("assignment").get<std::uint64_t>();
    const auto window = snapshots::Milliseconds{json.at("window_ms").get<std::int64_t>()};
    if (row.kind() == db::CONTROL_COMMAND_KIND_ADD_MISSION) {
        binding.source = {environment.id, sequence};
        binding.waiting_allowance = window;
        pair = {job.mission_id, row.robot_id(), json.at("target").get<std::string>(), json.at("arrival").get<std::string>()};
    } else if (sequence != binding.source.sequence || window != binding.waiting_allowance) return false;
    const auto target = binding.destination();
    if (!target || json.at("target") != target->target_id || json.at("arrival") != target->arrival_node_id ||
        !std::ranges::contains(environment.network().destinations(target->target_id), target->arrival_node_id)) return false;
    auto& issued = grant.issued;
    auto& path = issued.route;
    path.id = {environment.id, row.robot_id(), json.at("order").get<std::string>(), current.id(), row.revision()};
    if (path.id.order_id != current.order(job.mission_id)) return false;
    grant.step_index = current.index;
    const auto& tolerance = json.at("tolerance_m");
    if (tolerance == journal::route_geometry) path.position_tolerance_m.reset();
    else if (tolerance.is_number()) path.position_tolerance_m = tolerance.get<double>();
    else return false;
    if (!std::isfinite(path.stop_margin_m()) || path.stop_margin_m() < 0.) return false;
    if (const auto it = json.find("start_position_tolerance_m"); it != json.end()) {
        if (!it->is_number()) return false;
        const auto radius = it->get<double>();
        if (!std::isfinite(radius) || radius < 0.) return false;
        path.start_position_tolerance_m = radius;
    }
    path.surroundings.emplace();
    for (const auto& station : json.at("stations")) {
        if (!station.is_array() || station.size() != 2 || !number(station.at(0), UINT32_MAX) ||
            !path.station_visits.emplace(station.at(0).get<std::size_t>(), station.at(1).get<std::string>()).second)
            return false;
    }
    issued.mission_id = job.mission_id;
    issued.order_update = json.at("update").get<std::uint32_t>();
    issued.attempt = current.attempt;
    grant.command_id = row.command_id();
    grant.confirmed_before = json.at("confirmed_visit").get<std::size_t>();
    return true;
}

bool read_path(const traffic::PlanningEnvironment& environment, const assignment::Binding& binding,
               journal::Grant& grant) {
    const auto target = binding.destination();
    if (!target || !std::cmp_less(grant.step_index, grant.effective.nodes_size())) return false;
    const auto& route = grant.effective.nodes(static_cast<int>(grant.step_index)).move();
    if (!route.has_released_nodes() || route.released_nodes() < 1 || route.nodes_size() != route.edges_size() + 1 ||
        route.released_nodes() > static_cast<std::uint32_t>(route.nodes_size())) return false;
    const auto& goal = route.nodes(route.nodes_size() - 1);
    if (goal.node_id() != target->arrival_node_id ||
        !route::valid_actions(goal, binding.mission.requirements.steps.at(grant.step_index))) return false;
    auto& path = grant.issued.route;
    path.origin = route.nodes(0).node_id();
    path.base_end = route.released_nodes() - 1;
    for (const auto& edge : route.edges()) {
        path.edges.push_back(edge.edge_id());
        if (path.edges.size() <= path.base_end) {
            if (!edge.has_maximum_speed()) return false;
            path.issued_speed_limits_mps.emplace_back(edge.maximum_speed());
        }
    }
    for (const auto& [visit, id] : path.station_visits) {
        if (visit > path.edges.size() || !environment.network().stations.contains(id) ||
            !std::ranges::contains(environment.network().destinations(id), route.nodes(static_cast<int>(visit)).node_id()))
            return false;
    }
    return route::check_recorded(environment, path, route).has_value();
}

bool matches_legacy_prefix(const Json& proof, const journal::Grant& grant) {
    if (!proof.contains("legacy_nodes") && !proof.contains("legacy_edges")) return true;
    const auto& route = grant.effective.nodes(static_cast<int>(grant.step_index)).move();
    const auto& nodes = proof.at("legacy_nodes");
    const auto& edges = proof.at("legacy_edges");
    if (!nodes.is_array() || !edges.is_array() || nodes.size() != route.released_nodes() ||
        edges.size() + 1 != nodes.size()) return false;
    for (std::size_t i = 0; i < nodes.size(); ++i) {
        if (nodes.at(i) != route.nodes(static_cast<int>(i)).node_id() ||
            (i && edges.at(i - 1) != route.edges(static_cast<int>(i - 1)).edge_id())) return false;
    }
    return true;
}

bool initial(const Record& row, journal::History& history) {
    auto& add = history.accepted;
    if (row.kind() != db::CONTROL_COMMAND_KIND_ADD_MISSION || !row.move_node_id().empty() ||
        !add.ParseFromString(row.request_proto()) || add.attempt() != row.attempt() ||
        add.mission().mission_id() != row.mission_id() || add.mission().robot_id() != row.robot_id() ||
        add.mission().nodes_size() != std::ssize(history.binding.mission.requirements.steps) ||
        add.mission().nodes(0).id() != history.binding.step.id() || !add.mission().nodes(0).has_move() ||
        history.latest.confirmed_before != 0 || history.latest.issued.order_update != 0) return false;
    history.latest.effective = add.mission();
    return true;
}

bool extend(const Record& row, const journal::Grant& previous, journal::Grant& next) {
    wire::ExtendMissionRequest request;
    if (row.kind() != db::CONTROL_COMMAND_KIND_EXTEND_MISSION || !request.ParseFromString(row.request_proto()) ||
        row.move_node_id() != previous.issued.route.id.step_id || request.move_node_id() != row.move_node_id() ||
        request.mission_id() != row.mission_id() || request.revision() != row.revision() ||
        !request.has_released_nodes() || request.released_nodes() <= previous.issued.route.base_end + 1 ||
        next.confirmed_before < previous.confirmed_before || next.confirmed_before > previous.issued.route.base_end ||
        next.issued.route.position_tolerance_m != previous.issued.route.position_tolerance_m ||
        next.issued.route.start_position_tolerance_m != previous.issued.route.start_position_tolerance_m ||
        previous.issued.order_update == UINT32_MAX || next.issued.order_update != previous.issued.order_update + 1)
        return false;
    next.effective = previous.effective;
    const auto index = static_cast<int>(next.step_index);
    auto& path = *next.effective.mutable_nodes(index)->mutable_move();
    if (!request.has_replace_tail()) {
        path.set_released_nodes(request.released_nodes());
    } else {
        const auto& before = previous.effective.nodes(index).move();
        if (next.confirmed_before != previous.issued.route.base_end ||
            request.replace_tail().from_index() != next.confirmed_before ||
            !fms::move_tail::rebuild(before, request.replace_tail(), before.released_nodes(),
                                     request.released_nodes(), next.issued.attempt == 1 ? next.issued.route.id.order_id : std::string{}, path).empty()) return false;
    }
    for (const auto& [visit, station] : previous.issued.route.station_visits) {
        const auto it = next.issued.route.station_visits.find(visit);
        if (it == next.issued.route.station_visits.end() || it->second != station) return false;
    }
    return true;
}

} // namespace

std::expected<Record, Issue> PreparedRequest::journal(const Ticket& ticket) const {
    if (!ticket || !draft_ || !draft_->binding.destination() || ticket->command != draft_ || ticket->command_id.empty() ||
        ticket->checked_on.environment != environment_->id || draft_->next.id.environment != environment_->id ||
        !std::in_range<std::uint32_t>(environment_->id.map_version)) return std::unexpected(Issue::InvalidJournal);
    Record result;
    result.set_command_id(ticket->command_id);
    result.set_mission_id(draft_->binding.mission.mission_id);
    result.set_robot_id(draft_->next.id.robot_id);
    result.set_map_id(environment_->id.map_id);
    result.set_map_version(static_cast<std::uint32_t>(environment_->id.map_version));
    result.set_attempt(add_attempt_);
    if (const auto* update = std::get_if<wire::ExtendMissionRequest>(&message_)) {
        result.set_kind(db::CONTROL_COMMAND_KIND_EXTEND_MISSION);
        result.set_move_node_id(update->move_node_id());
        result.set_revision(update->revision());
    } else {
        result.set_kind(db::CONTROL_COMMAND_KIND_ADD_MISSION);
    }
    if (!std::visit([&](const auto& message) { return message.SerializeToString(result.mutable_request_proto()); },
                    message_)) return std::unexpected(Issue::InvalidJournal);
    result.set_recovery_version(1);
    try {
        result.set_recovery_json(metadata(*draft_).dump());
    } catch (const Json::exception&) {
        return std::unexpected(Issue::InvalidJournal);
    }
    return result;
}

bool journal::select_step(History& history, const traffic::PlanningEnvironment& environment,
                          std::size_t index, std::uint32_t attempt) {
    auto& active = history.latest;
    auto& binding = history.binding;
    if (index < binding.step.index || !std::cmp_less(index, active.effective.nodes_size())) return false;
    const auto& item = active.effective.nodes(static_cast<int>(index));
    if (!route::allowed_attempt(item, attempt)) return false;
    if (index == binding.step.index) {
        if (attempt < binding.step.attempt) return false;
        if (attempt == binding.step.attempt) return true;
        // При повторе Dispatch сохраняет ревизию шага и начинает новый VDA order с update 0.
        binding.step.attempt = attempt;
        active.issued.attempt = attempt;
        active.issued.route.id.order_id = binding.step.order(binding.mission.mission_id);
        active.issued.order_update = 0;
        active.confirmed_before = 0;
    } else {
        for (auto i = binding.step.index; i < index; ++i) {
            const auto& path = active.effective.nodes(static_cast<int>(i)).move();
            if (!std::cmp_equal(path.released_nodes(), path.nodes_size())) return false;
            history.prefix.push_back(i == binding.step.index
                ? CompletedGrant{static_cast<std::uint32_t>(active.issued.route.id.revision), binding.step.attempt}
                : CompletedGrant{});
        }
        const auto& path = item.move();
        if (path.nodes().empty() || path.released_nodes() != 1) return false;
        binding.step = {index, attempt, path.nodes(path.nodes_size() - 1).node_id()};
        if (!binding.destination()) return false;
        const auto tolerance = active.issued.route.position_tolerance_m;
        const auto start_radius = active.issued.route.start_position_tolerance_m;
        active.issued = {};
        active.step_index = index;
        active.confirmed_before = 0;
        active.issued.mission_id = binding.mission.mission_id;
        active.issued.attempt = attempt;
        auto& next = active.issued.route;
        next.id = {environment.id, active.effective.robot_id(), binding.step.order(binding.mission.mission_id),
                   item.id(), 0};
        next.position_tolerance_m = tolerance;
        next.start_position_tolerance_m = start_radius;
        next.surroundings.emplace();
        const auto& from = binding.mission.requirements.steps.at(index - 1).target_id;
        if (environment.network().stations.contains(from)) next.station_visits.emplace(0, from);
        if (!read_path(environment, binding, active)) return false;
    }
    history.previous.reset();
    return true;
}

std::expected<journal::History, Issue>
journal::replay(const traffic::PlanningEnvironment& environment, const mission_planning_core::MissionRequest& job,
                std::span<const db::StoredControlCommand> rows) {
    const auto invalid = std::unexpected(Issue::InvalidJournal);
    if (rows.empty() || job.mission_id.empty() || job.requirements.steps.empty()) return invalid;
    const auto& first = rows.front().command();
    if (first.robot_id().empty() || (job.requested_robot_id && *job.requested_robot_id != first.robot_id())) return invalid;
    History history{};
    history.binding.mission = job;
    using Revision = std::pair<std::size_t, std::uint32_t>;
    std::map<Revision, Entry> grants;
    for (const auto& stored : rows) {
        const auto& row = stored.command();
        if (stored.resolved() || stored.cancelled_before_send() ||
            row.recovery_version() != 1 || row.mission_id() != job.mission_id ||
            row.robot_id() != first.robot_id() || row.attempt() != first.attempt() ||
            row.map_id() != environment.id.map_id || row.map_version() != environment.id.map_version ||
            row.command_id().empty() || !history.command_ids.insert(row.command_id()).second) return invalid;
        if (row.kind() == db::CONTROL_COMMAND_KIND_CANCEL_MISSION) {
            wire::CancelMissionRequest cancel;
            if (history.cancellation || row.revision() || !row.move_node_id().empty() ||
                !cancel.ParseFromString(row.request_proto()) || cancel.mission_id() != job.mission_id) return invalid;
            history.cancellation = true;
        } else {
            try {
                auto json = Json::parse(row.recovery_json());
                const auto step = position(json, job.requirements.steps.size());
                if (!step || !grants.emplace(Revision{step->index, row.revision()},
                                             Entry{row, std::move(json), *step}).second) return invalid;
            } catch (const Json::exception&) {
                return invalid;
            }
        }
    }
    if (!grants.contains(Revision{0, 0})) return invalid;
    for (const auto& [key, entry] : grants) {
        const auto& row = entry.row;
        const auto [index, revision] = key;
        const bool start = !index && !revision;
        try {
            if (!start) {
                if (row.kind() != db::CONTROL_COMMAND_KIND_EXTEND_MISSION ||
                    !select_step(history, environment, index, entry.step.attempt) ||
                    revision != history.latest.issued.route.id.revision + 1) return invalid;
                history.previous = std::move(history.latest);
                history.latest = Grant{};
            }
            if (!read_metadata(entry, environment, history.binding, history.latest)) return invalid;
        } catch (const Json::exception&) {
            return invalid;
        }
        if (start) {
            if (!initial(row, history) || !route::valid_chain(environment, history.binding, history.latest.effective,
                                                              history.latest.issued.route.start_position_tolerance_m))
                return invalid;
        } else if (!extend(row, *history.previous, history.latest)) return invalid;
        if (!read_path(environment, history.binding, history.latest)) return invalid;
        try {
            if (!matches_legacy_prefix(entry.json, history.latest)) return invalid;
        } catch (const Json::exception&) {
            return invalid;
        }
    }
    return history;
}

} // namespace fleet_control::planning::dispatch
