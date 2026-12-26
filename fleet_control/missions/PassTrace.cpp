#include "missions/PassTrace.hpp"
#include "traffic/DecisionRecord.hpp"
#include "traffic/DepartureComparison.hpp"
#include "traffic/GroupPassage.hpp"
#include "traffic/RollingRenewal.hpp"
#include <sstream>

namespace traffic::replay {

namespace {
auto micros(PassTrace::Time time) {
    return grant_us({}, time);
}

const char* trigger_name(TrafficWakeup::Cause cause) {
    using enum TrafficWakeup::Cause;
    switch (cause) {
        case State: return "state";
        case Progress: return "progress";
        case Command: return "command";
        case Context: return "context";
        case Capacity: return "capacity";
    }
    return "unknown";
}

std::string_view check_name(BaseCheck check) {
    switch (check) {
        case BaseCheck::Mission: return "mission";
        case BaseCheck::CommandPending: return "command_pending";
        case BaseCheck::Step: return "step";
        case BaseCheck::MissingPlanOrBase: return "missing_plan_or_base";
        case BaseCheck::Route: return "route";
        case BaseCheck::ReservationContext: return "reservation_context";
        case BaseCheck::PassageOrder: return "passage_order";
        case BaseCheck::Start: return "start";
        case BaseCheck::Departure: return "departure";
        case BaseCheck::Window: return "window";
        case BaseCheck::Stop: return "stop";
        case BaseCheck::Reservation: return "reservation";
    }
    return "unknown";
}

json status_row(const fms::v1::MissionStatus& status) {
    json row{{"mission", status.mission_id()}, {"robot", status.robot_id()},
             {"step", status.current_node_id()}, {"state", static_cast<int>(status.state())}};
    // У итогового статуса текущий шаг уже может быть пустым.
    for (const auto& step : status.steps()) {
        if (!step.has_move()) continue;
        const auto& move = step.move();
        row["moves"].push_back({{"step", step.node_id()}, {"attempt", step.attempts()},
            {"revision", move.revision()}, {"confirmed", move.confirmed_revision()},
            {"node", move.last_node_id()}, {"index", move.last_node_index()},
            {"released", move.released_nodes()}, {"waiting", move.waiting_for_release()},
            {"base_request", move.base_requested()}, {"rejected", !move.update_rejected().empty()}});
    }
    return row;
}
} // namespace

void PassTrace::configure(const std::string& missions, Writer write, Writer timing) {
    missions_.clear();
    last_renewal_.clear();
    std::istringstream input(missions);
    for (std::string id; std::getline(input, id, ',');)
        if (!id.empty()) missions_.insert(std::move(id));
    write_ = missions_.empty() ? Writer{} : std::move(write);
    timing_ = write_ ? std::move(timing) : Writer{};
}

void PassTrace::timed(const char* type, std::uint64_t pass, Time at, auto fill) noexcept {
    if (!timing_) return;
    try {
        json row{{"pass", pass}, {"type", type}, {"steady_us", micros(at)}};
        fill(row);
        timing_(row.dump());
    } catch (...) {
        // Сбой замеров не выключает запись решений.
        timing_ = {};
    }
}

void PassTrace::arm(Time now, Time due) noexcept {
    cycle_ = {};
    cycle_.armed = now;
    cycle_.due = due;
}

void PassTrace::begin(Time now, TrafficWakeup::Batch batch) noexcept {
    cycle_.batch = batch;
    ++pass_;
    event_ = 0;
    cycle_.start = now;
}

void PassTrace::ready(std::size_t candidates, Time now) noexcept {
    cycle_.ready = now;
    cycle_.candidates = candidates;
}

void PassTrace::finish(std::string_view result, std::optional<std::size_t> reservations, Time now) noexcept {
    timed("pass", pass_, now, [&](json& row) {
        // После раннего прохода до штатной проверки может остаться меньше 200 мс.
        const bool deadline = !cycle_.batch.periodic && cycle_.due < cycle_.armed + TrafficWakeup::interval;
        const auto& events = cycle_.batch;
        row["trigger"] = events.count ? trigger_name(events.first) :
            (cycle_.cancelled ? "state" : (deadline ? "deadline" : "timer"));
        row["changes"] = events.count;
        row["early"] = events.early;
        if (events.count) row["first_change_us"] = micros(events.received);
        row["armed_us"] = micros(cycle_.armed);
        row["due_us"] = micros(cycle_.due);
        row["start_us"] = micros(cycle_.start);
        row["inputs"] = cycle_.inputs;
        row["result"] = result;
        if (reservations) row["reservations"] = *reservations;
        if (cycle_.ready) {
            row["ready_us"] = micros(*cycle_.ready);
            row["candidates"] = cycle_.candidates;
        }
    });
}

void PassTrace::robot(const fms::v1::RobotStatus& status, bool cancelled, Time received) noexcept {
    // Если таймер уже истёк, cancel() вернёт ноль. Такой State не вызвал проход.
    timed("robot", pass_ + 1, received, [&](json& row) {
        cycle_.cancelled |= cancelled;
        row["input"] = ++cycle_.inputs;
        row["cancelled"] = cancelled;
        row["robot"] = status.robot_id();
        row["node"] = status.last_node_id();
        row["driving"] = status.driving();
        row["paused"] = status.paused();
        row["connection"] = static_cast<int>(status.connection());
        row["order"] = status.observed_order().order_id();
        row["update"] = status.observed_order().update_id();
        row["sequence"] = status.observed_order().node_sequence();
    });
}

void PassTrace::update(const fms::dispatch::v1::MissionStatusUpdate& update,
                       std::string_view instance, Time received) noexcept {
    if (!timing_) return;
    if (update.has_snapshot()) {
        timed("snapshot", pass_ + 1, received, [&](json& row) {
            row["input"] = ++cycle_.inputs;
            row["instance"] = update.snapshot().instance_id();
            for (const auto& status : update.snapshot().missions())
                if (selected(status.mission_id())) row["statuses"].push_back(status_row(status));
        });
    } else if (update.has_status() && selected(update.status().mission_id())) {
        timed("mission", pass_ + 1, received, [&](json& row) {
            row["input"] = ++cycle_.inputs;
            row["instance"] = instance;
            row["status"] = status_row(update.status());
        });
    }
}

void PassTrace::emit(const std::string& mission, const char* event, auto fill) noexcept {
    if (!selected(mission)) return;
    try {
        json row{{"pass", pass_}, {"event", ++event_}, {"mission", mission}, {"type", event},
                 {"steady_us", micros(std::chrono::steady_clock::now())}};
        fill(row);
        write_(row.dump());
    } catch (...) {
        // Отказ диагностики не должен отменять выдачу или повторять команду.
        disable();
    }
}

PassTrace::Key PassTrace::proposal(const BaseGrant& grant, const BaseManager& bases) noexcept {
    Key key;
    emit(grant.request.mission_id(), "proposal", [&](json& row) {
        key = {grant.request.mission_id(), grant.route.robot};
        row["route"] = grant.route;
        row["revision"] = grant.request.revision();
        row["step"] = grant.request.move_node_id();
        row["detour"] = grant.request.has_replace_tail();
        if (const auto it = bases.routes().find(key.robot); it != bases.routes().end())
            row["before"] = it->second;
    });
    return key;
}

void PassTrace::outcome(const Key& key, const BaseManager& bases, bool accepted, BaseCheck refusal) noexcept {
    emit(key.mission, accepted ? "reserved" : "refused", [&](json& row) {
        // При отказе старый резерв может остаться. Новую ревизию тогда не приписываем.
        if (const auto it = bases.routes().find(key.robot); it != bases.routes().end())
            row["held"] = it->second;
        if (accepted) row["revision"] = bases.commands().at(key.mission).request().revision();
        else row["reason"] = check_name(refusal);
    });
}

void PassTrace::renewal(const std::string& mission, const ProtectedRoute& base, std::uint32_t revision,
                        std::string_view anchor, std::string_view proposed, const RenewalCheck& result) noexcept {
    if (!selected(mission)) return;
    try {
        // Пишем смену решения. Фактический результат выдачи записывает outcome().
        const json fields{{"key", base.key}, {"robot", base.robot}, {"map", base.map}, {"version", base.version},
            {"revision", revision}, {"held_end", anchor}, {"proposed", proposed},
            {"advance", result.action != RenewalCheck::Action::Hold}, {"reason", result.reason},
            {"resource", result.resource}, {"owner", result.owner}, {"detail", result.detail}};
        auto& previous = last_renewal_[mission];
        auto signature = fields.dump();
        if (previous == signature) return;
        previous = std::move(signature);
        emit(mission, "renewal", [&](json& row) { row.update(fields); });
    } catch (...) {
        disable();
    }
}

void PassTrace::ranked(const std::string& mission, const ProtectedRoute& route, std::string_view after,
                       std::size_t checked, std::size_t current) noexcept {
    emit(mission, "ranked", [&](json& row) {
        row["route"] = route;
        row["after"] = after;
        row["checked_at"] = checked;
        row["grants"] = current;
    });
}

void PassTrace::approach(const std::string& mission, std::string_view after,
                         std::span<const ProtectedRoute> held, bool clear) noexcept {
    emit(mission, "approach", [&](json& row) {
        row["after"] = after;
        row["clear"] = clear;
        // Проверка читает рабочий снимок. Он может отличаться от расчёта до выдачи.
        row["held"] = held;
    });
}

// Это результат сравнения группы, ещё до повторного допуска и резервирования.
void PassTrace::group(const std::string& mission, std::span<const StoppedPassage> members,
                      const PassageExit& first, std::span<const std::size_t> order, bool retained) noexcept {
    emit(mission, "group", [&](json& row) {
        row["first"] = first.member;
        row["edges"] = first.edges;
        row["order"] = order;
        row["retained"] = retained;
        // Участник может получить раннюю выдачу без собственного кадра traffic-replay.
        for (std::size_t i = 0; i < members.size(); ++i) {
            const auto& member = members[i];
            row["members"].push_back({{"robot", member.robot}, {"nodes", member.nodes},
                {"edges", member.edges}, {"first_common", member.first_common},
                {"checked_edges", first.checked_edges.at(i)}, {"ends_step", member.ends_step},
                {"rank", member.rank.score}, {"wait_ms", member.rank.wait_ms},
                {"ready", member.ready}, {"shared", member.shared.to_ullong()}});
        }
    });
}

void PassTrace::comparison(const std::string& mission, const DepartureComparison& result) noexcept {
    emit(mission, "comparison", [&](json& row) {
        // Индексы отсылают к members предыдущей записи group этого прохода.
        const auto report = [](const DepartureEstimate& trial) {
            return json{{"order", trial.order}, {"initial_edges", trial.initial_edges},
                {"last_exit_ms", trial.last_exit}, {"total_wait_ms", trial.total_wait},
                {"wait_ms", std::span(trial.wait).first(trial.order.size())},
                {"following_wait_ms", trial.following_wait}, {"following_exit_ms", trial.following_exit}};
        };
        using Choice = DepartureComparison::Choice;
        row["choice"] = result.choice == Choice::Shorter ? "shorter" :
                        result.choice == Choice::OtherFirst ? "other_first" : "current";
        row["selected"] = result.chosen().order;
        row["current"] = report(result.current);
        row["shorter"] = result.shorter ? report(*result.shorter) : json(nullptr);
        row["usable_stops"] = result.usable_stops;
        row["joint_refusals"] = result.joint_refusals;
        row["other_first"] = json::array();
        for (const auto& other : result.other_first) row["other_first"].push_back(report(other));
    });
}

} // namespace traffic::replay
