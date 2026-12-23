#include "missions/PassTrace.hpp"
#include "traffic/DecisionRecord.hpp"
#include "traffic/GroupPassage.hpp"
#include <sstream>

namespace traffic::replay {

void PassTrace::configure(const std::string& missions, Writer write) {
    missions_.clear();
    std::istringstream input(missions);
    for (std::string id; std::getline(input, id, ',');)
        if (!id.empty()) missions_.insert(std::move(id));
    write_ = missions_.empty() ? Writer{} : std::move(write);
}

void PassTrace::emit(const std::string& mission, const char* event, auto fill) noexcept {
    if (!selected(mission)) return;
    try {
        json row{{"pass", pass_}, {"event", ++event_}, {"mission", mission}, {"type", event}};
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
        row["detour"] = grant.request.has_replace_tail();
        if (const auto it = bases.routes().find(key.robot); it != bases.routes().end())
            row["before"] = it->second;
    });
    return key;
}

void PassTrace::outcome(const Key& key, const BaseManager& bases, bool accepted) noexcept {
    emit(key.mission, accepted ? "reserved" : "refused", [&](json& row) {
        // При отказе старый резерв может остаться. Новую ревизию тогда не приписываем.
        if (const auto it = bases.routes().find(key.robot); it != bases.routes().end())
            row["held"] = it->second;
        if (accepted) row["revision"] = bases.commands().at(key.mission).request().revision();
    });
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
        for (const auto& member : members) {
            row["members"].push_back({{"robot", member.robot}, {"nodes", member.nodes},
                {"rank", member.rank.score}, {"wait_ms", member.rank.wait_ms},
                {"ready", member.ready}, {"shared", member.shared.to_ullong()}});
        }
    });
}

} // namespace traffic::replay
