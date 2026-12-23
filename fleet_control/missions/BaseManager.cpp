#include "missions/BaseManager.hpp"

#include <algorithm>
#include <type_traits>
#include <utility>

namespace traffic {

bool BaseManager::prefix(const ProtectedRoute& old, const ProtectedRoute& next) {
    return old.robot == next.robot && old.key == next.key && old.map == next.map &&
           old.version == next.version && old.nodes.size() <= next.nodes.size() &&
           old.edges.size() <= next.edges.size() &&
           std::equal(old.nodes.begin(), old.nodes.end(), next.nodes.begin()) &&
           std::equal(old.edges.begin(), old.edges.end(), next.edges.begin());
}

bool BaseManager::extends(const ProtectedRoute& old, const ProtectedRoute& next) {
    return old.nodes.size() < next.nodes.size() && old.reached == next.reached &&
           next.nodes.size() == next.edges.size() + 1 && prefix(old, next);
}

bool BaseManager::reserve(BaseGrant grant, const fms::v1::MoveProgress& previous, std::uint32_t attempt,
                          GrantDecision decision, std::vector<std::string> guards) {
    const auto& request = grant.request;
    const auto id = request.mission_id();
    auto& next = grant.route;
    const auto held = routes_.find(next.robot);
    if (held == routes_.end() || commands_.contains(id)) return false;
    const auto& old = held->second;

    // Проверяем тот же шаг, ту же границу и все уже выданные рёбра.
    if (next.key != id + "/" + std::to_string(attempt) + "/" + request.move_node_id() ||
        next.nodes.size() != request.released_nodes() || !extends(old, next))
        return false;
    if (request.has_replace_tail() && (decision.kind == GrantKind::Recovery ||
        request.replace_tail().from_index() + 1ULL != old.nodes.size())) return false;

    const auto now = GrantClock::now();
    ExtensionCommand command(std::move(grant.request), previous, GrantTiming{decision, now, commands_.size() + 1});
    command.protected_arrivals = std::move(guards);
    command.merge_guard = std::move(grant.merge_guard);
    if (decision.kind == GrantKind::Recovery) command.require_scope();

    // При ошибке выделения памяти до записи резерва сохраняем прежнюю base.
    const auto [it, added] = commands_.try_emplace(id, std::move(command));
    if (!added) return false;
    try {
        schedule_.schedule(id, now);
    } catch (...) {
        commands_.erase(it);
        throw;
    }
    static_assert(std::is_nothrow_move_assignable_v<ProtectedRoute>);
    held->second = std::move(next);
    return true;
}

bool BaseManager::discard_detour(const std::string& robot,
        const fms::dispatch::v1::ExtendMissionRequest& request, std::uint32_t attempt, bool staged) {
    if (staged || !request.has_replace_tail()) return false;
    const auto* command = matching(request);
    const auto held = routes_.find(robot);
    if (!command || held == routes_.end() || command->state() == ExtensionCommand::State::Confirmed)
        return false;

    // Нельзя снять новый шаг по запоздалому результату проверки старой команды.
    auto& base = held->second;
    const auto anchor = request.replace_tail().from_index();
    if (base.nodes.size() != request.released_nodes() || anchor >= base.edges.size() ||
        base.reached != anchor || base.key != request.mission_id() + "/" + std::to_string(attempt) + "/" +
            request.move_node_id()) return false;
    base.nodes.resize(static_cast<std::size_t>(anchor) + 1);
    base.edges.resize(anchor);
    base.terminal_parking = false;
    const auto id = request.mission_id();
    finish_command(id);
    return true;
}

ExtensionCommand* BaseManager::pending(const std::string& id) {
    const auto it = commands_.find(id);
    return it == commands_.end() ? nullptr : &it->second;
}

ExtensionCommand* BaseManager::matching(const fms::dispatch::v1::ExtendMissionRequest& sent) {
    auto* command = pending(sent.mission_id());
    if (!command) return nullptr;
    const auto& active = command->request();
    if (active.move_node_id() != sent.move_node_id() || active.revision() != sent.revision() ||
        active.released_nodes() != sent.released_nodes() || active.has_replace_tail() != sent.has_replace_tail())
        return nullptr;
    // После отмены до записи в журнал другой объезд может получить ту же ревизию.
    // Сравниваем и ту часть маршрута, на которую ещё нет разрешения.
    if (sent.has_replace_tail() && &active != &sent &&
        active.replace_tail().SerializeAsString() != sent.replace_tail().SerializeAsString())
        return nullptr;
    return command;
}

void BaseManager::finish_command(const std::string& id) {
    // Завершение обмена с dispatch не подтверждает освобождение участка.
    schedule_.cancel(id);
    commands_.erase(id);
}

bool BaseManager::schedule(const std::string& id, TimePoint due) {
    return commands_.contains(id) && schedule_.schedule(id, due);
}

void BaseManager::reject_start(const std::string& robot, const std::string& key) {
    const auto held = routes_.find(robot);
    if (held != routes_.end() && held->second.nodes.size() == 1 && held->second.key == key)
        routes_.erase(held);
}

void BaseManager::release_finished(const std::set<std::string>& owners) {
    // При потере миссии сохраняем весь ещё не пройденный участок.
    std::erase_if(routes_, [&](const auto& item) {
        const auto& base = item.second;
        return !owners.contains(item.first) && base.reached + 1 == base.nodes.size();
    });
}

void BaseManager::handoff(const std::string& mission, const std::string& robot) {
    // Вызывается после подтверждённого закрытия журнала и проверки остановки.
    routes_.erase(robot);
    finish_command(mission);
}

} // namespace traffic
