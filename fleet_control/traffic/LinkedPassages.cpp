#include "traffic/LinkedPassages.hpp"

#include <algorithm>
#include <cstdint>
#include <set>
#include <string_view>
#include <unordered_map>
#include <utility>

namespace traffic {
namespace {

bool consistent(const Graph& graph, PassageRoute route) {
    const auto& [base, plan, next] = route;
    if (base.robot.empty() || base.robot != plan.robot || base.key.empty() || base.key != plan.key ||
        base.map != graph.map_id || plan.map != base.map || base.version != graph.version ||
        plan.version != base.version || base.reached != plan.reached || base.reached >= base.nodes.size() ||
        base.nodes.size() != base.edges.size() + 1 || plan.nodes.size() != plan.edges.size() + 1 ||
        base.nodes.size() > plan.nodes.size() ||
        !std::equal(base.nodes.begin(), base.nodes.end(), plan.nodes.begin()) ||
        !std::equal(base.edges.begin(), base.edges.end(), plan.edges.begin()))
        return false;

    if (plan.nodes.front() >= graph.nodes.size()) return false;
    if (!next.empty() && (base.nodes.size() != plan.nodes.size() || base.terminal_parking)) return false;
    for (std::size_t i = 0; i < plan.edges.size(); ++i) {
        if (plan.edges[i] >= graph.edges.size()) return false;
        const auto& edge = graph.edges[plan.edges[i]];
        if (edge.from != plan.nodes[i] || edge.to != plan.nodes[i + 1] || edge.to >= graph.nodes.size())
            return false;
    }
    return true;
}

} // namespace

std::optional<PassageSnapshot> linked_passages(const Graph& graph, std::span<const PassageRoute> routes) {
    std::map<std::string_view, PassageRoute> by_robot;
    for (const auto& route : routes)
        if (!consistent(graph, route) || !by_robot.emplace(route.base.robot, route).second) return {};

    // Строим индекс один раз на весь снимок. Сам подтверждённый узел ещё занят.
    struct Visit { const PassageRoute& route; std::size_t index; };
    std::unordered_map<std::uint32_t, std::vector<Visit>> visits;
    using Lane = std::pair<std::uint32_t, std::uint32_t>;
    std::map<Lane, std::set<std::string_view>> future;
    for (const auto& [id, route] : by_robot) {
        for (auto i = route.base.reached; i < route.plan.nodes.size(); ++i)
            visits[route.plan.nodes[i]].push_back({route, i});
        for (auto index : route.next_edges) {
            if (index >= graph.edges.size()) return {};
            const auto& edge = graph.edges[index];
            future[{edge.to, edge.from}].insert(id);
        }
    }

    PassageSnapshot result;
    for (const auto& [id, route] : by_robot) {
        const auto& base = route.base;
        const auto& plan = route.plan;
        auto& out = result[base.robot];
        // Будущий шаг влияет только на сравнение вариантов. Границу подъезда он не сдвигает.
        for (auto i = base.edges.size(); !future.empty() && i < plan.edges.size(); ++i) {
            const auto it = future.find({plan.nodes[i], plan.nodes[i + 1]});
            if (it == future.end()) continue;
            for (auto peer : it->second)
                if (peer != id) out.future.push_back({std::string(peer), i});
        }
        bool connected = false;
        for (auto i = base.reached; i < plan.nodes.size(); ++i) {
            // Отдельные пересечения на соседних узлах разделяет своё свободное ребро.
            bool continues = false;
            for (const auto& [peer, j] : visits.at(plan.nodes[i])) {
                if (peer.base.robot == id) continue;
                if (!connected) {
                    out.sections.push_back({i, i, {}});
                    connected = true;
                }
                const auto& other = peer.plan.nodes;
                const bool next = i + 1 < plan.nodes.size();
                const bool same = next && j + 1 < other.size() && plan.nodes[i + 1] == other[j + 1];
                const bool back = next && j > peer.base.reached && plan.nodes[i + 1] == other[j - 1];
                auto& section = out.sections.back();
                section.last = i;
                section.contacts.push_back({peer.base.robot, i, j, i < base.nodes.size(),
                                            j < peer.base.nodes.size(), same, back});
                continues |= same || back;
            }
            if (!continues && out.sections.size() == 2) break;
            connected = continues;
        }
        // Считаем от конца base до узла перед входом. Уже выданные рёбра не меняем.
        if (!out.sections.empty() && out.sections.front().first > base.nodes.size())
            out.approach_edges = out.sections.front().first - base.nodes.size();
    }
    return result;
}

PassageNeighbors LinkedPassages::neighbors_from(std::size_t first) const {
    PassageNeighbors result;
    for (const auto& section : sections) {
        for (const auto& c : section.contacts) {
            if (c.at < first) continue;
            if (c.peer_held) result.insert_or_assign(c.peer, PassageClaim::Base);
            else result.try_emplace(c.peer, PassageClaim::Horizon);
        }
    }
    for (const auto& next : future)
        if (next.edge >= first) result.try_emplace(next.peer, PassageClaim::NextStep);
    return result;
}

namespace {

using PassageLinks = std::map<std::string, std::set<std::string>>;

bool links_groups(const PassageContact& contact, const LinkedPassages& peer) {
    // Если сосед уже получил этот узел, его дальность не имеет значения.
    if (contact.peer_held) return true;
    if (contact.held) return false; // Связь добавит сосед, когда ему понадобится этот узел.

    // Два horizon связывают группы только при одном и том же визите с обеих сторон.
    return std::ranges::any_of(peer.sections, [&](const auto& section) {
        return section.first <= contact.peer_at && contact.peer_at <= section.last;
    });
}

PassageLinks passage_links(const PassageSnapshot& snapshot) {
    PassageLinks links;
    for (const auto& [id, view] : snapshot) {
        auto& neighbors = links[id]; // Сохраняем и тех, кто может ехать независимо.
        for (const auto& section : view.sections) {
            for (const auto& contact : section.contacts) {
                if (!links_groups(contact, snapshot.at(contact.peer))) continue;
                neighbors.insert(contact.peer);
                links[contact.peer].insert(id);
            }
        }
    }
    return links;
}

} // namespace

std::vector<PassageGroup> passage_groups(const PassageSnapshot& snapshot) {
    const auto links = passage_links(snapshot);
    std::vector<PassageGroup> groups;
    std::set<std::string> seen;
    // Обходим цепочки без рекурсии. Каждый робот входит ровно в одну группу.
    for (const auto& [id, neighbors] : links) {
        if (!seen.insert(id).second) continue;
        auto& group = groups.emplace_back();
        std::vector<std::string> pending{id};
        while (!pending.empty()) {
            auto robot = std::move(pending.back());
            pending.pop_back();
            group.members.insert(robot);
            for (const auto& next : snapshot.at(robot).future) group.future.insert(next.peer);
            for (const auto& peer : links.at(robot))
                if (seen.insert(peer).second) pending.push_back(peer);
        }
        // Будущий шаг участника своей группы не является внешней заявкой.
        for (const auto& member : group.members) group.future.erase(member);
    }
    return groups;
}

} // namespace traffic
