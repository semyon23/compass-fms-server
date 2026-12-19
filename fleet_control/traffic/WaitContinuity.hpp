#pragma once

#include "traffic/GroupDetour.hpp"

#include <algorithm>

namespace traffic {

// Храним только ожидание до прежнего срока. Движение всегда требует нового допуска.
class WaitContinuity {
public:
    struct Evidence {
        Time self_state_ms, leader_state_ms;
        std::uint32_t revision, attempt;
        DetourOrder order;
        std::size_t confirmed_edges;
        bool base_requested;
        std::uint64_t score;
        bool operator==(const Evidence&) const = default;
    };

    // Один снимок на весь парк. После пропущенного прохода старое решение исчезает.
    void begin(std::uint64_t epoch, std::span<const ProtectedRoute> held,
               std::span<const TrafficOccupant> fleet) {
        previous_.clear();
        if (!saved_.empty() && epoch == epoch_ &&
            std::ranges::equal(held_, held) && std::ranges::equal(fleet_, fleet))
            previous_.swap(saved_);
        else
            saved_.clear();
        epoch_ = epoch;
    }

    // Только для остановки перед первым занятым узлом. Если есть свободный
    // подход, его заново проверяет обычный планировщик, включая правило 6б.
    void remember(const ProtectedRoute& path, const GateResult& result,
                  std::span<const ProtectedRoute> held, std::span<const TrafficOccupant> fleet,
                  const auto& evidence) {
        if (result.granted || result.detour || !result.wait || result.released_nodes != path.reached + 1 ||
            path.reached >= path.edges.size() || path.nodes.size() != path.edges.size() + 1) return;
        const auto& wait = *result.wait;
        if (!wait.confirmed_exit || wait.review || wait.route_key != path.key ||
            wait.blocker != result.blocking_robot || !wait.timed_path.empty() ||
            (wait.queue && wait.queue->members.contains(wait.blocker))) return;
        const auto lead = std::ranges::find(held, wait.blocker, &ProtectedRoute::robot);
        if (lead == held.end() || lead->key != wait.blocker_key || lead->map != path.map ||
            lead->version != path.version || lead->reached != wait.blocker_reached ||
            lead->reached >= lead->edges.size() || lead->nodes.size() != lead->edges.size() + 1) return;
        // Пока первый проезд занят, второй робот может остановиться без
        // смены узла. Повторять решение можно лишь при том же State обоих.
        std::vector<std::pair<std::size_t, Evidence>> peers;
        if (wait.queue) {
            for (std::size_t i = 0; i < held.size(); ++i) {
                const auto* exit = queued_passage(*wait.queue, held[i]);
                if (!exit) continue;
                const auto peer = evidence(held[i]);
                if (!peer || peer->order.map_version != path.version ||
                    peer->confirmed_edges < exit->reached + exit->edges.size() - held[i].reached) return;
                peers.emplace_back(i, *peer);
            }
        }
        const auto state = evidence(*lead);
        if (!state || state->order.map_version != path.version ||
            (wait.blocker_order && *wait.blocker_order != state->order) ||
            !state->confirmed_edges || state->confirmed_edges > lead->edges.size() - lead->reached) return;
        const auto exit = std::span(lead->nodes).subspan(lead->reached, state->confirmed_edges);
        if (!std::ranges::contains(exit, path.nodes[path.reached + 1])) return;

        if (saved_.empty() && previous_.empty()) {
            held_.assign(held.begin(), held.end());
            fleet_.assign(fleet.begin(), fleet.end());
        }
        saved_.insert_or_assign(path.robot, Entry{path, wait, *state, std::move(peers)});
    }

    std::optional<GateResult> repeat(const ProtectedRoute& path, const DetourTiming& timing,
                                     const auto& evidence) {
        const auto it = previous_.find(path.robot);
        if (it == previous_.end() || !timing.waiting || timing.transit_clearance ||
            timing.tick >= timing.waiting->until || it->second.path != path ||
            it->second.wait != *timing.waiting || !timing.opposing_queue) return {};
        const auto& wait = *timing.waiting;
        // begin() уже проверил состав и порядок резервов.
        for (const auto& [index, state] : it->second.peers)
            if (evidence(held_[index]) != state) return {};
        const auto lead = std::ranges::find(held_, wait.blocker, &ProtectedRoute::robot);
        if (lead == held_.end() || evidence(*lead) != it->second.state) return {};

        // Заявка может появиться без движения. Проверяем место ожидания и
        // весь путь каждого встречного до выхода, даже между двумя State.
        auto ready = timing.opposing_queue();
        if (!ready) return {};
        if (wait.queue) {
            const auto issued = issued_exits(*wait.queue, path, held_, timing.planner.grant_window);
            if (!include_exits(*ready, issued) || *ready != *wait.queue) return {};
        } else if (!ready->members.empty()) return {};
        saved_.insert(previous_.extract(it));
        return GateResult{false, wait.reason, path.reached + 1, {}, wait, wait.blocker};
    }

private:
    struct Entry {
        ProtectedRoute path;
        DetourWait wait;
        Evidence state;
        std::vector<std::pair<std::size_t, Evidence>> peers;
    };
    std::uint64_t epoch_{};
    std::vector<ProtectedRoute> held_;
    std::vector<TrafficOccupant> fleet_;
    std::map<std::string, Entry> previous_, saved_;
};

} // namespace traffic
