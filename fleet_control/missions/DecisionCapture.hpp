#pragma once

#include "traffic/DecisionRecord.hpp"
#include <set>
#include <sstream>
#include <spdlog/spdlog.h>

namespace traffic::replay {

// Один кадр на расчёт выбранной миссии. Запись синхронна на потоке control.
class DecisionCapture {
public:
    explicit DecisionCapture(const std::string& ids) {
        std::istringstream input(ids);
        for (std::string id; std::getline(input, id, ',');)
            if (!id.empty()) missions_.insert(std::move(id));
    }

    void begin(const std::string& mission, const Graph& graph, double speed, auto fill) {
        frame_.reset();
        if (!missions_.contains(mission)) return;
        frame_.emplace();
        observe([&](json& f) {
            if (!map_ || map_->first != graph.map_id || map_->second != graph.version) {
                spdlog::info("[traffic-replay-map] {}", map_record(graph, speed).dump());
                map_.emplace(graph.map_id, graph.version);
            }
            fill(f);
        });
    }

    void observe(auto fill) {
        if (!frame_) return;
        try {
            fill(*frame_);
        } catch (const std::exception& e) {
            // Ошибка диагностики не должна закрыть выдачу движения в traffic_loop.
            frame_.reset();
            missions_.clear();
            spdlog::warn("[traffic] decision recording disabled: {}", e.what());
        }
    }

    // Снимок проверки хранится отдельно от фактической выдачи.
    void gate(const GateResult& allowed, const DetourTiming& timing, const auto& entry_group,
              bool stage_first_base, bool recheck_departure, bool recheck_clear_tail,
              bool recheck_cyclic_approach, bool router, bool wait_for_step_confirmation) {
        observe([&](json& f) {
            f["stage_first_base"] = stage_first_base;
            f["recheck_departure"] = recheck_departure;
            f["recheck_clear_tail"] = recheck_clear_tail;
            if (timing.fork) f["check_fork"] = true;
            if (recheck_cyclic_approach) f["recheck_cyclic_approach"] = true;
            f["stage_junction"] = true;
            if (entry_group) {
                if (entry_group->shared.any()) f["group_checked_prefix"] = entry_group->edge_limit;
                else f["opposing_entry"] = true;
            }
            f["router"] = router;
            f["confirm"] = wait_for_step_confirmation;
            // Снять прежний дедлайн до замены записи в detour_waits_.
            f["prior_wait"] = wait_record(timing.waiting, timing.tick);
            if (const auto& clearance = timing.transit_clearance) {
                const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(clearance->until - timing.tick);
                f["transit_clearance"] = {{"base", clearance->base}, {"left_ms", left.count()}};
                if (clearance->awaiting_arrival) f["transit_clearance"]["awaiting_arrival"] = true;
                if (clearance->start_until) {
                    const auto start_left = std::chrono::ceil<std::chrono::milliseconds>(*clearance->start_until - timing.tick);
                    f["transit_clearance"]["start_left_ms"] = start_left.count();
                }
            }
            f["gate"] = gate_record(allowed, timing.tick);
        });
    }

    void window(bool clears_future, bool check_loop, bool hold_branch, std::size_t edges,
                const GrantWindow::PassageEdges& shared, std::size_t before_conflict, bool rolling_candidate,
                const auto& group, bool group_exit, const DetourWait* waiting, const auto& departure_orders) {
        observe([&](json& f) {
            f["clears_future"] = clears_future;
            if (check_loop && !hold_branch) f["check_departure_loop"] = true;
            if (hold_branch) f["hold_before_fork"] = true;
            f["window_edges"] = edges;
            if (shared.any()) f["shared_edges"] = shared.to_ullong();
            if (before_conflict) {
                f["staged_before_group"] = true;
                f["staging_limit"] = before_conflict;
            }
            if (rolling_candidate) f["rolling_candidate"] = true;
            if (group) f["group_stop"] = {{"first", group->first}, {"edge_limit", group->edge_limit},
                                           {"lead_robot", group->lead_robot}, {"clearance", group_exit}};
            if (group && group->contested_edge) f["group_stop"]["contested_edge"] = *group->contested_edge;
            if (group && group->retained_order) f["group_stop"]["retained_order"] = true;
            // В кадре различаем рассчитанную очередь и запись после фактической выдачи.
            if (group && group->order)
                for (const auto& e : group->order->sequence) f["planned_order"].push_back(e.key);
            if (waiting) {
                auto& saved = f["issued_order"] = json::array();
                const auto it = departure_orders.find(waiting->blocker);
                if (it != departure_orders.end())
                    for (const auto& e : it->second.sequence) saved.push_back(e.key);
            }
        });
    }

    void continuation(const RouteContinuation& choice, const GateResult& original, bool applied,
                      Clock::time_point tick) {
        observe([&](json& f) {
            f["continuation"] = continuation_record(choice, original, applied, tick);
        });
    }

    void finish(const Graph& graph, std::span<const std::uint32_t> nodes,
                const auto& opposing, const std::string& robot) {
        observe([&](json& f) {
            auto claims = json::array();
            for (std::size_t i = 0; i + 1 < nodes.size(); ++i) {
                const auto& from = graph.nodes.at(nodes[i]).id;
                const auto& to = graph.nodes.at(nodes[i + 1]).id;
                const auto [b, e] = opposing.equal_range({graph.map_id, to, from});
                for (auto it = b; it != e; ++it) {
                    const auto& c = it->second;
                    if (c.mission->robot_id == robot) continue;
                    claims.push_back({{"edge_index", i}, {"from", to}, {"to", from},
                        {"robot", c.mission->robot_id}, {"mission", c.mission->id}, {"step", c.step},
                        {"future", c.mission->current_step != static_cast<int>(c.step)}});
                }
            }
            f["opposing"] = std::move(claims);
            spdlog::info("[traffic-replay] {}", f.dump());
        });
        frame_.reset();
    }

private:
    std::set<std::string> missions_;
    std::optional<std::pair<std::string, std::uint32_t>> map_;
    std::optional<json> frame_;
};
} // namespace traffic::replay
