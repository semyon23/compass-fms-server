#pragma once

#include "fms_types.pb.h"
#include "traffic/GrantWait.hpp"
#include "traffic/FixedRouteGate.hpp"
#include <optional>
#include <utility>
#include <string>
#include <string_view>

namespace traffic {

// Одна остановка на границе base. Этот журнал не участвует в выборе проезда.
class BaseWait {
public:
    using Time = GrantWait::Clock::time_point;
    struct Cause {
        std::string code, peer, resource, exit;
        bool operator==(const Cause&) const = default;
    };
    struct Stop {
        GrantWait::Position position;
        std::uint32_t revision;
        std::string node;
        bool requested;
        Time start, since;
        Cause cause;
    };

    bool active() const { return stop_.has_value(); }

    // Сохраняем только итог прохода. Пробные границы не попадают в журнал.
    void note(std::string_view code, std::string_view peer = {},
              std::string_view resource = {}, std::string_view exit = {}) {
        if (stop_) pending_ = {std::string(code), std::string(peer), std::string(resource), std::string(exit)};
    }

    // Вызываем только при отказе. Дальний резерв за доступной остановкой
    // сам по себе не объясняет отказ в подъезде.
    void denied(const GateResult& gate, const Graph& graph, const ProtectedRoute& path,
                const TrafficOccupant* owner) {
        if (!stop_) return;
        using Block = GateResult::Block;
        if (gate.wait) return note("peer_state", gate.wait->blocker);
        if (gate.block == Block::Step) return note("step_state");
        const auto i = gate.free_nodes;
        if (gate.first_approach || (gate.released_nodes && i > gate.released_nodes))
            return note("no_stop", gate.blocking_robot);
        if (!i || i >= path.nodes.size() || i > path.edges.size() ||
            path.nodes[i] >= graph.nodes.size() || path.edges[i - 1] >= graph.edges.size())
            return note("unresolved", gate.blocking_robot);
        const auto& node = graph.nodes[path.nodes[i]].id;
        const auto& edge = graph.edges[path.edges[i - 1]].id;
        const auto& peer = gate.blocking_robot;
        switch (gate.block) {
            case Block::Node:
                return note(owner && owner->stationary && owner->node == node ?
                            "occupied" : "reserved", peer, node);
            case Block::Lane: return note("reserved", peer, edge);
            case Block::Footprint: return note("footprint", peer, edge);
            case Block::Passage: return note("reserved", peer, node);
            default: return note("unresolved", peer);
        }
    }

    void publish(Time now, auto&& write) {
        if (!stop_ || pending_.code.empty()) return;
        auto& s = *stop_;
        if (s.cause != pending_) {
            write(s, pending_, now);
            s.cause = std::move(pending_);
            s.since = now;
        }
        pending_ = {};
    }

    void finish(std::string_view outcome, Time now, auto&& write) {
        note(outcome);
        publish(now, write);
        stop_.reset();
        last_.reset();
    }

    void observe(GrantWait::Position p, const fms::v1::MoveProgress& move, Time now, auto&& write) {
        if (stop_ && (stop_->position.step != p.step || stop_->position.attempt != p.attempt))
            finish("interrupted", now, write);
        if (last_ && (last_->end.step != p.step || last_->end.attempt != p.attempt)) last_.reset();
        if (last_ && move.revision() < last_->revision) return;
        if (!move.update_rejected().empty()) return finish("rejected", now, write);
        // Продление уже в dispatch. Остановка относится к прежней base.
        // Учитываем её, только если знаем прежнюю подтверждённую границу.
        if (move.revision() != move.confirmed_revision()) {
            if (!last_ || last_->revision != move.confirmed_revision() ||
                move.revision() < last_->revision) return;
            if (!stop_ && move.waiting_for_release() && last_->end == p)
                stop_.emplace(Stop{p, last_->revision, move.last_node_id(), false, now, now, {}});
            note("await_state");
            publish(now, write);
            return;
        }
        if (stop_ && move.revision() > stop_->revision &&
            move.released_nodes() > stop_->position.node_index + 1)
            finish("confirmed", now, write);

        const bool waiting = move.waiting_for_release() && move.released_nodes() &&
            move.released_nodes() < move.total_nodes() && p.node_index == move.released_nodes() - 1;
        if (stop_ && (!waiting || p != stop_->position || move.last_node_id() != stop_->node))
            finish("interrupted", now, write);
        if (move.released_nodes() && move.released_nodes() < move.total_nodes())
            last_ = Boundary{{p.step, p.attempt, move.released_nodes() - 1}, move.revision()};
        else last_.reset();
        if (stop_) {
            stop_->requested |= move.base_requested();
            // Подтверждение замены одного horizon не продлевает base.
            if (move.revision() > stop_->revision) {
                stop_->revision = move.revision();
                note("planning");
                publish(now, write);
            }
        }
        if (waiting && !stop_) {
            stop_.emplace(Stop{p, move.revision(), move.last_node_id(), move.base_requested(), now, now, {}});
            note("planning");
            publish(now, write);
        }
    }

private:
    struct Boundary { GrantWait::Position end; std::uint32_t revision; };
    std::optional<Boundary> last_;
    std::optional<Stop> stop_;
    Cause pending_;
};

} // namespace traffic
