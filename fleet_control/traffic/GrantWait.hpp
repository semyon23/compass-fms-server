#pragma once

#include <chrono>
#include <compare>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <set>
#include <string>

namespace traffic {

struct GrantRank {
    std::uint64_t score;
    std::uint64_t wait_ms;
    auto operator<=>(const GrantRank&) const = default;
};

// Только для очереди на одном проезде. Общий рейтинг миссии не меняем.
struct PassageCredit {
    std::uint32_t priority;
    std::size_t passed;
    bool returning = false;
};

// Один экземпляр на план миссии. Момент назначения миссии в расчёт не входит.
class GrantWait {
public:
    using Clock = std::chrono::steady_clock;

    struct Position {
        std::size_t step;
        std::uint32_t attempt;
        std::uint32_t node_index;
        bool operator==(const Position&) const = default;
    };

    void observe(Position position, bool waiting, Clock::time_point now, std::uint64_t epoch = 0) {
        if (pending_ && pending_->position != position) pending_.reset();
        if (waiting && !pending_) pending_ = Pending{position, now, epoch};
        if (pending_ && pending_->epoch != epoch) {
            // После переподключения нельзя склеивать два разных потока State.
            pending_->epoch = epoch;
            pending_->front.reset();
            pending_->passed.clear();
        }
    }

    // Учитываем только подтверждённое занятие следующего узла. Резерв
    // впереди робота и повторные State не означают, что он уже проехал.
    void observe_blocker(const auto& wanted, const auto& front) {
        if (!pending_ || pending_->front || front.robot.empty() || front.key.empty() ||
            front.robot == wanted.robot || front.map != wanted.map || front.version != wanted.version ||
            wanted.reached != pending_->position.node_index || wanted.reached >= wanted.edges.size() ||
            wanted.nodes.size() != wanted.edges.size() + 1 || front.reached >= front.nodes.size() ||
            front.nodes[front.reached] != wanted.nodes[wanted.reached + 1] ||
            pending_->passed.contains(front.robot)) return;
        pending_->front = Front{front.robot, front.key, front.reached};
    }

    void confirm_passage(const auto& routes) {
        if (!pending_ || !pending_->front) return;
        const auto& front = *pending_->front;
        const auto it = routes.find(front.robot);
        if (it != routes.end() && it->second.key == front.key) {
            if (it->second.reached == front.reached) return;
            if (it->second.reached > front.reached) pending_->passed.insert(front.robot);
        }
        pending_->front.reset();
    }

    bool passed(const std::string& robot) const {
        return pending_ && pending_->passed.contains(robot);
    }

    PassageCredit credit(std::uint32_t priority) const {
        return {priority, pending_ ? pending_->passed.size() : 0};
    }

    // Один срок на позицию. Повторный State или смена шага соседа
    // могут сократить ожидание, но не начинают его заново.
    std::optional<Clock::time_point> review_step(Clock::time_point now, std::chrono::milliseconds budget) {
        if (!pending_ || budget.count() <= 0) return {};
        auto& until = pending_->step_until;
        if (!until || now + budget < *until) until = now + budget;
        if (now >= *until) return {};
        return until;
    }

    GrantRank rank(std::uint32_t priority, Clock::time_point now) const {
        const auto elapsed = pending_ && now > pending_->since
            ? std::chrono::duration_cast<std::chrono::milliseconds>(now - pending_->since).count()
            : 0;
        const auto wait_ms = static_cast<std::uint64_t>(elapsed);
        // При одинаковой оценке победит тот, у кого больше wait_ms.
        return {priority + wait_ms / 30'000, wait_ms};
    }

private:
    struct Front {
        std::string robot, key;
        std::size_t reached;
    };
    struct Pending {
        Position position;
        Clock::time_point since;
        std::uint64_t epoch;
        std::optional<Front> front{};
        std::set<std::string> passed{};
        std::optional<Clock::time_point> step_until{};
    };
    std::optional<Pending> pending_;
};

} // namespace traffic
