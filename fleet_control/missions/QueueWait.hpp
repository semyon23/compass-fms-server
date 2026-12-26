#pragma once

#include "missions/FollowingQueue.hpp"
#include "traffic/QueueRoute.hpp"

namespace traffic {

// Память об уже выбранном ожидании. Не содержит разрешения на движение.
class QueueWait {
public:
    using Tick = std::chrono::steady_clock::time_point;
    using Age = std::function<std::optional<Time>(const DepartureOrder::Entry&)>;
    enum class Reason { Forecast, MemberState, Release };
    struct Hold {
        Reason reason;
        Tick until;
    };
    struct Request {
        const ProtectedRoute& path;
        const routing::Route& via;
        const DepartureOrder& order;
        const FollowingQueue::Link& head;
        std::uint32_t revision;
        std::span<const ProtectedRoute> held{};
        std::span<const TrafficOccupant> fleet{};

        bool moving(const ProtectedRoute& owner) const;
    };

    // Действует только на снимке, по которому проверили выданную очередь.
    struct Review {
        enum class Source { New, Current, Successor };
        Source source = Source::New;
        std::string released_key;

        bool supersedes(const DetourWait& wait) const;
        [[nodiscard]] std::optional<QueueRoute::Decision> compare(const Request&, const QueueRoute&,
            std::span<const ReadyPassage> peers, const QueueRoute::CanHold& can_hold,
            Time left = kForever) const;
    };

    // Вызывать только после сравнения путей и проверки окна объезда.
    explicit QueueWait(const Request&, std::string released_key = {},
                       std::span<const std::string> bypasses = {});
    [[nodiscard]] Review review(const Request&, const ProtectedRoute& owner) const;
    [[nodiscard]] bool on_bypass(const DepartureOrder::Entry&) const;

    // Срок принадлежит FollowingReview. Сверка может только сократить ожидание.
    [[nodiscard]] std::optional<Hold> resume(const Request&, const ProtectedRoute& owner,
        const DetourObservation& motion, Tick now, Tick deadline, const Age& age);

private:
    std::optional<Hold> sync(Reason, Tick now, Tick end);
    std::optional<Hold> check_age(const Request&, const DetourObservation&, Tick now, Tick end, const Age&);

    ProtectedRoute path_;
    std::vector<std::uint32_t> via_;
    DepartureOrder order_;
    std::string target_;
    std::uint32_t revision_;
    std::string released_key_;
    std::optional<Tick> sync_until_;
    struct Bypass {
        ProtectedRoute base;
        TrafficOccupant body;
    };
    std::vector<Bypass> bypasses_;
};

} // namespace traffic
