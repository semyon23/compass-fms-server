#pragma once

#include "missions/YieldRequest.hpp"
#include "traffic/TransitYield.hpp"

#include <functional>
#include <span>
#include <string_view>

namespace work_point { struct Visit; }

namespace yielding {

struct Position {
    std::string_view map;
    std::string_view node;
};

enum class QueuedAction { Keep, OriginCleared, TransitExpired };

// Только для ещё не назначенного служебного переезда.
[[nodiscard]] QueuedAction review_queued(const Mission&, std::optional<Position> idle, bool stale_transit);

struct Boundary {
    const Mission& waiting;
    const traffic::ProtectedRoute& base;
    std::uint32_t revision;
    std::int64_t now_ms;

    bool matches(const TransitYieldContext& yield) const;
};

// Запросы читают уже полученные данные. Не обращаются к БД или роботу.
struct Observations {
    std::function<const work_point::Visit*(const std::string&)> last_visit;
    std::function<bool(const Mission&)> confirmed;
    std::function<bool(const std::string&)> creating;
};

// Память об уступках одной миссии. Новая ревизия начинает отдельное ожидание.
class YieldPlanner {
public:
    enum class Next { CheckRoute, AwaitBase, FindExit };

    [[nodiscard]] Next review(const Boundary&, std::span<const traffic::TrafficOccupant> occupants,
                              std::span<const Mission* const> active, const Observations&,
                              bool creating, bool searched);
    [[nodiscard]] double budget_seconds(const traffic::GateResult&, double direct_seconds,
                                        std::int64_t now_ms) const;
    [[nodiscard]] bool requested(const std::string& robot) const;
    [[nodiscard]] std::optional<Request> propose(const Boundary&, const Graph&,
                                                 const traffic::TransitYield&) const;
    void started(const Mission& move);

private:
    struct Wait {
        TransitYieldContext context;
        std::vector<std::string> requested;
        std::string move;
    };
    void remember(const TransitYieldContext&, const std::string& robot);

    std::optional<Wait> wait_;
};

} // namespace yielding
