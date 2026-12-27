#pragma once

#include <string>
#include <string_view>
#include <utility>
#include "traffic/TrafficPassages.hpp"

namespace traffic {

// Описание результата одной проверки. Пустой владелец означает, что проверка
// не установила конкретного робота. Не подставляем первого робота из очереди.
struct DispatchCheck {
    std::string reason{};
    std::string resource{};
    std::string owner{};
    std::string detail{};

    bool ready() const noexcept { return reason.empty(); }
    bool operator==(const DispatchCheck&) const = default;

    static DispatchCheck passage(std::string reason, const TrafficPassages& claims,
                                 std::string_view map, const std::string& stop, std::string_view robot) {
        DispatchCheck issue{std::move(reason), stop};
        const auto owners = claims.other_owners(map, stop, robot);
        if (!owners) return issue;
        const auto [first, second] = *owners;
        if (first.empty() != second.empty()) issue.owner = first.empty() ? second : first;
        return issue;
    }
};

// Одинаковые отказы одной команды могут повторяться каждые 500 мс.
// Смена этапа или препятствия важна, даже если ревизия осталась прежней.
class DispatchTrace {
public:
    bool observe(std::string_view stage, const DispatchCheck& check) {
        if (stage == stage_ && check == last_) return false;
        stage_ = stage;
        last_ = check;
        return true;
    }

    void rpc_started() noexcept { stage_.clear(); }

private:
    std::string stage_;
    DispatchCheck last_;
};

} // namespace traffic
