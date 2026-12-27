#pragma once

#include "missions/ExitConfirmation.hpp"
#include "traffic/JointPassage.hpp"
#include "traffic/RouteAlternatives.hpp"
#include "traffic/TrafficSnapshot.hpp"
#include "traffic/WaitContinuity.hpp"

#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace traffic {

// Вид на текущий шаг. Ссылку на base используем только при проверке снимка.
struct JointProgress {
    const ProtectedRoute& base;
    std::uint32_t revision, confirmed;
    std::optional<std::uint32_t> pending;
    bool at_boundary;
};

struct ApproachReview {
    std::uint64_t epoch;
    JointCycle& cycle;
    std::function<std::optional<JointProgress>(const std::string&)> read;
    std::function<void(const std::string&)> postpone;
};

// Живёт в traffic_loop между пробуждениями. Не хранит ссылок на снимок или план миссии.
class PassHistory {
public:
    using Approaches = std::map<std::string, JointApproach>;

    // Внеочередной проход не расходует подсказку до ответа на команду соседа.
    using Check = std::function<bool(const std::string&)>;
    [[nodiscard]] Approaches begin(const Check& running, bool early = false, const Check& pending = {});
    // До расчёта новых команд возвращаем защиту только согласованному подъезду.
    void restore_approaches(Approaches& ready, const ApproachReview& review);
    void pause();

    // Снимок получает вызывающий код. Здесь оставляем только данные для проверки ожидания.
    [[nodiscard]] TrafficSnapshot start_snapshot(
        std::uint64_t epoch, std::int64_t now_ms, std::vector<TrafficOccupant> fleet,
        const TrafficSnapshot::Bases& bases, const TrafficSnapshot::ReadState& live);

    bool defer_once(const std::string& mission, const JointBoundary& boundary);
    void expect_approach(const std::string& mission, JointApproach approach);

    std::map<std::string, ExitConfirmation> confirmations;
    RouteAlternatives route_search;
    WaitContinuity continuity;

private:
    std::map<std::string, JointBoundary> deferred_;
    std::set<std::string> awaiting_;
    Approaches approaches_;
};

} // namespace traffic
