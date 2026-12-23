#pragma once

#include "missions/BaseWait.hpp"
#include "traffic/GrantTiming.hpp"
#include <spdlog/spdlog.h>

namespace traffic {

// Событие закрывает предыдущий интервал и открывает следующий.
// Ошибка вывода журнала не должна отменить выдачу команды.
inline auto wait_log(std::string_view id, std::string_view robot) {
    return [=](const traffic::BaseWait::Stop& s, const traffic::BaseWait::Cause& next,
               traffic::GrantTime now) noexcept {
        try {
            spdlog::info("[base-wait] mission={} robot={} step=s{} attempt={} revision={} node={} "
                         "requested={} cause={} peer={} resource={} exit={} previous={} previous_us={} total_us={}",
                         id, robot, s.position.step, s.position.attempt, s.revision, s.node, s.requested,
                         next.code, next.peer, next.resource, next.exit, s.cause.code,
                         traffic::grant_us(s.since, now), traffic::grant_us(s.start, now));
        } catch (...) {}
    };
}

} // namespace traffic
