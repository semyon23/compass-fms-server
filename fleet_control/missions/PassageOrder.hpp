#pragma once

#include "missions/BranchGuard.hpp"
#include "missions/GroupTurnPause.hpp"

#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <set>
#include <string>

namespace traffic {

// Владеет порядком проезда между расчётами. Порядок не даёт разрешения ехать.
// За проверку выезда отвечает GroupTurn, за резерв и отправку отвечает MissionRunner.
class PassageOrder {
public:
    using Bases = std::map<std::string, ProtectedRoute>;
    using TimePoint = GroupTurn::Clock::time_point;
    using Review = std::function<GroupTurn::Next(const std::string&, GroupTurn&)>;

    // Перед чтением State снимаем только запреты прошлого прохода.
    void begin(std::uint64_t epoch, const std::function<bool(const std::string&)>& running);
    void sync(const Bases& bases);

    // Вид на действующие решения. Новая выдача видна последующим проверкам.
    [[nodiscard]] BranchGuard view() const { return {turns_, departures_, epoch_}; }
    [[nodiscard]] bool empty() const { return turns_.empty() && departures_.empty(); }

    // Пока журнал закрывается, сохраняем только проверяемые связи.
    template<class Job>
    std::set<std::string> pause(const GroupTurnPause& check, bool ready,
                               const std::map<std::string, Job>& jobs,
                               const auto& attempt, const auto& healthy) {
        return check.hold(turns_, departures_, ready, jobs, attempt, healthy);
    }

    // Вызываем только после установки резерва. Возвращаем сохранённую очередь.
    const DepartureOrder* issued(DepartureOrder proposal, const ProtectedRoute& base,
                                 std::uint32_t revision);

    // Сначала проверяем действующие решения. После этого рассматриваем новые.
    void resume(const Review& review, const std::function<bool()>& full);
    const GroupTurn* consider(const std::string& mission, std::optional<GroupTurn> proposal,
                              const Review& review);

    // Для пары повторная оценка может использовать лишь остаток прежнего срока.
    // Нет значения, если текущая очередь запрещает новый выбор.
    [[nodiscard]] std::optional<TimePoint> pair_limit(
        const std::string& mission, const ProtectedRoute& path,
        const std::optional<DetourReview>& previous) const;

    // Ожидание совместного подъезда откладывает обычный расчёт. Ожидание
    // очереди дополнительно запрещает вторичную выдачу в составе другой группы.
    enum class Wait { Approach, Group };
    void postpone(const std::string& mission, Wait reason);
    [[nodiscard]] bool postponed(const std::string& mission) const { return waits_.contains(mission); }
    [[nodiscard]] bool held(const std::string& mission) const;

private:
    std::uint64_t epoch_{};
    std::map<std::string, GroupTurn> turns_;       // Миссия ожидающего.
    GroupTurnPause::Orders departures_;            // Робот, которому уже выдали выезд.
    std::map<std::string, Wait> waits_;           // Только текущий проход.
};

} // namespace traffic
