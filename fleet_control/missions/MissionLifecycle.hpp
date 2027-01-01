#pragma once

#include "missions/Mission.hpp"

namespace mission_lifecycle {

[[nodiscard]] bool queue_before(const Mission& left, const Mission& right);
[[nodiscard]] bool assign(Mission& mission, const std::string& robot, std::int64_t now);
// Вызывать только до отправки или после подтверждённого отказа AddMission.
[[nodiscard]] bool return_unstarted(Mission& mission);

enum class Cancel { ClosedInQueue, NotifyDispatch, AlreadyRequested, Finished };
[[nodiscard]] Cancel request_cancel(Mission& mission, std::int64_t now);

// Локальный исход до начала исполнения. Итог начатого исполнения подтверждает Dispatch.
void finish_unstarted(Mission& mission, std::optional<MissionError> error, std::int64_t now);
struct ActionCheck {
    bool type;
    bool blocking;
    bool parameters;
    [[nodiscard]] bool valid() const { return type && blocking && parameters; }
};
[[nodiscard]] ActionCheck check_action(const nlohmann::json& action);
[[nodiscard]] bool valid_active(const Mission& mission);

} // namespace mission_lifecycle
