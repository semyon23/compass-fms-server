#pragma once

#include "missions/Mission.hpp"

#include <string_view>

namespace fms::v1 { class MissionStatus; }

namespace dispatch_status {

// Снимок целиком. Ошибка в одном шаге не меняет ни документ, ни прогресс движения.
[[nodiscard]] std::optional<Mission> project(const Mission& current, const fms::v1::MissionStatus& status,
                                              std::string_view verified_command = {});
[[nodiscard]] bool matches_final(const Mission& document, const fms::v1::MissionStatus& status);

} // namespace dispatch_status
