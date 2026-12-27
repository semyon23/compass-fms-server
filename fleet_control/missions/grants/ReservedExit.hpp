#pragma once

#include "missions/ExtensionCommand.hpp"
#include "traffic/admission/ExitApproach.hpp"

namespace traffic {

// Сверяем принятый State с шагом и конкретным резервом, в том числе после recovery.
ExitStatus exit_status(const Graph&, const ProtectedRoute&, const std::string& mission,
                       std::size_t step, const fms::v1::MoveProgress&, const fms::v1::RobotStatus&,
                       const ExtensionCommand* pending, GrantTime now, std::int64_t now_ms);

} // namespace traffic
