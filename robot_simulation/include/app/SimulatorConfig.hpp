#pragma once

#include "include/robot/robot_config.hpp"
#include <filesystem>

namespace robot_simulation {

[[nodiscard]] AppConfig load_simulator(const std::filesystem::path& profile,
                                       const std::filesystem::path& fms_config);

} // namespace robot_simulation
