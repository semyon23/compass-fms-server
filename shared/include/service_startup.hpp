#pragma once

#include "compass_config/Startup.hpp"
#include <spdlog/spdlog.h>
#include <algorithm>
#include <cctype>
#include <iostream>

namespace service_startup {

inline compass_config::Startup options(compass_config::Program program, int argc, char** argv) {
    return compass_config::startup(program, {argv + 1, static_cast<std::size_t>(argc - 1)});
}

inline void configure_logging(const compass_config::Logging& logging) {
    auto level = logging.log_level;
    std::ranges::transform(level, level.begin(), [](unsigned char ch) { return std::tolower(ch); });
    spdlog::set_level(spdlog::level::from_str(level));
}

} // namespace service_startup
