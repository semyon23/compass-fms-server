#pragma once

#include "include/robot/robot_config.hpp"

#include <filesystem>

class ConfigLoader {
public:
    [[nodiscard]] static AppConfig load(const std::filesystem::path& path);
};
