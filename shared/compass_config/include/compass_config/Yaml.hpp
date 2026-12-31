#pragma once

#include <filesystem>
#include <string_view>
#include <yaml-cpp/yaml.h>

// For the YAML adapters only. Domain models and services use typed settings.
namespace compass_config {

[[nodiscard]] YAML::Node parse_yaml(std::string_view text);
[[nodiscard]] YAML::Node load_yaml(const std::filesystem::path& path);

} // namespace compass_config
