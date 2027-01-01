#pragma once

#include "settings/ConfigEditor.hpp"

#include <nlohmann/json.hpp>
#include <optional>

namespace fleet_control::settings {

struct Publication {
    std::int64_t started_ms;
    std::map<std::string, std::int64_t> updated_ms;
};

[[nodiscard]] std::optional<Edit> parse_edit(std::string_view body);
[[nodiscard]] nlohmann::json config_json(const Report& report, const Publication& publication);

} // namespace fleet_control::settings
