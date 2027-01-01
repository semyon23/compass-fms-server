#pragma once

#include "settings/Parameters.hpp"

#include <filesystem>
#include <string_view>

namespace fleet_control::settings {

enum class Action { Change, Rollback, Reset };
struct Edit {
    std::uint64_t expected{};
    Changes changes;
    Action action{Action::Change};
    std::uint64_t target{};
};
struct Entry {
    std::uint64_t version;
    std::int64_t at_ms;
    Action action;
    Changes previous;
    Changes changes;
};

struct Report {
    compass_config::FmsConfig saved;
    compass_config::FmsConfig active;
    bool writable{};
    bool changed{};
    bool replan{};
    bool audit_complete{true};
    bool defaults_available{};
    std::vector<Entry> history{};
};

// Only the file executor opens the YAML, credentials and audit trail.
class ConfigEditor {
public:
    explicit ConfigEditor(std::filesystem::path path);
    [[nodiscard]] Report read(const compass_config::FmsConfig& active, std::string_view authorization) const;
    [[nodiscard]] Report save(const compass_config::FmsConfig& active, std::string_view authorization, const Edit& edit) const;
    [[nodiscard]] bool authorized(std::string_view authorization) const;

private:
    std::filesystem::path file_;
    std::filesystem::path defaults_;
    std::filesystem::path audit_;
};

} // namespace fleet_control::settings
