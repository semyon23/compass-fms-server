#pragma once

#include "compass_config/FmsConfig.hpp"
#include <span>

namespace compass_config {

inline constexpr auto installed_file = "/etc/compass-fms/fms_config.yaml";

enum class Program { Database, Dispatch, Control, Simulator };

struct Startup {
    std::filesystem::path config;
    std::filesystem::path fms_config;
    std::string trace_missions;
    bool check_only{};
};

// Arguments exclude argv[0]. For a simulator --config selects the robot profile.
[[nodiscard]] Startup startup(Program program, std::span<const char* const> args);
[[nodiscard]] std::string address(const Endpoint& endpoint);
[[nodiscard]] std::string listener(const ServiceEndpoint& service);
[[nodiscard]] std::string gateway_probe(const Gateway& gateway);

// Credentials are read only by their consumer. Never print the returned values.
enum class Credential { Postgres, Dispatch, Simulator, ConfigWriter };
[[nodiscard]] std::string password(const std::filesystem::path& config, Credential credential);
[[nodiscard]] std::string postgres_connection(const Postgres& db, const std::filesystem::path& config);

} // namespace compass_config
