#include "compass_config/Startup.hpp"
#include "compass_config/ConfigError.hpp"

#include <fstream>
#include <set>

namespace compass_config {
namespace {

std::string quote(std::string_view value) {
    std::string result{"'"};
    for (char ch : value) {
        if (ch == '\'' || ch == '\\') result += '\\';
        result += ch;
    }
    return result + "'";
}

const char* filename(Credential credential) {
    switch (credential) {
    case Credential::Postgres: return "postgresql_password";
    case Credential::Dispatch: return "mqtt_dispatch_password";
    case Credential::Simulator: return "mqtt_simulator_password";
    case Credential::ConfigWriter: return "config_write_token";
    }
    throw ConfigError(Error::Read, "credentials", "unknown credential");
}

} // namespace

Startup startup(Program program, std::span<const char* const> args) {
    Startup result;
    std::set<std::string_view> seen;
    while (!args.empty()) {
        const std::string_view key = args.front();
        args = args.subspan(1);
        if (!seen.insert(key).second) throw ConfigError(Error::Field, "arguments", "duplicate option");
        if (key == "--check-config") {
            result.check_only = true;
            continue;
        }
        if (args.empty() || !*args.front() || std::string_view(args.front()).starts_with("--"))
            throw ConfigError(Error::Field, "arguments", "missing option value");
        if (key == "--config") result.config = args.front();
        else if (program == Program::Simulator && key == "--fms-config") result.fms_config = args.front();
        else if (program == Program::Control && key == "--trace-missions") result.trace_missions = args.front();
        else throw ConfigError(Error::Field, "arguments", "unsupported option");
        args = args.subspan(1);
    }
    if (program == Program::Simulator) {
        if (result.fms_config.empty()) result.fms_config = installed_file;
    } else if (result.config.empty()) {
        result.config = installed_file;
    }
    return result;
}

std::string address(const Endpoint& endpoint) {
    const auto host = endpoint.host.contains(':') ? "[" + endpoint.host + "]" : endpoint.host;
    return host + ":" + std::to_string(endpoint.port);
}

std::string listener(const ServiceEndpoint& service) {
    return address({service.listen, service.client.port});
}

std::string gateway_probe(const Gateway& gateway) {
    auto host = gateway.listen;
    if (host == "0.0.0.0") host = "127.0.0.1";
    if (host == "::") host = "::1";
    return address({host, gateway.port});
}

std::string password(const std::filesystem::path& config, Credential credential) {
    const auto path = config.parent_path() / "credentials" / filename(credential);
    if (!std::filesystem::is_regular_file(path))
        throw ConfigError(Error::Read, path.string(), "expected a credential file");
    std::ifstream input(path, std::ios::binary);
    std::string value;
    if (!std::getline(input, value) || input.peek() != std::char_traits<char>::eof() || input.bad())
        throw ConfigError(Error::Read, path.string(), "expected one readable line");
    if (value.ends_with('\r')) value.pop_back();
    if (value.empty() || value.find_first_of("\r\0", 0, 2) != value.npos)
        throw ConfigError(Error::Read, path.string(), "invalid credential");
    return value;
}

std::string postgres_connection(const Postgres& db, const std::filesystem::path& config) {
    auto connection = "host=" + quote(db.server.host) + " port=" + std::to_string(db.server.port) +
                      " dbname=" + quote(db.database) + " user=" + quote(db.username);
    const auto directory = config.parent_path() / "credentials";
    const auto passfile = directory / "postgresql_passfile";
    if (std::filesystem::exists(passfile)) {
        if (std::filesystem::exists(directory / "postgresql_password"))
            throw ConfigError(Error::Read, "postgresql", "choose one password source");
        using std::filesystem::perms;
        if (!std::filesystem::is_regular_file(passfile) ||
            (std::filesystem::status(passfile).permissions() & (perms::group_all | perms::others_all)) != perms::none ||
            std::ifstream(passfile).peek() == std::char_traits<char>::eof())
            throw ConfigError(Error::Read, passfile.string(), "expected a private, readable, non-empty passfile");
        return connection + " passfile=" + quote(passfile.string());
    }
    return connection + " password=" + quote(password(config, Credential::Postgres));
}

} // namespace compass_config
