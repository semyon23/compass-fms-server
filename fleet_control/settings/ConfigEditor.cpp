#include "settings/ConfigEditor.hpp"

#include "compass_config/ConfigError.hpp"
#include "compass_config/Startup.hpp"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <fcntl.h>
#include <fstream>
#include <sys/stat.h>
#include <unistd.h>
#include <utility>

namespace fleet_control::settings {
namespace {
using namespace compass_config;
using nlohmann::json;

Changes visible(const FmsConfig& config) {
    Changes result;
    for (const auto& [key, field] : parameters(config)) {
        if (field.mode != Mode::Unsupported) result.emplace(key, field.value);
    }
    return result;
}

json encode(const Changes& values) {
    auto result = json::object();
    for (const auto& [key, value] : values)
        std::visit([&](const auto& item) { result[key] = item; }, value);
    return result;
}

Changes decode(const json& values, const Schema& fields) {
    Changes result;
    if (!values.is_object()) throw ConfigError(Error::Read, "history", "invalid record");
    for (const auto& [key, value] : values.items()) {
        if (!fields.contains(key)) continue;
        if (value.is_string()) result[key] = value.get<std::string>();
        else if (value.is_boolean()) result[key] = value.get<bool>();
        else if (value.is_number_unsigned()) result[key] = value.get<std::uint64_t>();
        else if (value.is_number_float()) result[key] = value.get<double>();
        else throw ConfigError(Error::Read, "history", "invalid value");
    }
    return result;
}

std::vector<Entry> history(const std::filesystem::path& path, const FmsConfig& saved) {
    std::vector<Entry> entries;
    const auto status = std::filesystem::symlink_status(path);
    if (!std::filesystem::exists(status)) return entries;
    if (!std::filesystem::is_regular_file(status)) throw ConfigError(Error::Read, "history", "invalid file");
    std::ifstream input(path);
    if (!input) throw ConfigError(Error::Read, "history", "unavailable");
    const auto fields = parameters(saved);
    std::string line;
    while (std::getline(input, line)) {
        auto record = json::parse(line);
        const auto version = record.at("version").get<std::uint64_t>();
        if (version > saved.revision) continue;
        entries.push_back({version, record.at("at").get<std::int64_t>(), record.at("action").get<Action>(),
                           decode(record.at("previous"), fields), decode(record.at("changes"), fields)});
        if (entries.size() > 50) entries.erase(entries.begin());
    }
    if (!entries.empty() && entries.back().version != saved.revision)
        throw ConfigError(Error::Read, "history", "configuration was modified outside Control");
    if (!input.eof()) throw ConfigError(Error::Read, "history", "read failed");
    return entries;
}

class Audit {
public:
    explicit Audit(const std::filesystem::path& path)
        : fd_(::open(path.c_str(), O_WRONLY | O_APPEND | O_CREAT | O_NOFOLLOW | O_CLOEXEC | O_NONBLOCK, 0600)) {
        struct stat info{};
        if (fd_ < 0 || ::fstat(fd_, &info) || !S_ISREG(info.st_mode) || info.st_nlink != 1) {
            if (fd_ >= 0) ::close(fd_);
            throw ConfigError(Error::Write, "history", "audit unavailable");
        }
    }
    Audit(const Audit&) = delete;
    Audit& operator=(const Audit&) = delete;
    ~Audit() { ::close(fd_); }

    bool append(std::string_view line) const {
        while (!line.empty()) {
            const auto written = ::write(fd_, line.data(), line.size());
            if (written < 0 && errno == EINTR) continue;
            if (written <= 0) return false;
            line.remove_prefix(static_cast<std::size_t>(written));
        }
        return ::fsync(fd_) == 0;
    }
private:
    int fd_;
};

Changes restore(const Report& report, std::uint64_t target) {
    if (!target || target >= report.saved.revision || !report.audit_complete)
        throw ConfigError(Error::Field, "rollbackVersion", "invalid revision");
    auto version = report.saved.revision;
    Changes changes;
    for (auto it = report.history.rbegin(); it != report.history.rend(); ++it) {
        if (it->version != version) break;
        for (const auto& [key, value] : it->previous) changes[key] = value;
        if (--version == target) return changes;
    }
    throw ConfigError(Error::Field, "rollbackVersion", "history unavailable");
}

} // namespace

ConfigEditor::ConfigEditor(std::filesystem::path path)
    : file_(std::move(path)), defaults_(file_.parent_path() / "fms_config.example.yaml"),
      audit_(file_.string() + ".history") {}

bool ConfigEditor::authorized(std::string_view authorization) const {
    constexpr std::string_view prefix = "Bearer ";
    if (!authorization.starts_with(prefix) || file_.filename() == defaults_.filename()) return false;
    authorization.remove_prefix(prefix.size());
    try {
        const auto token = password(file_, Credential::ConfigWriter);
        if (token.size() < 32 || token.size() != authorization.size()) return false;
        unsigned difference{};
        for (std::size_t i = 0; i < token.size(); ++i)
            difference |= static_cast<unsigned char>(token[i] ^ authorization[i]);
        return difference == 0;
    } catch (const ConfigError&) {
        return false;
    }
}

Report ConfigEditor::read(const FmsConfig& active, std::string_view authorization) const {
    Report report{load_fms(file_), active, authorized(authorization)};
    if (!report.writable) return report;
    report.defaults_available = defaults_ != file_ && std::filesystem::is_regular_file(defaults_);
    try {
        report.history = history(audit_, report.saved);
    } catch (const std::exception&) {
        report.audit_complete = false;
    }
    return report;
}

Report ConfigEditor::save(const FmsConfig& active, std::string_view authorization, const Edit& edit) const {
    if (!authorized(authorization)) throw ConfigError(Error::Read, "authorization", "forbidden");
    auto report = read(active, authorization);
    if (!report.writable) throw ConfigError(Error::Read, "authorization", "forbidden");
    if (edit.expected != report.saved.revision) throw ConfigError(Error::Conflict, "revision", "reload");
    if (!report.audit_complete) throw ConfigError(Error::Write, "history", "audit unavailable");
    auto values = edit.changes;
    if (edit.action == Action::Rollback) values = restore(report, edit.target);
    if (edit.action == Action::Reset) {
        if (!report.defaults_available) throw ConfigError(Error::Field, "reset", "defaults unavailable");
        values = visible(load_fms(defaults_));
    }
    auto next = propose(report.saved, active, values);
    if (next.changes.empty()) return report;
    const auto fields = parameters(next.saved);
    for (const auto& [key, value] : next.changes) {
        const auto mode = fields.at(key).mode;
        if (live(mode)) next.active.revision = report.saved.revision + 1;
        if (mode == Mode::NextCycle || mode == Mode::NextPlan) report.replan = true;
    }
    using namespace std::chrono;
    const auto at = duration_cast<milliseconds>(system_clock::now().time_since_epoch()).count();
    const auto version = report.saved.revision + 1;
    const auto line = json{{"version", version}, {"at", at}, {"actor", "CONFIG_WRITER"},
                           {"result", "SAVED"}, {"action", edit.action}, {"previous", encode(next.previous)},
                           {"changes", encode(next.changes)}}.dump() + "\n";
    Audit audit(audit_);
    next.saved.revision = save_fms(file_, next.saved);
    report.audit_complete = audit.append(line);
    report.history.push_back({version, at, edit.action, std::move(next.previous), std::move(next.changes)});
    if (report.history.size() > 50) report.history.erase(report.history.begin());
    report.changed = true;
    report.saved = std::move(next.saved);
    report.active = std::move(next.active);
    return report;
}

} // namespace fleet_control::settings
