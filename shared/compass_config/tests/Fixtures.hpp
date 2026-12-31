#pragma once

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>

namespace fixtures {

inline std::string read(const std::filesystem::path& path) {
    std::ifstream input(path);
    if (!input) throw std::runtime_error("missing test input");
    return {std::istreambuf_iterator<char>(input), {}};
}

inline void replace(std::string& text, const std::string& old, const std::string& replacement) {
    const auto index = text.find(old);
    if (index == text.npos) throw std::runtime_error("missing fixture field: " + old);
    text.replace(index, old.size(), replacement);
}

inline std::string draft() {
    auto result = read(FMS_EXAMPLE);
    replace(result, "schema_version: 2", "schema_version: 1");
    replace(result, "assignment_time_limit_ms:", "ASSIGNMENT_TIME_LIMIT_MS:");
    replace(result, "clear_path:", "CLEAR_PATH:");
    replace(result, "auto_parking:", "AUTO_PARKING:");
    replace(result, "parking_idle_timeout_sec:", "PARKING_IDLE_TIMEOUT_SEC:");
    replace(result, "auto_charging:", "AUTO_CHARGING:");
    replace(result, "charging_interrupt_enabled:", "CHARGING_INTERRUPT_ENABLED:");
    replace(result, "charging_interrupt_level:", "CHARGING_INTERRUPT_LEVEL:");
    return result;
}

class File {
public:
    explicit File(const std::string& contents = read(FMS_EXAMPLE)) {
        auto pattern = (std::filesystem::temp_directory_path() / "compass-test-XXXXXX").string();
        if (!::mkdtemp(pattern.data())) throw std::runtime_error("cannot create temporary directory");
        directory = pattern;
        path = directory / "config.yaml";
        std::ofstream out(path);
        out << contents;
        out.close();
        if (!out) throw std::runtime_error("cannot write temporary configuration");
    }

    ~File() {
        std::error_code ignored;
        std::filesystem::remove_all(directory, ignored);
    }

    std::filesystem::path directory;
    std::filesystem::path path;
};

} // namespace fixtures
