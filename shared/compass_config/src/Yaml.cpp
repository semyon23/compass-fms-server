#include "compass_config/Yaml.hpp"
#include "compass_config/ConfigError.hpp"

#include <fstream>
#include <set>
#include <array>

namespace compass_config {
namespace {

void check_tree(const YAML::Node& node, const std::string& path, unsigned depth, std::size_t& remaining) {
    if (!remaining) throw ConfigError(Error::Syntax, "yaml", "document too large after expanding aliases");
    --remaining;
    if (depth > 32) throw ConfigError(Error::Syntax, path, "too many nested sections");
    if (node.IsMap()) {
        std::set<std::string> keys;
        for (const auto& entry : node) {
            if (!entry.first.IsScalar()) throw ConfigError(Error::Field, path, "expected a scalar key");
            const auto key = entry.first.Scalar();
            const auto field = path + "." + key;
            if (!keys.insert(key).second) throw ConfigError(Error::Field, field, "duplicate key");
            check_tree(entry.second, field, depth + 1, remaining);
        }
    } else if (node.IsSequence()) {
        for (std::size_t i = 0; i < node.size(); ++i)
            check_tree(node[i], path + "[" + std::to_string(i) + "]", depth + 1, remaining);
    }
}

} // namespace

YAML::Node parse_yaml(std::string_view text) {
    try {
        const auto documents = YAML::LoadAll(std::string(text));
        if (documents.size() != 1 || !documents.front().IsMap())
            throw ConfigError(Error::Syntax, "yaml", "expected one mapping document");
        std::size_t remaining = 100000;
        check_tree(documents.front(), "yaml", 0, remaining);
        return documents.front();
    } catch (const YAML::Exception& e) {
        // Parser diagnostics may contain credentials from the input.
        throw ConfigError(Error::Syntax, "yaml", "invalid syntax at line " + std::to_string(e.mark.line + 1));
    }
}

YAML::Node load_yaml(const std::filesystem::path& path) {
    std::ifstream file(path, std::ios::binary);
    if (!file) throw ConfigError(Error::Read, path.string(), "cannot open configuration");
    std::string content;
    std::array<char, 8192> chunk{};
    while (file.read(chunk.data(), chunk.size()) || file.gcount())
        content.append(chunk.data(), static_cast<std::size_t>(file.gcount()));
    if (file.bad() || !file.eof()) throw ConfigError(Error::Read, path.string(), "cannot read configuration");
    return parse_yaml(content);
}

} // namespace compass_config
