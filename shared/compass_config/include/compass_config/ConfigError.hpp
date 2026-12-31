#pragma once

#include <stdexcept>
#include <string>

namespace compass_config {

enum class Error { Read, Syntax, Field, Schema, Conflict, Write, Durability };

class ConfigError : public std::runtime_error {
public:
    ConfigError(Error kind, const std::string& field, const std::string& reason)
        : std::runtime_error(field + ": " + reason), kind(kind), field(field) {}

    const Error kind;
    const std::string field;
};

} // namespace compass_config
