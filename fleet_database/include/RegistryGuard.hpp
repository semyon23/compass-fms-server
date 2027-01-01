#pragma once

#include <pqxx/pqxx>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace registry {

struct Conflict : std::runtime_error {
    std::string code;
    std::vector<std::string> ids;
    Conflict(std::string reason, std::string message, std::vector<std::string> affected = {})
        : std::runtime_error(message), code(std::move(reason)), ids(std::move(affected)) {}
};

void require_map(pqxx::work& tx, const std::string& map);
void require_registration(pqxx::work& tx, const std::string& robot, const std::string& registration);
void check_request(pqxx::work& tx, const std::string& map, const std::string& body,
                   const std::string& registration = {}, const std::string& instance = {},
                   const std::string& version = {});
void check_removal(pqxx::work& tx, const std::string& robot, const std::string& registration);
void check_change(pqxx::work& tx, const std::string& robot, const std::string& source_map,
                  const std::vector<std::string>& confirmed);
void check_map_removal(pqxx::work& tx, const std::string& map, const std::string& instance,
                       unsigned version = 0);

} // namespace registry
