#include "RegistryGuard.hpp"
#include <nlohmann/json.hpp>

namespace registry {
namespace {

std::vector<std::string> identifiers(const pqxx::result& rows) {
    std::vector<std::string> ids;
    for (const auto& row : rows) ids.push_back(row[0].as<std::string>());
    return ids;
}

std::vector<std::string> missions(pqxx::work& tx, const std::string& robot, const std::string& source_map) {
    return identifiers(tx.exec(
        "SELECT mission_id FROM missions WHERE body->>'requestedRobotId' = $1 "
        "AND state NOT IN ('COMPLETED','CANCELED','FAILED') AND ($2 = '' OR map_id = $2) ORDER BY mission_id",
        pqxx::params{robot, source_map}));
}

void require_idle(pqxx::work& tx, const std::string& robot) {
    const auto active = identifiers(tx.exec(
        "SELECT mission_id FROM missions WHERE robot_id = $1 "
        "AND state NOT IN ('COMPLETED','CANCELED','FAILED') ORDER BY mission_id", pqxx::params{robot}));
    if (!active.empty()) throw Conflict("ROBOT_BUSY", "Robot has an active mission", active);
    const auto commands = identifiers(tx.exec(
        "SELECT command_id FROM control_commands WHERE robot_id = $1 AND NOT resolved ORDER BY command_id",
        pqxx::params{robot}));
    if (!commands.empty()) throw Conflict("INVALID_STATE", "Unresolved motion commands", commands);
}

} // namespace

void require_map(pqxx::work& tx, const std::string& map) {
    if (map.empty()) throw Conflict("INVALID_INPUT", "assignedMapId is required");
    if (tx.exec("SELECT 1 FROM maps WHERE map_id = $1 FOR KEY SHARE", pqxx::params{map}).empty())
        throw Conflict("MAP_NOT_FOUND", "Map does not exist", {map});
}

void require_registration(pqxx::work& tx, const std::string& robot, const std::string& registration) {
    if (tx.exec("SELECT 1 FROM robots WHERE robot_id = $1 AND registration_id::text = $2 FOR KEY SHARE",
                pqxx::params{robot, registration}).empty())
        throw Conflict("REGISTRATION_CHANGED", "Robot registration has changed");
}

// Сериализуем приём новой заявки с изменением назначения и началом удаления.
void check_request(pqxx::work& tx, const std::string& map, const std::string& body,
                   const std::string& registration, const std::string& instance,
                   const std::string& version) {
    const auto current = tx.exec("SELECT map_instance_id::text, version::text FROM maps WHERE map_id = $1 FOR SHARE",
                                 pqxx::params{map});
    if (current.empty()) throw Conflict("MAP_NOT_FOUND", "Map does not exist", {map});
    if ((!instance.empty() && current[0][0].as<std::string>() != instance) ||
        (!version.empty() && current[0][1].as<std::string>() != version))
        throw Conflict("INVALID_STATE", "Reload the map", {map});
    const auto doc = nlohmann::json::parse(body);
    const auto requested = doc.find("requestedRobotId");
    if (requested == doc.end() || requested->is_null()) return;
    const auto rows = tx.exec("SELECT lifecycle, assigned_map_id, registration_id::text FROM robots WHERE robot_id = $1 FOR SHARE",
                              pqxx::params{requested->get<std::string>()});
    if (rows.empty() || rows[0][0].as<std::string>() != "ACTIVE")
        throw Conflict("INVALID_STATE", "Requested robot is missing or being removed");
    if (!registration.empty() && rows[0][2].as<std::string>() != registration)
        throw Conflict("REGISTRATION_CHANGED", "Robot registration has changed");
    if (rows[0][1].is_null()) throw Conflict("MAP_NOT_ASSIGNED", "Robot has no assigned map");
    if (rows[0][1].as<std::string>() != map)
        throw Conflict("MAP_MISMATCH", "Mission and assigned map differ");
}

void check_change(pqxx::work& tx, const std::string& robot, const std::string& source_map,
                  const std::vector<std::string>& confirmed) {
    require_idle(tx, robot);
    if (!tx.exec("SELECT 1 FROM robot_status WHERE robot_id = $1 AND "
                 "(status->>'driving' = 'true' OR COALESCE(status->>'missionId','') <> '')",
                 pqxx::params{robot}).empty())
        throw Conflict("ROBOT_BUSY", "Robot is moving or executing a mission");
    const auto waiting = source_map.empty() ? std::vector<std::string>{} : missions(tx, robot, source_map);
    if (waiting != confirmed)
        throw Conflict("CONFIRMATION_REQUIRED", "Addressed missions will wait on their original maps", waiting);
}

void check_removal(pqxx::work& tx, const std::string& robot, const std::string& registration) {
    if (tx.exec("SELECT 1 FROM robots WHERE robot_id = $1 AND registration_id::text = $2 FOR UPDATE",
                pqxx::params{robot, registration}).empty())
        throw Conflict("REGISTRATION_CHANGED", "Robot registration has changed");
    const auto pending = missions(tx, robot, {});
    if (!pending.empty())
        throw Conflict("ADDRESSED_MISSIONS", "Finish or cancel addressed missions before deletion", pending);
    require_idle(tx, robot);
}

void check_map_removal(pqxx::work& tx, const std::string& map, const std::string& instance,
                       unsigned version) {
    const auto rows = tx.exec("SELECT map_instance_id::text, version FROM maps WHERE map_id = $1 FOR UPDATE",
                              pqxx::params{map});
    if (rows.empty()) return;
    if (rows[0][0].as<std::string>() != instance || (version && rows[0][1].as<unsigned>() != version))
        throw Conflict("INVALID_STATE", "Map was replaced", {map});
    const auto robots = identifiers(tx.exec(
        "SELECT robot_id FROM robots LEFT JOIN robot_status USING (robot_id) "
        "WHERE assigned_map_id = $1 OR status->'pose'->>'mapId' = $1 ORDER BY robot_id", pqxx::params{map}));
    if (!robots.empty()) throw Conflict("INVALID_STATE", "Assigned or present robots prevent deletion", robots);
    const auto jobs = identifiers(tx.exec("SELECT mission_id FROM missions WHERE map_id = $1 "
        "AND state NOT IN ('COMPLETED','CANCELED','FAILED') ORDER BY mission_id", pqxx::params{map}));
    if (!jobs.empty()) throw Conflict("INVALID_STATE", "Unfinished missions prevent deletion", jobs);
    const auto commands = identifiers(tx.exec(
        "SELECT command_id FROM control_commands WHERE map_id = $1 AND NOT resolved ORDER BY command_id",
        pqxx::params{map}));
    if (!commands.empty()) throw Conflict("INVALID_STATE", "Unresolved motion commands", commands);
}

} // namespace registry
