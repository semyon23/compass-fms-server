
#include "../include/RobotTable.hpp"
#include <google/protobuf/util/time_util.h>
#include "RegistryGuard.hpp"
#include <map>
#include <nlohmann/json.hpp>
#include <google/protobuf/util/json_util.h>
#include <stdexcept>

using google::protobuf::util::TimeUtil;

namespace
{
    // Столбцы в том порядке, в каком их читает row_to_spec.
    // labels — как текст JSON, время — миллисекунды unix.


    constexpr const char* kColumns =
        "robot_id, manufacturer, serial_number, name, labels::text, lifecycle, "
        "(extract(epoch FROM created_at) * 1000)::bigint, "
        "(extract(epoch FROM updated_at) * 1000)::bigint, registration_id::text, assigned_map_id, config_revision, "
        "(extract(epoch FROM assigned_at) * 1000)::bigint";

    dbv1::RobotLifecycle lifecycle_from_text(const std::string& text)
    {
        if (text == "ACTIVE") return dbv1::ROBOT_LIFECYCLE_ACTIVE;
        if (text == "PENDING_DELETE") return dbv1::ROBOT_LIFECYCLE_PENDING_DELETE;
        return dbv1::ROBOT_LIFECYCLE_UNSPECIFIED;
    }

    dbv1::RobotSpec row_to_spec(pqxx::row_ref row)
    {
        dbv1::RobotSpec spec;
        spec.set_robot_id(row[0].as<std::string>());
        spec.set_manufacturer(row[1].as<std::string>());
        spec.set_serial_number(row[2].as<std::string>());
        spec.set_name(row[3].as<std::string>());
        const auto labels = nlohmann::json::parse(row[4].as<std::string>());
        for (const auto& [key, value] : labels.items())
        {
            (*spec.mutable_labels())[key] = value.get<std::string>();
        }
        spec.set_lifecycle(lifecycle_from_text(row[5].as<std::string>()));
        *spec.mutable_created_at() = TimeUtil::MillisecondsToTimestamp(row[6].as<long long>());
        *spec.mutable_updated_at() = TimeUtil::MillisecondsToTimestamp(row[7].as<long long>());
        spec.set_registration_id(row[8].as<std::string>());
        if (!row[9].is_null()) spec.set_assigned_map_id(row[9].as<std::string>());
        spec.set_config_revision(row[10].as<std::uint64_t>());
        if (!row[11].is_null()) *spec.mutable_assigned_at() = TimeUtil::MillisecondsToTimestamp(row[11].as<long long>());
        return spec;
    }


    std::string labels_json(const dbv1::RobotSpec& spec)
    {
        std::map<std::string, std::string> labels(spec.labels().begin(), spec.labels().end());
        return nlohmann::json(labels).dump();
    }

    // C-4a: робот вместе со статусом и готовностью. LEFT JOIN: чего нет — NULL.
    // Столбец 12 — статус (пишет dispatch), 13 — availability (пишет control); их читает row_to_record.
    const std::string kSelectRecord = std::string("SELECT ") + kColumns +
        ", robot_status.status::text, robot_availability.availability::text"
        " FROM robots LEFT JOIN robot_status USING (robot_id) LEFT JOIN robot_availability USING (robot_id)";

    // C-4a: protobuf → JSON для столбца JSONB: новые поля в proto не требуют миграции
    std::string to_json(const google::protobuf::Message& message)
    {
        std::string json;
        if (!google::protobuf::util::MessageToJsonString(message, &json).ok())
        {
            throw std::runtime_error(std::string(message.GetTypeName()) + " -> JSON failed");
        }
        return json;
    }

    // C-4a: JSON из столбца JSONB → protobuf
    void from_json(const std::string& json, google::protobuf::Message& message)
    {
        google::protobuf::util::JsonParseOptions options;
        options.ignore_unknown_fields = true; // поле удалили из proto — старые записи всё равно читаются
        if (!google::protobuf::util::JsonStringToMessage(json, &message, options).ok())
        {
            throw std::runtime_error("stored JSON does not match " + std::string(message.GetTypeName()));
        }
    }

    dbv1::RobotRecord row_to_record(pqxx::row_ref row)
    {
        dbv1::RobotRecord record;
        *record.mutable_spec() = row_to_spec(row);
        if (!row[12].is_null())
        {
            from_json(row[12].as<std::string>(), *record.mutable_status());
        }
        if (!row[13].is_null()) // C-4a
        {
            from_json(row[13].as<std::string>(), *record.mutable_availability());
        }
        return record;
    }
} // namespace

std::optional<dbv1::RobotRecord> select_robot(pqxx::work& tx, const std::string& robot_id) {
    auto rows = tx.exec(kSelectRecord + " WHERE robot_id = $1", pqxx::params{robot_id});
    if (rows.empty()) {
        return std::nullopt;
    }
    return row_to_record(rows[0]);
}

std::vector<dbv1::RobotRecord> select_robots(pqxx::work& tx, bool include_deleting) {
    std::string sql = kSelectRecord;
    if (!include_deleting) {
        sql += " WHERE lifecycle = 'ACTIVE'";
    }
    sql += " ORDER BY robot_id";

    std::vector<dbv1::RobotRecord> robots;
    for (const auto& row : tx.exec(sql)) {
        robots.push_back(row_to_record(row));
    }
    return robots;
}

dbv1::RobotSpec insert_robot(pqxx::work& tx, const dbv1::RobotSpec& spec) {
    registry::require_map(tx, spec.assigned_map_id());
    auto rows = tx.exec(std::string("INSERT INTO robots (robot_id, manufacturer, serial_number, name, labels, assigned_map_id, assigned_at) "
                                    "VALUES ($1, $2, $3, $4, $5::jsonb, $6, clock_timestamp()) RETURNING ") + kColumns,
                        pqxx::params{spec.robot_id(), spec.manufacturer(), spec.serial_number(), spec.name(),
                                     labels_json(spec), spec.assigned_map_id()});
    return row_to_spec(rows[0]);
}

std::optional<dbv1::RobotSpec> update_robot(pqxx::work& tx, const dbv1::UpdateRobotRequest& request) {
    const auto& spec = request.spec();
    const auto& id = spec.robot_id();
    if (spec.has_assigned_map_id()) registry::require_map(tx, spec.assigned_map_id());
    const auto locked = tx.exec(std::string("SELECT ") + kColumns + " FROM robots WHERE robot_id = $1 FOR UPDATE",
                                pqxx::params{id});
    if (locked.empty()) return std::nullopt;
    const auto original = row_to_spec(locked[0]);
    if (spec.registration_id() != original.registration_id() || spec.config_revision() != original.config_revision())
        throw registry::Conflict("REGISTRATION_CHANGED", "Reload the robot configuration");
    if (original.lifecycle() != dbv1::ROBOT_LIFECYCLE_ACTIVE)
        throw registry::Conflict("INVALID_STATE", "Deletion is pending");
    if (spec.assigned_map_id() != original.assigned_map_id()) {
        if (!spec.has_assigned_map_id()) throw registry::Conflict("INVALID_INPUT", "Cannot clear assignedMapId");
        const auto& ids = request.confirmed_mission_ids();
        registry::check_change(tx, id, original.assigned_map_id(), {ids.begin(), ids.end()});
        tx.exec("DELETE FROM robot_availability WHERE robot_id = $1", pqxx::params{id});
    }
    const auto rows = tx.exec(std::string(
        "UPDATE robots SET name = $2, labels = $3::jsonb, assigned_map_id = NULLIF($4,''), "
        "assigned_at = CASE WHEN assigned_map_id IS DISTINCT FROM NULLIF($4,'') "
        "THEN clock_timestamp() ELSE assigned_at END, config_revision = config_revision + 1, updated_at = now() WHERE robot_id = $1 RETURNING ") + kColumns,
        pqxx::params{id, spec.name(), labels_json(spec), spec.assigned_map_id()});
    return row_to_spec(rows[0]);
}

bool set_robot_deleting(pqxx::work& tx, const std::string& robot_id) {
    auto result = tx.exec("UPDATE robots SET lifecycle = 'PENDING_DELETE', updated_at = now() WHERE robot_id = $1",
                          pqxx::params{robot_id});
    return result.affected_rows() > 0;
}

DeleteResult delete_robot(pqxx::work& tx, const std::string& robot_id) {
    auto result = tx.exec("DELETE FROM robots WHERE robot_id = $1 AND lifecycle = 'PENDING_DELETE'",
                          pqxx::params{robot_id});
    if (result.affected_rows() > 0) {
        return DeleteResult::Deleted;
    }
    // Не удалили: робота нет или он не помечен на удаление
    auto rows = tx.exec("SELECT 1 FROM robots WHERE robot_id = $1", pqxx::params{robot_id});
    return rows.empty() ? DeleteResult::NotFound : DeleteResult::NotDeleting;
}

void save_robot_status(pqxx::work& tx, const fms::v1::RobotStatus& status) {
    registry::require_registration(tx, status.robot_id(), status.registration_id());
    tx.exec("INSERT INTO robot_status (robot_id, status) VALUES ($1, $2::jsonb) "
            "ON CONFLICT (robot_id) DO UPDATE SET status = excluded.status, saved_at = now()",
            pqxx::params{status.robot_id(), to_json(status)});
}

bool save_factsheet(pqxx::work& tx, const std::string& robot_id, const std::string& factsheet_json,
                    long long received_at_ms, long long revision) {
    auto saved = tx.exec(
        "INSERT INTO robot_factsheets (robot_id, factsheet, received_at, revision) "
        "VALUES ($1, $2::jsonb, to_timestamp($3::bigint / 1000.0), $4) "
        "ON CONFLICT (robot_id) DO UPDATE SET factsheet = excluded.factsheet, "
        "received_at = excluded.received_at, revision = excluded.revision "
        "WHERE excluded.revision > robot_factsheets.revision OR "
        "(excluded.revision = robot_factsheets.revision AND "
        " ((excluded.revision = 0 AND excluded.received_at >= robot_factsheets.received_at) OR "
        "  (excluded.factsheet = robot_factsheets.factsheet AND excluded.received_at = robot_factsheets.received_at)))",
        pqxx::params{robot_id, factsheet_json, received_at_ms, revision});
    return saved.affected_rows() == 1;
}

std::optional<dbv1::GetFactsheetResponse> select_factsheet(pqxx::work& tx, const std::string& robot_id) {
    auto rows = tx.exec("SELECT factsheet::text, (extract(epoch FROM received_at) * 1000)::bigint, registration_id::text, revision "
                        "FROM robot_factsheets JOIN robots USING (robot_id) WHERE robot_id = $1",
                        pqxx::params{robot_id});
    if (rows.empty()) {
        return std::nullopt;
    }
    dbv1::GetFactsheetResponse factsheet;
    factsheet.set_factsheet_json(rows[0][0].as<std::string>());
    *factsheet.mutable_received_at() = TimeUtil::MillisecondsToTimestamp(rows[0][1].as<long long>());
    factsheet.set_registration_id(rows[0][2].as<std::string>());
    factsheet.set_revision(rows[0][3].as<long long>());
    return factsheet;
}

// C-4a: готовность пишет control; запись не меняет updated_at робота — это не изменение spec
void save_robot_availability(pqxx::work& tx, const std::string& robot_id,
                             const dbv1::RobotAvailability& availability) {
    tx.exec("INSERT INTO robot_availability (robot_id, availability) VALUES ($1, $2::jsonb) "
            "ON CONFLICT (robot_id) DO UPDATE SET availability = excluded.availability, saved_at = now()",
            pqxx::params{robot_id, to_json(availability)});
}
