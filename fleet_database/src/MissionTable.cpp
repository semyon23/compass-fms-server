#include "../include/MissionTable.hpp"
#include "ExecutionHead.hpp"
#include <google/protobuf/util/time_util.h>
#include <nlohmann/json.hpp>
#include <stdexcept>

using google::protobuf::util::TimeUtil;

namespace
{
    std::string columns(const std::string& body) {
        return "mission_id, map_id, robot_id, state, priority, " + body + "::text, "
        "(extract(epoch FROM created_at) * 1000)::bigint, "
        "(extract(epoch FROM updated_at) * 1000)::bigint, "
        "(extract(epoch FROM finished_at) * 1000)::bigint, dispatch_final_version";
    }

    const auto kColumns = columns("body");
    const auto kDisplayColumns = columns("(body - '_assignmentCandidates' - '_execution')");

    dbv1::MissionRecord row_to_mission(pqxx::row_ref row)
    {
        dbv1::MissionRecord mission;
        mission.set_mission_id(row[0].as<std::string>());
        mission.set_map_id(row[1].as<std::string>());
        if (!row[2].is_null()) {
            mission.set_robot_id(row[2].as<std::string>());
        }
        mission.set_state(row[3].as<std::string>());
        mission.set_priority(row[4].as<uint32_t>());
        mission.set_body_json(row[5].as<std::string>());
        *mission.mutable_created_at() = TimeUtil::MillisecondsToTimestamp(row[6].as<long long>());
        *mission.mutable_updated_at() = TimeUtil::MillisecondsToTimestamp(row[7].as<long long>());
        if (!row[8].is_null()) {
            *mission.mutable_finished_at() = TimeUtil::MillisecondsToTimestamp(row[8].as<long long>());
        }
        if (!row[9].is_null()) mission.set_dispatch_final_version(row[9].as<std::uint64_t>());
        return mission;
    }
    // Отображаем причину ожидания по текущему назначению. Тело заявки и счётчики не меняем.
    const std::string kWaitingReason =
        ", CASE WHEN state = 'QUEUED' AND body->>'requestedRobotId' IS NOT NULL THEN "
        "(SELECT CASE WHEN r.assigned_map_id IS NULL THEN 'MAP_NOT_ASSIGNED' "
        "WHEN r.assigned_map_id <> missions.map_id THEN 'MAP_MISMATCH' END "
        "FROM robots r WHERE r.robot_id = missions.body->>'requestedRobotId') END";

    dbv1::MissionRecord display_mission(pqxx::row_ref row) {
        auto result = row_to_mission(row);
        if (!row[10].is_null()) {
            auto body = nlohmann::json::parse(result.body_json());
            body["waitingReason"] = row[10].as<std::string>();
            result.set_body_json(body.dump());
        }
        return result;
    }
} // namespace

std::optional<dbv1::MissionRecord> select_display_mission(pqxx::work& tx, const std::string& id) {
    auto rows = tx.exec(std::string("SELECT ") + kColumns + kWaitingReason + " FROM missions WHERE mission_id = $1",
                        pqxx::params{id});
    if (rows.empty()) return std::nullopt;
    auto result = display_mission(rows[0]);
    using nlohmann::json;
    auto body = json::parse(result.body_json());
    body.erase("_execution");
    if (const auto candidates = body.find("_assignmentCandidates"); candidates != body.end()) {
        auto exclusions = json::array();
        for (auto& row : *candidates) {
            if (row.value("status", "") != "EXCLUDED") continue;
            row["reason"] = row.value("reasonCode", "");
            exclusions.push_back(std::move(row));
        }
        body.erase(candidates);
        const auto assignment = body.value("assignment", json(nullptr));
        body["assignmentDiagnostics"] = {
            {"missionId", id}, {"exclusions", std::move(exclusions)},
            {"missingMasses", assignment.is_object() ? assignment.value("missingMasses", json::array()) : json::array()}};
    }
    result.set_body_json(body.dump());
    return result;
}

bool save_mission(pqxx::work& tx, const dbv1::MissionRecord& mission, bool create_once) {
    if (mission.dispatch_final_version()) {
        fms::v1::GetExecutionCheckpointRequest request;
        request.set_mission_id(mission.mission_id());
        fms::v1::GetExecutionCheckpointResponse stored;
        const bool found = execution_head::lookup(tx, request, stored);
        const auto& status = stored.status();
        if (!found || !stored.has_add_attempt() || !stored.has_status() ||
            stored.checkpoint_version() != mission.dispatch_final_version() ||
            stored.robot_id() != mission.robot_id() ||
            fms::v1::MissionState_Name(status.state()) != "MISSION_STATE_" + mission.state() ||
            (mission.state() == "COMPLETED" &&
             stored.kind() != fms::v1::GetExecutionCheckpointResponse::CONFIRMED_TERMINAL))
            throw std::domain_error("mission does not match the stored dispatch final");
    }
    // Пустой robot_id и отсутствующий finished_at — NULL
    std::optional<std::string> robot_id;
    if (!mission.robot_id().empty()) {
        robot_id = mission.robot_id();
    }
    std::optional<long long> finished_at;
    if (mission.has_finished_at()) {
        finished_at = TimeUtil::TimestampToMilliseconds(mission.finished_at());
    }

    const auto rows = tx.exec("INSERT INTO missions (mission_id, map_id, robot_id, state, priority, body, "
            "created_at, updated_at, finished_at, dispatch_final_version) "
            "VALUES ($1, $2, $3, $4, $5, $6::jsonb, "
            "to_timestamp($7::bigint / 1000.0), to_timestamp($8::bigint / 1000.0), "
            "to_timestamp($9::bigint / 1000.0), NULLIF($10::bigint,0)) "
            "ON CONFLICT (mission_id) DO UPDATE SET "
            "map_id = EXCLUDED.map_id, robot_id = EXCLUDED.robot_id, state = EXCLUDED.state, "
            "priority = EXCLUDED.priority, body = EXCLUDED.body, created_at = EXCLUDED.created_at, "
            "updated_at = EXCLUDED.updated_at, finished_at = EXCLUDED.finished_at, "
            "dispatch_final_version = EXCLUDED.dispatch_final_version "
            "WHERE NOT $11::boolean AND missions.dispatch_final_version IS NULL AND "
            "(NOT (EXCLUDED.body ? 'missionRevision') OR missions.body IS DISTINCT FROM EXCLUDED.body "
            "OR missions.dispatch_final_version IS DISTINCT FROM EXCLUDED.dispatch_final_version) AND "
            "(EXCLUDED.dispatch_final_version IS NULL OR missions.state NOT IN "
            "('COMPLETED','CANCELED','FAILED') OR (missions.state=EXCLUDED.state "
            "AND missions.robot_id=EXCLUDED.robot_id AND missions.map_id=EXCLUDED.map_id)) RETURNING 1",
            pqxx::params{mission.mission_id(), mission.map_id(), robot_id, mission.state(),
                         static_cast<int>(mission.priority()), mission.body_json(),
                         TimeUtil::TimestampToMilliseconds(mission.created_at()),
                         TimeUtil::TimestampToMilliseconds(mission.updated_at()), finished_at,
                         static_cast<long long>(mission.dispatch_final_version()), create_once});
    if (!rows.empty()) return true;
    const auto stored = select_mission(tx, mission.mission_id());
    if (create_once && stored && stored->state() == "QUEUED" && mission.state() == "QUEUED" &&
        nlohmann::json::parse(stored->body_json()) == nlohmann::json::parse(mission.body_json())) return false;
    if (!create_once && stored && (mission.dispatch_final_version() != 0 ||
        nlohmann::json::parse(mission.body_json()).contains("missionRevision")) &&
        stored->dispatch_final_version() == mission.dispatch_final_version() &&
        stored->state() == mission.state() && stored->robot_id() == mission.robot_id() &&
        stored->map_id() == mission.map_id() && stored->priority() == mission.priority() &&
        TimeUtil::TimestampToMilliseconds(stored->created_at()) == TimeUtil::TimestampToMilliseconds(mission.created_at()) &&
        TimeUtil::TimestampToMilliseconds(stored->updated_at()) == TimeUtil::TimestampToMilliseconds(mission.updated_at()) &&
        stored->has_finished_at() == mission.has_finished_at() &&
        TimeUtil::TimestampToMilliseconds(stored->finished_at()) == TimeUtil::TimestampToMilliseconds(mission.finished_at()) &&
        nlohmann::json::parse(stored->body_json()) == nlohmann::json::parse(mission.body_json())) {
        return false;
    }
    throw std::domain_error("mission final already committed");
}

void insert_mission_events(pqxx::work& tx, const std::string& mission_id,
                           const google::protobuf::RepeatedPtrField<dbv1::MissionEvent>& events) {
    // Событий за одну запись — единицы, вставляем по одному
    for (const auto& event : events) {
        std::optional<std::string> robot_id;
        if (!event.robot_id().empty()) {
            robot_id = event.robot_id();
        }
        tx.exec("INSERT INTO events (at, source, type, mission_id, robot_id, details) "
                "VALUES (to_timestamp($1::bigint / 1000.0), 'MISSION', $2, $3, $4, $5::jsonb)",
                pqxx::params{TimeUtil::TimestampToMilliseconds(event.at()), event.type(), mission_id, robot_id,
                             event.details_json().empty() ? std::string("{}") : event.details_json()});
    }
}

std::optional<dbv1::MissionRecord> select_mission(pqxx::work& tx, const std::string& mission_id) {
    auto rows = tx.exec(std::string("SELECT ") + kColumns + " FROM missions WHERE mission_id = $1",
                        pqxx::params{mission_id});
    if (rows.empty()) {
        return std::nullopt;
    }
    return row_to_mission(rows[0]);
}

std::vector<dbv1::MissionRecord> select_active_missions(pqxx::work& tx) {
    // То же условие, что у индекса missions_active, — запрос идёт по нему
    std::vector<dbv1::MissionRecord> missions;
    for (const auto& row : tx.exec(std::string("SELECT ") + kColumns + " FROM missions "
                                   "WHERE state IN ('QUEUED', 'ASSIGNED', 'RUNNING', 'PAUSED', 'CANCELING') "
                                   "ORDER BY created_at")) {
        missions.push_back(row_to_mission(row));
    }
    return missions;
}

std::vector<dbv1::MissionRecord> select_last_completed_missions(pqxx::work& tx) {
    std::vector<dbv1::MissionRecord> missions;
    // Один поиск по индексу на зарегистрированного робота при старте control.
    for (const auto& row : tx.exec(std::string("SELECT ") + kColumns +
         " FROM (SELECT last_mission.* FROM robots r CROSS JOIN LATERAL "
         "(SELECT m.* FROM missions m WHERE m.robot_id = r.robot_id "
         "AND m.finished_at >= r.created_at AND m.state = 'COMPLETED' AND m.finished_at IS NOT NULL AND m.dispatch_final_version IS NOT NULL "
         "ORDER BY m.finished_at DESC, m.mission_id DESC LIMIT 1) last_mission) completed")) {
        missions.push_back(row_to_mission(row));
    }
    return missions;
}

std::vector<dbv1::MissionRecord> select_missions(pqxx::work& tx, const MissionFilter& filter) {
    // Один запрос на все сочетания фильтров: пустой фильтр отключает своё условие.
    // Курсор — сравнение пары, как в индексе missions_by_created (created_at DESC, mission_id DESC).
    // from/to — полуинтервал [from, to): соседние периоды не пересекаются
    std::vector<dbv1::MissionRecord> missions;
    for (const auto& row : tx.exec(
             std::string("SELECT ") + kDisplayColumns + kWaitingReason + " FROM missions "
             "WHERE ($1 = '' OR state = ANY(string_to_array($1, ','))) "
             "AND ($2 = '' OR robot_id = $2) "
             "AND ($3 = '' OR map_id = $3) "
             "AND ($4::bigint IS NULL OR (created_at, mission_id) < (to_timestamp($4::bigint / 1000.0), $5)) "
             "AND ($7::bigint IS NULL OR created_at >= to_timestamp($7::bigint / 1000.0)) "
             "AND ($8::bigint IS NULL OR created_at < to_timestamp($8::bigint / 1000.0)) "
             "ORDER BY created_at DESC, mission_id DESC LIMIT $6",
             pqxx::params{filter.states, filter.robot_id, filter.map_id, filter.before_created_ms,
                          filter.before_mission_id, filter.limit, filter.from_created_ms, filter.to_created_ms})) {
        missions.push_back(display_mission(row));
                          }
    return missions;
}
std::vector<std::string> select_mission_events(pqxx::work& tx, const std::string& mission_id, int limit) {
    // details || поля строки: при совпадении ключей побеждают поля строки — id, время и тип не подменить.
    // Время — ISO UTC с миллисекундами, как все времена контракта
    std::vector<std::string> events;
    for (const auto& row : tx.exec(
             R"(SELECT (details || jsonb_build_object(
                    'id', id,
                    'missionId', mission_id,
                    'at', to_char(at AT TIME ZONE 'UTC', 'YYYY-MM-DD"T"HH24:MI:SS.MS"Z"'),
                    'robotId', robot_id,
                    'type', type))::text
                FROM events WHERE mission_id = $1 AND source = 'MISSION'
                  AND type IN ('STATE','STEP','ACTION') ORDER BY id LIMIT $2)",
             pqxx::params{mission_id, limit})) {
        events.push_back(row[0].as<std::string>());
             }
    return events;
}
