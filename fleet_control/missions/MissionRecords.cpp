#include "missions/MissionRecords.hpp"
#include "missions/MissionTrace.hpp"
#include "missions/Visits.hpp"

#include <google/protobuf/util/time_util.h>
#include <stdexcept>

namespace mission_records {
namespace dbv1 = fms::database::v1;
using google::protobuf::util::TimeUtil;

namespace {

dbv1::MissionRecord record_of(const Mission& mission) {
    dbv1::MissionRecord record;
    record.set_mission_id(mission.id);
    record.set_map_id(mission.map_id);
    record.set_robot_id(mission.robot_id);
    record.set_state(mission.state);
    record.set_priority(mission.priority);
    auto document = mission_json(mission);
    if (visits::has_exchange(mission)) {
        const auto internal = execution_json(mission);
        for (const auto* key : {"steps", "stepStates", "currentStep"})
            document["_execution"][key] = internal.at(key);
    }
    if (mission.trace.candidates) document["_assignmentCandidates"] = *mission.trace.candidates;
    record.set_body_json(document.dump());
    *record.mutable_created_at() = TimeUtil::MillisecondsToTimestamp(mission.created_at_ms);
    *record.mutable_updated_at() = TimeUtil::MillisecondsToTimestamp(mission.updated_at_ms);
    if (mission.finished_at_ms) {
        *record.mutable_finished_at() = TimeUtil::MillisecondsToTimestamp(*mission.finished_at_ms);
    }
    return record;
}

void append(dbv1::SaveMissionRequest& request, const std::vector<MissionEvent>& events, std::int64_t at,
            const std::string& instance) {
    for (const auto& event : events) {
        auto& row = *request.add_events();
        *row.mutable_at() = TimeUtil::MillisecondsToTimestamp(at);
        row.set_robot_id(event.robot_id);
        row.set_type(event.type);
        auto details = event.details;
        if (!instance.empty()) details["instanceId"] = instance;
        row.set_details_json(details.dump());
    }
}

} // namespace

dbv1::SaveMissionRequest create(const Mission& mission, const std::string& instance) {
    dbv1::SaveMissionRequest request;
    request.set_create_once(true);
    *request.mutable_mission() = record_of(mission);
    append(request, mission_trace::history(nullptr, mission, ""), mission.created_at_ms, instance);
    return request;
}

dbv1::SaveMissionRequest save(const MissionCatalog::Write& write, const std::string& instance) {
    dbv1::SaveMissionRequest request;
    *request.mutable_mission() = record_of(write.mission);
    request.mutable_mission()->set_dispatch_final_version(write.dispatch_final_version);
    for (const auto& change : write.history) append(request, change.events, change.at, instance);
    return request;
}

Mission decode(const dbv1::MissionRecord& record) {
    Mission mission;
    try {
        mission = mission_from_json(nlohmann::json::parse(record.body_json()));
    } catch (const std::exception& e) {
        throw std::invalid_argument("invalid mission " + record.mission_id() + ": " + e.what());
    }
    if (mission.id != record.mission_id() || mission.map_id != record.map_id() ||
        mission.robot_id != record.robot_id() || mission.priority != record.priority() ||
        mission.state != record.state() || mission.created_at_ms != TimeUtil::TimestampToMilliseconds(record.created_at()) ||
        mission.updated_at_ms != TimeUtil::TimestampToMilliseconds(record.updated_at()) ||
        mission.finished_at_ms.has_value() != record.has_finished_at() ||
        (mission.finished_at_ms && *mission.finished_at_ms != TimeUtil::TimestampToMilliseconds(record.finished_at())))
        throw std::invalid_argument("mission columns disagree with document " + record.mission_id());
    return mission;
}

MissionCatalog restore(const dbv1::ListActiveMissionsResponse& response) {
    MissionCatalog snapshot;
    for (const auto& record : response.missions()) {
        if (record.dispatch_final_version() || !snapshot.accept(decode(record)))
            throw std::invalid_argument("invalid or duplicate active mission " + record.mission_id());
    }
    for (const auto& record : response.last_completed_by_robot()) {
        const auto mission = decode(record);
        if (mission.state != "COMPLETED" || mission.steps.empty() || !mission.finished_at_ms ||
            mission.robot_id.empty() || snapshot.find(mission.id))
            throw std::invalid_argument("invalid completed visit " + record.mission_id());
        snapshot.remember_visit(mission);
        snapshot.remember_drop(mission);
    }
    return snapshot;
}

} // namespace mission_records
