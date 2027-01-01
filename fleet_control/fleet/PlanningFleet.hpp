#pragma once

#include "fleet/PlanningInputs.hpp"
#include "maps/PlanningMaps.hpp"

#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace fleet_control::planning {

struct ProfileRequest {
    fms::database::v1::RobotSpec spec;
    robot::Revision revision;
    std::uint64_t token{};
};

using ProfileResult = std::expected<robot::RobotProfile, robot::RobotIssue>;

// События реестра, потока Dispatch и завершения RPC поступают в один поток Control.
class PlanningFleet {
public:
    using RequestProfile = std::function<void(ProfileRequest)>;
    using Clock = std::function<snapshots::ClockSample()>;

    PlanningFleet(PlanningMaps& maps, snapshots::Milliseconds timeout, Clock now,
                  RequestProfile request, PlanningMaps::Report report);

    void open_stream(std::string instance);
    void registry_ready(bool ready);
    void registered(const fms::database::v1::RobotSpec& spec);
    void exclude(const std::string& robot);
    void keep_only(const std::set<std::string>& roster);
    void availability(const std::string& id, const fms::database::v1::RobotAvailability& value);
    void status(const fms::v1::RobotStatus& status);
    void profile_received(const ProfileRequest& request, ProfileResult result);
    void map_loaded(const std::string& id);

    [[nodiscard]] const robot::RobotProfile* profile(const std::string& id) const;
    [[nodiscard]] std::vector<std::string> roster(const std::string& map) const;
    [[nodiscard]] double critical_level(const std::string& robot) const;
    void restore_access(MapPlanningContext& map, const std::string& id);
    using Applied = std::function<void(MapPlanningContext&, const std::string&, const MapResult<snapshots::Change>&)>;
    std::function<bool(snapshots::LiveState, Applied)> submit;
    std::function<void(MapPlanningContext&, const snapshots::LiveState&)> on_sample;
    std::function<void(const std::string&)> on_profile;

private:
    struct Member {
        std::optional<fms::database::v1::RobotSpec> spec;
        std::optional<fms::v1::RobotStatus> live;
        std::optional<robot::Revision> revision;
        std::optional<robot::RobotProfile> profile;
        snapshots::AssignmentAccess access;
        std::string map_id;
        std::string invalid_field;
        std::uint64_t loading{};
        std::uint64_t submitted{};
        bool excluded{};
        bool retry_on_sync{};
        bool awaiting_fresh{};
        bool needs_reconciliation{};
    };

    void change_registration(const std::string& id, Member& member);
    bool locate(const std::string& id, Member& member, const std::string& map);
    void update(const std::string& id, Member& member);
    void accepted(MapPlanningContext& map, const snapshots::LiveState& state,
                  const MapResult<snapshots::Change>& result, std::uint64_t token);
    void wait(const std::string& id, Member& member);
    void refresh_registry();

    PlanningMaps& maps_;
    snapshots::Milliseconds timeout_;
    Clock now_;
    RequestProfile request_;
    PlanningMaps::Report report_;
    std::map<std::string, Member> members_;
    std::set<std::string> unlocated_;
    std::string instance_;
    std::uint64_t request_sequence_{};
    bool synchronized_{};
};

} // namespace fleet_control::planning
