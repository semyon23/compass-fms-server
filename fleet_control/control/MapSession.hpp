#pragma once

#include "control/PlanningControl.hpp"
#include "services/RecoveryRpc.hpp"
#include "services/ServiceMissions.hpp"

#include <set>

namespace fleet_control::planning {

// Объект живёт от публикации карты до удаления её пустого контекста.
class MapSession : public std::enable_shared_from_this<MapSession> {
public:
    MapSession(ControlInputs inputs, std::string id);
    void attach();
    void reconfigure();
    void disconnect();
    void refresh(const std::string& instance);
    void synchronize();
    [[nodiscard]] service::Board service_status(snapshots::ClockSample now) const;
    void sample(MapPlanningContext& map, const snapshots::LiveState& sample);
    void lost(const std::string& robot);
    void departed(const std::string& robot);
    void status(const fms::v1::MissionStatus& status);
    void cancel(Mission& mission);
    [[nodiscard]] bool editable() const;
    [[nodiscard]] RouteApi::Assessment assess(const Mission& job, const std::string& robot) const;

private:
    MapPlanningContext& context() const;
    void notify();
    bool connect(const std::string& instance);
    void recheck(const std::string& robot, recovery::Cause cause);
    void read_step(const std::string& robot);
    void reviewed();
    void record_wait(const MapPlanningContext& map, const std::string& robot);
    void apply_cancel(Mission& mission);
    void delivery(const dispatch::DeliveryEvent& event);
    [[nodiscard]] std::optional<dispatch::Admission> admission(const dispatch::Destination& target) const;
    [[nodiscard]] std::optional<dispatch::StartInput> start_input(const dispatch::Command& command) const;
    void automation();
    void stop_charging(const service::StopCharging& stop);
    void selected(const service::Search& search, const service::Result& result);

    ControlInputs inputs_;
    std::string id_;
    std::string instance_;
    std::uint64_t generation_{1};
    std::uint64_t notified_{};
    std::shared_ptr<service::ServiceSchedule> schedule_;
    dispatch::CommandChannel commands_;
    dispatch::RecoveryTransport reader_;
    dispatch::RecoveryCycle recovery_;
    snapshots::SnapshotContext settings_{};
    runtime::Search search_{};
    assignment::Policy policy_{};
    std::set<std::string> steps_;
    std::set<std::string> reading_;
    bool searching_{};
};

} // namespace fleet_control::planning
