#pragma once

#include "fleet_dispatch.pb.h"

#include <chrono>
#include <cstdint>

namespace fleet_control::planning::scenarios {

namespace api = fms::v1;
namespace wire = fms::dispatch::v1;

// Один робот на маршруте A — X — B — C. Dispatch получает только сообщения протокола.
class DispatchDouble {
public:
    using Checkpoint = api::GetExecutionCheckpointResponse;
    using Inventory = wire::GetRecoveryInventoryResponse;

    explicit DispatchDouble(std::chrono::milliseconds passport) : passport_(passport) {}

    wire::AddMissionResponse accept(const wire::AddMissionRequest& request);
    wire::ExtendMissionResponse accept(const wire::ExtendMissionRequest& request);
    void accept(const wire::CancelMissionRequest& request);
    void arrive_at_x();
    void arrive_at_b();
    void confirm_extension();
    void finish();
    void reconnect();

    [[nodiscard]] api::RobotStatus sample(std::chrono::milliseconds received_at);
    [[nodiscard]] const wire::GetMissionResponse& current() const { return live_; }
    [[nodiscard]] const Checkpoint& checkpoint() const { return saved_; }
    [[nodiscard]] Inventory inventory() const;

private:
    api::MoveProgress& progress();
    void arrive(std::uint32_t visit);
    void save(Checkpoint::Kind kind);

    std::chrono::milliseconds passport_;
    wire::GetMissionResponse live_;
    Checkpoint saved_;
    std::uint64_t epoch_{3};
    std::uint32_t header_{};
};

} // namespace fleet_control::planning::scenarios
