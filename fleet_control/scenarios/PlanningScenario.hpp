#pragma once

#include "DispatchDouble.hpp"
#include "fleet/ExecutionRecovery.hpp"
#include "missions/MissionCatalog.hpp"
#include "planning/tests/RuntimeFixture.hpp"

#include <cstddef>
#include <functional>
#include <optional>
#include <string_view>
#include <vector>

namespace fleet_control::planning::scenarios {

namespace db = fms::database::v1;

struct Exchange {
    dispatch::PreparedRequest request;
    dispatch::Ticket ticket;
};

// Все операции с контекстом идут через канал Control. Тест управляет только входами и порядком ответов.
class PlanningScenario {
public:
    PlanningScenario();
    void update(runtime::Update action);
    void settle();
    PlanningFailure wait_for_failure();

    void submit();
    void receive_status();
    api::RobotStatus sample(snapshots::Milliseconds elapsed = snapshots::Milliseconds{10});
    snapshots::Change publish(const api::RobotStatus& status, runtime::Update after = {});
    dispatch::Request send();
    void cancel();
    recovery::Ticket interrupt(recovery::Cause reason);
    recovery::Ticket restart_after(PlanningScenario& previous);
    MapResult<> restore(const recovery::Ticket& ticket, const api::RobotStatus& status);

    [[nodiscard]] snapshots::Milliseconds now() const { return control_.time.elapsed; }
    [[nodiscard]] const Mission* submitted() const { return catalog_.latest(job_.mission_id); }
    [[nodiscard]] std::size_t assignments() const { return assignments_; }
    [[nodiscard]] std::size_t commands() const { return commands_.size(); }
    [[nodiscard]] auto routes(std::string_view map) const { return runtime_.routes(map); }
    Exchange& command(std::size_t index) { return commands_.at(index); }

    DispatchDouble peer;
    std::vector<db::StoredControlCommand> journal;

private:
    void synchronize(MapPlanningContext& map);
    void wait(const std::function<bool()>& ready);
    runtime::AutomaticPlanning automatic();
    std::vector<dispatch::Selection> select(const dispatch::Offers& offers);

    runtime::test::Control control_;
    const mission_planning_core::MissionRequest job_ = assignment_test::request("M", "C");
    std::optional<dispatch::PreparedRequest> selected_;
    std::vector<Exchange> commands_;
    MissionCatalog catalog_;
    std::size_t next_to_send_{};
    std::size_t next_id_{1};
    std::size_t assignments_{};
    std::size_t completed_{};
    std::optional<PlanningFailure> failure_;
    runtime::PlanningRuntime runtime_;
};

} // namespace fleet_control::planning::scenarios
