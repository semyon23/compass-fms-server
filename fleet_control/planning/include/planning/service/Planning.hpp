#pragma once

#include "planning/assignment/Selection.hpp"
#include "planning/service/Space.hpp"

namespace fleet_control::planning::service {

enum class Reason { Work, AlreadyParked, MissingPower, MissingLimits, Critical, NoChargingAction,
                    WaitingForSpace, IdleTimer, Reserved, NoExit };

struct Need {
    mission_planning_core::MissionType type;
    std::string waiting_for{};
    snapshots::Milliseconds idle_since{};
};

struct Proposal {
    Need need;
    mission_planning_core::Assignment assignment;
    Space space;
};

struct Input {
    Frame frame;
    Policy policy;
    std::uint64_t revision;
    std::uint64_t catalog_revision;
    std::vector<Site> sites;
    Claims claims;
    std::map<std::string, Need> needs;
    std::map<std::string, Reason> waiting;
    std::optional<snapshots::Milliseconds> wake_at;
};

struct Result {
    std::shared_ptr<const MapCalculation> source;
    std::vector<Proposal> proposals;
    std::map<std::string, Reason> waiting;
    bool partial{};
    // Only pairs with a feasible, evaluated route and a checked departure.
    std::vector<mission_planning_core::Candidate> evaluated{};
};

// Владелец карты хранит только непрерывный простой. Задания для рабочего потока владеют снимком.
class IdleTimes {
public:
    void update(Input& input);
private:
    struct Idle {
        snapshots::Session session;
        std::string node;
        snapshots::Milliseconds since;
        snapshots::Milliseconds last;
    };
    std::map<std::string, Idle> idle_;
};

class Search {
public:
    explicit Search(Input input) : input_(std::move(input)) {}
    [[nodiscard]] const Input& input() const { return input_; }
    [[nodiscard]] std::expected<Result, assignment::Failure>
    run(assignment::Policy policy, assignment::Clock now = std::chrono::steady_clock::now);

private:
    Input input_;
    std::map<std::string, assignment::Progress> progress_;
};

[[nodiscard]] bool charge_due(const std::optional<double>& level, const robot::ChargingLimits& limits);
[[nodiscard]] bool supports(const mission_planning_core::RobotSnapshot& robot, std::string_view action,
                            mission_planning_core::ActionScope scope);

} // namespace fleet_control::planning::service
