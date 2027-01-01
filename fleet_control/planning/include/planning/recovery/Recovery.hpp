#pragma once

#include "planning/assignment/Assignment.hpp"
#include "traffic_planning_core/PlanningRequest.hpp"

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <variant>

namespace fleet_control::planning::recovery {

enum class Cause { LinkLost, Restart, MissingJournal, Recheck, StorageLost, StreamLost };

struct Request {
    traffic_planning_core::Interruption loss;
    std::string dispatch_instance;
    std::optional<snapshots::Session> previous;
    Cause cause;
    // Последний header, уже полученный до повторного сбоя в той же сессии.
    std::optional<std::uint32_t> last_header{};
};

// Владелец карты меняет объект при каждом разрыве. Старый ответ не получит новое разрешение.
using Ticket = std::shared_ptr<const Request>;
using Tickets = std::map<std::string, Ticket>;

enum class Status { Active, PendingUpdate, RejectedUpdate, Completed, Cancelled };

struct Execution {
    assignment::Binding binding;
    snapshots::ConfirmedMove move;
    Status status;
    std::string command_id;
    std::uint32_t add_attempt;
    std::uint64_t checkpoint_version;
    std::set<std::string> command_ids;

    [[nodiscard]] bool terminal() const {
        return status == Status::Completed || status == Status::Cancelled;
    }
    [[nodiscard]] bool held() const {
        return status == Status::PendingUpdate || status == Status::RejectedUpdate;
    }
};

struct Completion {
    Status status;
    std::string mission_id;
    std::uint32_t add_attempt;
    std::uint64_t checkpoint_version;
    std::set<std::string> command_ids;
};

// Только после согласования полных списков открытых команд Control и миссий Dispatch.
struct Parked {};

struct Evidence {
    snapshots::LiveState state;
    std::variant<Parked, Execution> authority;
};

} // namespace fleet_control::planning::recovery
