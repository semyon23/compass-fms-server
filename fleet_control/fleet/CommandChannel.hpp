#pragma once

#include "fleet/DispatchCommands.hpp"
#include "planning/runtime/PlanningRuntime.hpp"

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <variant>

namespace fleet_control::planning::dispatch {

struct Destination {
    std::string map;
    std::uint32_t version;
    std::string robot;
    std::string mission;
    bool operator==(const Destination&) const = default;
};

struct RecoveryPermit {
    std::uint64_t revision;
    std::uint64_t robot_epoch;
    bool operator==(const RecoveryPermit&) const = default;
};

// Control выдаёт допуск только для текущей привязки робота, карты и миссии.
// Изменение доступа между проверкой и передачей меняет generation.
struct Admission {
    std::string instance;
    std::uint32_t add_attempt;
    std::uint64_t generation;
    bool cancelling{};
    std::optional<RecoveryPermit> recovery{};
    std::string registration{};
    bool operator==(const Admission&) const = default;
};

using AdmissionLookup = std::function<std::optional<Admission>(const Destination&)>;

enum class Storage { Open, Uncertain, Conflict };
using MotionResponse = std::variant<std::monostate, fms::dispatch::v1::AddMissionResponse,
                                    fms::dispatch::v1::ExtendMissionResponse>;
using Observation = std::optional<fms::dispatch::v1::GetMissionResponse>;
using Preparation = std::expected<PreparedRequest, Issue>;

template<class T>
using Reply = std::function<void(T)>;

// Порты вызываются из цикла Control. Ответ возвращается в тот же поток.
// save подтверждает только переданную запись, после COMMIT.
struct Transport {
    using Record = fms::database::v1::ControlCommandRecord;
    std::function<void(Offers, std::uint32_t, Reply<Preparation>)> prepare;
    std::function<void(Record, Reply<Storage>)> save;
    std::function<void(Record, Reply<bool>)> discard;
    std::function<void(Request, std::optional<fms::dispatch::v1::MotionScope>, Reply<MotionResponse>)> send;
    std::function<void(fms::dispatch::v1::GetMissionRequest, Reply<Observation>)> read;
    std::function<void(fms::dispatch::v1::CancelMissionRequest, Reply<bool>)> cancel;
};

enum class Attention {
    InstallationFailed, PreparationFailed, StorageUncertain, JournalConflict, DiscardUncertain,
    ReconciliationRequired, WaitingForStop, OwnerUnavailable
};

struct DeliveryEvent {
    Destination target;
    std::string command_id;
    std::variant<Handling, Attention> result;
    Ticket ticket{};
    std::string registration{};
    bool sent{};
};

struct ChannelOwner {
    std::function<bool(runtime::Update)> post;
    std::function<snapshots::Milliseconds()> now;
    AdmissionLookup lookup;
    Reply<DeliveryEvent> report;
};

// Один канал на карту. RPC никогда не удерживает ссылку на MapPlanningContext.
class CommandChannel {
public:
    CommandChannel(ChannelOwner owner, Transport transport);
    [[nodiscard]] runtime::CommandSelection commands() const;
    void status(std::string instance, fms::v1::MissionStatus update);
    void state_received(MapPlanningContext& map, const std::string& robot);
    // В очереди достаточно локальной отмены. Здесь нужна уже назначенная миссия.
    void cancel(Destination target, std::uint32_t add_attempt);
    // Повторяет только запись, закрытие неотправленного или чтение. Повторной передачи нет.
    void review(const std::string& robot);
    // Сначала перекрываем выдачу. Уже начатый Put должен закончиться или быть сверён.
    void suspend(const std::string& robot);
    [[nodiscard]] bool journal_ready(const std::string& robot) const;
    [[nodiscard]] bool resume(const MapPlanningContext& map, const recovery::Ticket& ticket);
    // Только после подтверждения CloseMissionCommands. Сама карта здесь не изменяется.
    [[nodiscard]] bool closed(const MapPlanningContext& map,
                              const fms::database::v1::CloseMissionCommandsRequest& acknowledged);

private:
    struct State;
    std::shared_ptr<State> state_;
};

} // namespace fleet_control::planning::dispatch
