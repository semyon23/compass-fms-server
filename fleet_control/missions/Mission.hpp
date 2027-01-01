#ifndef FLEETMANAGERSYSTEM_MISSION_HPP
#define FLEETMANAGERSYSTEM_MISSION_HPP

#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <vector>

// Миссия fms (контракт UI, раздел 7): куда ехать и что там сделать. Её документ — объект Mission
// контракта: он же хранится в базе (MissionRecord.body_json) и отдаётся UI.
// Времена — миллисекунды Unix; в документе — ISO 8601 с миллисекундами.

struct MissionStep {
    std::string node_id;              // waypoint или станция карты
    nlohmann::json actions = nlohmann::json::array();   // [{actionType, blockingType?, actionParameters?}]
    std::string after_drop_mission_id;   // Зависимость, указанная при подаче заявки.
    std::string inferred_drop_mission_id; // Однозначная выгрузка, найденная при приёме заявки.
    bool exchange_pick{};
};

struct StepState {
    std::string state = "PENDING";    // PENDING | RUNNING | COMPLETED | FAILED | SKIPPED | CANCELED
    std::optional<int64_t> started_at_ms;
    std::optional<int64_t> finished_at_ms;
    bool waiting_for_traffic = false;
    nlohmann::json actions = nlohmann::json::array();   // [{actionId, actionType, status}] — от dispatch
    std::uint32_t attempts = 0;
};

struct MissionError {
    std::string code;                 // ORDER_REJECTED, ACTION_FAILED, NO_ROUTE, …
    std::string message;
};

struct TransitYieldContext {
    std::string waiting_mission;
    std::string base;
    std::uint32_t revision = 0;
    std::int64_t until_ms = 0;
    bool operator==(const TransitYieldContext&) const = default;
};

struct MissionVisit {
    std::string map;
    std::string node;
    std::int64_t completed_at;
    std::optional<TransitYieldContext> transit_yield{};
    std::string mission_id{};
    std::string registration{};
    std::string map_instance{};
    std::uint64_t map_version{};
};

enum class ServiceKind { ClearPath, Parking, Charging };
[[nodiscard]] const char* service_name(ServiceKind kind);

struct ServiceOrder {
    ServiceKind kind;
    std::string approach;
    std::string waiting_for;
    std::uint64_t map_version;
    bool operator==(const ServiceOrder&) const = default;
};

struct MissionWait {
    std::string reason;
    std::int64_t since{};
    std::int64_t reason_since{};
    std::string id{};
    bool operator==(const MissionWait&) const = default;
};

struct MissionTrace {
    std::string source{"UNKNOWN"};
    std::string external_order;
    std::string due_at;
    std::optional<std::int64_t> queued_at;
    std::uint64_t attempts{};
    std::string attempt_id;
    std::string registration;
    std::string map_instance;
    std::uint64_t map_version{};
    std::optional<MissionWait> wait;
    nlohmann::json assignment = nullptr;
    std::shared_ptr<const nlohmann::json> candidates;
    nlohmann::json command = nullptr;
    std::uint64_t revision{};
};

struct Mission {
    std::string id;
    std::string name;
    std::string map_id;
    uint32_t priority = 1;            // LOW 0, NORMAL 1, HIGH 2, CRITICAL 3
    std::string requested_robot_id;   // пусто — робота выбирает fms
    std::string robot_id;             // назначенный; пусто — ещё нет
    std::vector<MissionStep> steps;
    std::string yield_from;           // Физический узел старта служебного переезда.
    std::optional<TransitYieldContext> transit_yield; // Уступка для конкретной границы base.

    std::string state = "QUEUED";     // QUEUED | ASSIGNED | RUNNING | PAUSED | CANCELING | COMPLETED | FAILED | CANCELED
    std::optional<int> current_step;  // индекс в steps
    std::vector<StepState> step_states;   // по одному на шаг
    std::optional<MissionError> error;

    int64_t created_at_ms = 0;
    std::optional<int64_t> assigned_at_ms;
    std::optional<int64_t> started_at_ms;
    std::optional<int64_t> finished_at_ms;
    int64_t updated_at_ms = 0;

    std::vector<std::string> required_equipment;
    std::size_t confirmed_skips{}; // Меняется только при подтверждённом назначении конкурента.

    std::optional<ServiceOrder> service{};
    MissionTrace trace{};

    [[nodiscard]] std::int64_t queued_at() const { return trace.queued_at.value_or(created_at_ms); }

    bool finished() const { return state == "COMPLETED" || state == "FAILED" || state == "CANCELED"; }
};

// Событие истории миссии (c3): что с ней случилось между двумя версиями документа
struct MissionEvent {
    std::string type;        // Состояние, шаг, действие, решение, ожидание или исход команды.
    std::string robot_id;    // робот миссии; пусто — не назначена
    nlohmann::json details;  // STATE {state, reason?, error?}, STEP {stepIndex, state},
    // ACTION {stepIndex, actionId, actionType, status}
};

// before — прошлая версия; nullptr — миссия только что создана. why — почему сменилось состояние (может быть "").
// Порядок — как было на самом деле: началось — миссия, шаг, действия; закончилось — действия, шаг, миссия
std::vector<MissionEvent> mission_events(const Mission* before, const Mission& after, const std::string& why);

// Приоритет: число ↔ строка контракта. Неизвестная строка — nullopt
const char* priority_name(uint32_t priority);
std::optional<uint32_t> priority_from_name(const std::string& name);

// Проверка кодов из POST и документа Database использует одинаковые правила.
[[nodiscard]] bool valid_equipment(const std::vector<std::string>& codes);

// Тот же запрос оператора: name, карта, приоритет, робот, шаги. Для повтора POST с тем же id
bool same_request(const Mission& a, const Mission& b);

nlohmann::json execution_json(const Mission& mission);
nlohmann::json mission_json(const Mission& mission);   // документ контракта
Mission mission_from_json(const nlohmann::json& doc);   // обратно — при старте control из базы; бросает на кривом документе

#endif //FLEETMANAGERSYSTEM_MISSION_HPP
