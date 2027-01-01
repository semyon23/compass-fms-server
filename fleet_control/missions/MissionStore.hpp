#ifndef FLEETMANAGERSYSTEM_MISSIONSTORE_HPP
#define FLEETMANAGERSYSTEM_MISSIONSTORE_HPP

#pragma once

#include <boost/asio/awaitable.hpp>
#include <boost/asio/experimental/channel.hpp>
#include <boost/asio/io_context.hpp>
#include <boost/asio/steady_timer.hpp>
#include <chrono>
#include <functional>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "missions/MissionCatalog.hpp"
#include "maps/MapAccess.hpp"
#include "missions/MissionCreations.hpp"
#include "services/Services.hpp"

inline int64_t now_ms() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::system_clock::now().time_since_epoch()).count();
}

class MissionStore {
public:
    MissionStore(asio::io_context& io_context, Services& services);

    void start();   // загрузить незавершённые миссии из базы и начать писать изменения
    void stop();
    [[nodiscard]] const MissionCatalog& catalog() const { return catalog_; }
    struct MapIdentity {
        std::string instance;
        std::uint64_t version{};
    };
    std::string control_instance;
    std::function<MapIdentity(const std::string&)> map_identity;
    std::function<std::string(const std::string&)> registration;
    void identify_map(Mission& job) const;
    void record_trace(Mission& job);
    [[nodiscard]] bool bind(const MissionCatalog::Decisions& decisions);
    // Блокировка сохраняется на время RPC удаления или изменения позиции робота.
    [[nodiscard]] bool operator_available(const std::string& robot) const {
        return loaded_ && !stopped_ && !catalog_.busy_robots().contains(robot) && !robot_access_.editing(robot);
    }
    [[nodiscard]] std::optional<MapAccess::Lease> operator_access(const std::string& robot);
    std::function<bool(const std::string&)> map_writable;
    std::function<bool(const std::string&, const std::string&)> can_assign;
    void forget_visit(const std::string& id) { catalog_.forget_visit(id); }
    bool loaded() const { return loaded_; }
    bool creating(const std::string& id) const { return creations_.pending(id) || reconciling_.contains(id); }
    bool known(const std::string& id) const { return creating(id) || catalog_.latest(id); }

    // Успех возвращаем только после записи. При потере ответа отдельно проверяем наличие документа.
    // Об отсутствии сообщаем только после подтверждения Database.
    using MissingAfterReconciliation = std::function<void(const Mission&)>;
    struct Expected {
        std::string registration;
        std::string map_instance;
        std::string map_version;
    };
    asio::awaitable<grpc::Status> create(Mission mission, MissingAfterReconciliation missing = {},
                                        Expected expected = {});

    // Сначала последняя версия Control, включая ещё не подтверждённый итог, затем база. Нет нигде — OK и nullopt
    asio::awaitable<std::pair<grpc::Status, std::optional<Mission>>> get(std::string id);

    Mission* find(const std::string& id) { return catalog_.find(id); }   // только активные; nullptr — нет или уже завершена

    // Миссию поменяли (состояние, робот, шаги): updatedAt, события истории (c3), запись в базу через очередь.
    // После завершения ссылка mission недействительна. Итог доступен через get до подтверждения записи.
    nlohmann::json changed(Mission& mission, const std::string& why = "",
                           std::uint64_t dispatch_final_version = 0);

    std::vector<Mission*> active() { return catalog_.active(); }   // все незавершённые: для сверки с dispatch
    // Изменился каталог конкретной карты.
    std::function<void(const std::string&)> on_assignment_change;

private:
    MapAccess robot_access_;
    asio::awaitable<void> load();
    asio::awaitable<void> write_loop();
    asio::awaitable<grpc::Status> save_new(const Mission& mission, const Expected& expected);
    asio::awaitable<bool> write(const MissionCatalog::Write& change);
    asio::awaitable<void> reconcile_creation(Mission mission, MissingAfterReconciliation missing);

    using Signal = asio::experimental::channel<void(boost::system::error_code)>;

    asio::io_context& io_context_;
    Services& services_;
    MissionCatalog catalog_;
    MissionCreations creations_;
    std::set<std::string> reconciling_;
    std::set<std::string> verify_before_retry_;
    Signal wakeup_;
    asio::steady_timer retry_timer_;    // пауза, если база недоступна
    bool loaded_ = false;
    bool stopped_ = false;
};

#endif //FLEETMANAGERSYSTEM_MISSIONSTORE_HPP
