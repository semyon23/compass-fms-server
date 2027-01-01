#pragma once

#include "missions/Mission.hpp"

#include <map>
#include <set>

// Все обращения происходят в одном цикле Control. Снимки для записи не содержат ссылок на очередь.
class MissionCatalog {
public:
    struct Change {
        std::int64_t at;
        std::vector<MissionEvent> events;
    };
    struct Write {
        Mission mission;
        std::uint64_t dispatch_final_version{};
        std::vector<Change> history;
    };

    struct Assignment {
        std::string mission;
        std::int64_t queued_at;
        std::string robot;
        std::string registration{};
        std::uint64_t map_version{};
        std::string map_instance{};
    };
    struct Skip {
        std::string mission;
        std::int64_t queued_at;
        std::size_t count;
    };
    struct Decisions {
        std::string map;
        std::uint64_t revision;
        std::int64_t at;
        std::vector<Assignment> assignments;
        std::vector<Skip> skips;
    };

    [[nodiscard]] std::uint64_t revision(const std::string& map) const;
    [[nodiscard]] std::vector<const Mission*> queued_on(const std::string& map) const;
    [[nodiscard]] std::vector<const Mission*> services_on(const std::string& map) const;
    [[nodiscard]] bool bind(const Decisions& decisions);
    [[nodiscard]] bool accept(Mission mission);
    [[nodiscard]] Mission* find(const std::string& id);
    [[nodiscard]] const Mission* latest(const std::string& id) const;
    [[nodiscard]] std::vector<Mission*> queue();
    [[nodiscard]] std::vector<Mission*> active();
    [[nodiscard]] std::vector<const Mission*> active_on(const std::string& map) const;
    [[nodiscard]] std::set<std::string> busy_robots() const;
    // Сохраняем документ выгрузки только пока на него ссылается активная миссия.
    [[nodiscard]] const Mission* drop_source(const std::string& id) const;
    bool remember_drop(const Mission& source);
    void remember_visit(const Mission& mission);
    void forget_visit(const std::string& id) { visits_.erase(id); last_services_.erase(id); }
    [[nodiscard]] const Mission* last_service(const std::string& robot, const std::string& mission) const;
    [[nodiscard]] const MissionVisit* last_visit(const std::string& robot) const;

    // Завершённая миссия сразу покидает очередь, но видна в latest до подтверждения записи.
    void publish(Mission& mission, std::int64_t now, const std::string& why, std::uint64_t final_version);
    // Persist observations without invalidating the planner snapshot that produced them.
    void record_trace(Mission& mission, std::int64_t now);
    [[nodiscard]] bool has_writes() const { return !pending_.empty() || !writing_.empty(); }
    [[nodiscard]] const std::map<std::string, Write>& begin_batch();
    void acknowledge(const std::string& id);

private:
    void stage_write(Mission& mission, const Mission& previous, std::int64_t now, const std::string& why,
                     std::uint64_t final_version);
    struct Entry {
        Mission current;
        Mission published;
    };
    std::map<std::string, std::uint64_t> revisions_;
    std::map<std::string, Entry> active_;
    std::map<std::string, MissionVisit> visits_;
    std::map<std::string, Mission> last_services_;
    std::map<std::string, Mission> drops_;
    [[nodiscard]] bool needs_drop(const std::string& id) const;
    std::map<std::string, Write> pending_;
    std::map<std::string, Write> writing_;
};
