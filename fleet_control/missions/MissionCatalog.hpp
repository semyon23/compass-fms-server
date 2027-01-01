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

    [[nodiscard]] bool accept(Mission mission);
    [[nodiscard]] Mission* find(const std::string& id);
    [[nodiscard]] const Mission* latest(const std::string& id) const;
    [[nodiscard]] std::vector<Mission*> queue();
    [[nodiscard]] std::vector<Mission*> active();
    [[nodiscard]] std::set<std::string> busy_robots() const;
    void remember_visit(const Mission& mission);
    [[nodiscard]] const MissionVisit* last_visit(const std::string& robot) const;

    // Завершённая миссия сразу покидает очередь, но видна в latest до подтверждения записи.
    void publish(Mission& mission, std::int64_t now, const std::string& why, std::uint64_t final_version);
    [[nodiscard]] bool has_writes() const { return !pending_.empty() || !writing_.empty(); }
    [[nodiscard]] const std::map<std::string, Write>& begin_batch();
    void acknowledge(const std::string& id);

private:
    struct Entry {
        Mission current;
        Mission published;
    };
    std::map<std::string, Entry> active_;
    std::map<std::string, MissionVisit> visits_;
    std::map<std::string, Write> pending_;
    std::map<std::string, Write> writing_;
};
