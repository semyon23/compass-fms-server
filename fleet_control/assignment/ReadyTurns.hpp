#pragma once

#include "missions/Mission.hpp"

#include <string>
#include <unordered_map>

namespace assignment {

// После обычного обгона допустим один проверенный старт на месте.
// Next запрещает и этот пропуск. Приоритет самой миссии не меняется.
enum class Turn { Normal, Protected, Next };

class ReadyTurns {
public:
    Turn get(const Mission& job) const {
        const auto it = turns_.find(job.id);
        return it == turns_.end() ? Turn::Normal : it->second;
    }

    bool protected_job(const Mission& job) const { return turns_.contains(job.id); }

    void overtaken(const Mission& job) {
        // Повторная оценка не может понизить Next до Protected.
        turns_.try_emplace(job.id, Turn::Protected);
    }

    void keep_next(const Mission& job) {
        // После старта младшей на месте или попытки назначить саму старшую
        // больше не ждём пару. Обычным заявкам защиту не добавляем.
        if (auto it = turns_.find(job.id); it != turns_.end()) it->second = Turn::Next;
    }

    template<class Find>
    void refresh(Find&& find) {
        // ASSIGNED ещё допускает возврат в QUEUED с тем же ID.
        // Подтверждение может прийти через ответ, поток или восстановление.
        std::erase_if(turns_, [&](const auto& entry) {
            const auto* job = find(entry.first);
            return !job || (job->state != "QUEUED" && job->state != "ASSIGNED");
        });
    }

private:
    std::unordered_map<std::string, Turn> turns_;
};

} // namespace assignment
