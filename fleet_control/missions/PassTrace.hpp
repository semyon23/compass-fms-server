#pragma once

#include "missions/BaseManager.hpp"
#include <functional>
#include <set>
#include <string_view>

namespace traffic { struct StoppedPassage; struct PassageExit; }

namespace traffic::replay {

// Один поток control. Номер прохода связывает расчёт с последующими выдачами.
// Отдельный счётчик событий сохраняет порядок даже при одинаковом времени.
class PassTrace {
public:
    using Writer = std::function<void(const std::string&)>;
    void configure(const std::string& missions, Writer write);
    void begin() noexcept { ++pass_; event_ = 0; }
    std::uint64_t id() const noexcept { return pass_; }
    bool selected(const std::string& mission) const { return write_ && missions_.contains(mission); }
    void disable() noexcept { write_ = {}; }

    // apply может переместить grant и изменить резерв. До вызова сохраняем предложение.
    // Ошибки допуска и резервирования обрабатывает вызывающий код, как и без записи.
    auto attempt(const BaseGrant& grant, const BaseManager& bases, auto&& apply) {
        if (!selected(grant.request.mission_id())) return apply();
        const auto key = proposal(grant, bases);
        const auto accepted = apply();
        if (write_) outcome(key, bases, static_cast<bool>(accepted));
        return accepted;
    }

    void group(const std::string& mission, std::span<const StoppedPassage> members,
               const PassageExit& first, std::span<const std::size_t> order, bool retained) noexcept;
    void ranked(const std::string& mission, const ProtectedRoute& route, std::string_view after,
                std::size_t checked, std::size_t current) noexcept;
    void approach(const std::string& mission, std::string_view after,
                  std::span<const ProtectedRoute> held, bool clear) noexcept;

private:
    struct Key { std::string mission, robot; };
    Key proposal(const BaseGrant&, const BaseManager&) noexcept;
    void outcome(const Key&, const BaseManager&, bool accepted) noexcept;
    void emit(const std::string& mission, const char* event, auto fill) noexcept;

    std::set<std::string> missions_;
    Writer write_;
    std::uint64_t pass_ = 0, event_ = 0;
};

} // namespace traffic::replay
