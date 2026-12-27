#pragma once

#include "traffic/ForkReview.hpp"
#include "traffic/TrafficSnapshot.hpp"

#include <array>
#include <span>

namespace traffic {

// Рабочие резервы одного прохода. Исходный снимок остаётся доступным для проверки выезда.
class PassReservations {
public:
    // Прежний бюджет одного прохода. Он ограничивает число выдач, а не размер парка.
    static constexpr std::size_t limit = 16;

    struct Change {
        const ProtectedRoute& before;
        const ProtectedRoute& after;
    };

    explicit PassReservations(const TrafficSnapshot& start);
    PassReservations(TrafficSnapshot&&) = delete;
    PassReservations(const PassReservations&) = delete;
    PassReservations& operator=(const PassReservations&) = delete;

    std::span<const TrafficOccupant> occupants() const { return start_.occupants(); }
    const std::vector<ProtectedRoute>& held() const { return held_; }
    const ProtectedRoute& base(const std::string& robot) const;

    std::size_t count() const { return count_; }
    bool full() const { return count_ == limit; }
    std::span<const ForkReview::Growth> changes_since(std::size_t checked) const;

    bool can_record(const ProtectedRoute& held) const;
    // Копию готовим до установки команды. В проход переносим только принятый путь.
    Change record(ProtectedRoute reserved, std::uint32_t confirmed_revision);

private:
    const TrafficSnapshot& start_;
    // Размер и порядок постоянны. Проверки развилок хранят адреса элементов до конца прохода.
    std::vector<ProtectedRoute> held_;
    std::array<ForkReview::Growth, limit> changes_{};
    std::size_t count_ = 0;
};

} // namespace traffic
