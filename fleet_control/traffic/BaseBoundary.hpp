#pragma once

#include "traffic/GrantWindow.hpp"
#include <functional>
#include <optional>
#include <span>

namespace traffic {

// Индексы отсчитываем от последнего узла действующей base.
// Оцениваем остановку по всему маршруту, включая ребро за свободным участком.
using BoundaryTest = std::function<bool(std::size_t)>;

struct BoundaryOrder {
    struct Limit {
        bool first;
        std::size_t edges;
        GrantWindow::PassageEdges shared;
    };
    std::optional<Limit> group;
    bool at_entry = false;
    bool clears_future = false;

    // Для объезда физическая граница исходного пути неприменима.
    std::size_t checked_edges(std::size_t issued_nodes, std::size_t proposed_edges,
                              std::size_t free_nodes, bool detour) const;
    bool protected_exit() const;
    bool allows(std::size_t index, std::size_t total, std::size_t clear,
                const BoundaryTest& opposing) const;
};

struct BoundaryRequest {
    std::span<const std::uint32_t> issued; // От последнего State до конца base.
    IntersectionApproach path;             // От конца base до цели, время в мс.
    std::size_t clear;                      // Проверенные свободные рёбра.
    BoundaryOrder order;
    bool detour = false;
    bool first_approach = false;
    bool allow_following_approach = false;
    bool waiting_for_release = false;
    bool at_boundary = false;
    bool allow_through = false;

    bool following_allowed() const {
        return !detour && (!first_approach || allow_following_approach);
    }
};

// Запрашиваем только факты, нужные конкретной ветви. Проверки не резервируют путь.
struct BoundaryChecks {
    std::function<bool(std::uint32_t)> can_wait; // Получает узел карты.
    BoundaryTest parking;                        // Остальные проверки получают индекс пути.
    BoundaryTest opposing;
    BoundaryTest following;
    std::function<bool()> ready;
    BoundaryTest only_followers;
    BoundaryTest shared_node;
    std::function<bool()> rolling_goal;
    std::function<std::optional<GrantWindow::Passage>(const BoundaryTest&)> early_exit;
};

struct BaseBoundary {
    enum class Kind { Wait, Ordinary, GroupExit, Rolling, RollingGoal, Staged, Following, Early, Through };
    Kind kind = Kind::Wait;
    std::size_t edges = 0; // Ноль сохраняет уже выданную base.
    GrantWindow::PassageEdges shared{};
    std::size_t before_conflict = 0;
    std::optional<std::size_t> first_denied_stop{};
    bool rolling_checked = false;

    bool rolling() const { return kind == Kind::Rolling || kind == Kind::RollingGoal; }
};

// Выбирает границу одного предложения. Окончательный допуск выполняется перед резервом.
[[nodiscard]] BaseBoundary choose_boundary(const GrantWindow&, const BoundaryRequest&, const BoundaryChecks&);

} // namespace traffic
