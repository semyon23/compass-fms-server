#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace traffic {

// Снимок потребностей в проезде. Строки принадлежат планам текущего прохода.
class TrafficPassages {
public:
    enum class Part { UnreleasedTail, Retained };

    struct Direction {
        std::string_view from;
        std::string_view to;
        bool operator==(const Direction&) const = default;
    };

    struct StepProgress {
        std::size_t step;
        std::size_t reached;
        std::size_t released;
        bool use_tail_directions;
    };

    void add_active_step(std::string_view map, std::string_view robot,
                         std::span<const std::vector<std::string>> routes, StepProgress progress) {
        if (progress.step >= routes.size()) return;

        // Места ожидания проверяем по маршруту уже начатого шага.
        // Следующий шаг получит свои заявки, когда станет текущим.
        const auto& nodes = routes[progress.step];
        for (auto index = progress.reached; index < nodes.size(); ++index) {
            const auto part = index < progress.released ? Part::Retained : Part::UnreleasedTail;
            Direction direction{};
            if (part == Part::UnreleasedTail && progress.use_tail_directions &&
                index > 0 && index + 1 < nodes.size()) {
                direction = {nodes[index - 1], nodes[index + 1]};
            }
            add(map, nodes[index], robot, part, direction);
        }
    }

    void add(std::string_view map, std::string_view node, std::string_view robot, Part part,
             Direction direction = {}) {
        auto& claims = claims_[{map, node}];
        // Для большой очереди достаточно знать, что ВСЕ заявки относятся
        // к одному попутному невыданному проезду. Любое отличие снимает признак.
        if (claims.owners.front().robot.empty()) claims.common_tail = direction;
        if (part != Part::UnreleasedTail || direction != claims.common_tail) claims.common_tail = {};
        // Даже после заполнения списка владельцев учитываем резерв,
        // конечную точку, разворот и неизвестное направление.
        if (part == Part::Retained || direction.from.empty() || direction.to.empty() ||
            direction.from == direction.to) claims.transit_only = false;
        // Учитываем всю очередь до ограничения списка владельцев.
        // За перекрёстком попутные роботы могут свернуть в разные стороны.
        if (part == Part::Retained) {
            if (!claims.held_by.empty() && claims.held_by != robot) claims.mixed_entry = true;
            claims.held_by = robot;
        } else {
            if (direction.from.empty() || direction.to.empty() || direction.from == direction.to ||
                (!claims.entry.empty() && claims.entry != direction.from)) claims.mixed_entry = true;
            // Сравниваем выезд для всех заявок horizon, включая длинную очередь.
            if (claims.entry.empty()) claims.exit = direction.to;
            else if (claims.exit != direction.to) claims.exit = {};
            claims.entry = direction.from;
        }
        if (claims.has_third_robot) return;

        for (auto& owner : claims.owners) {
            if (owner.robot.empty()) {
                owner = {robot, part == Part::Retained, direction};
                return;
            }
            if (owner.robot == robot) {
                owner.retained |= part == Part::Retained;
                // Повторный заезд с другой стороны делает узел спорным.
                if (owner.direction != direction) owner.direction = {};
                return;
            }
        }
        claims.has_third_robot = true;
    }

    bool can_wait(std::string_view map, std::string_view node, std::string_view robot,
                  std::string_view replaced_tail_of = {}) const {
        const auto found = claims_.find({map, node});
        if (found == claims_.end()) return true;

        const auto& claims = found->second;
        if (claims.has_third_robot) return false;
        return std::ranges::all_of(claims.owners, [&](const auto& owner) {
            return owner.robot.empty() || owner.robot == robot ||
                (owner.robot == replaced_tail_of && !owner.retained);
        });
    }

    // Все заявки относятся к проезду по horizon. Это не разрешение на въезд.
    bool transit_only(std::string_view map, std::string_view node) const {
        const auto it = claims_.find({map, node});
        return it != claims_.end() && it->second.transit_only;
    }

    bool can_wait_following(std::string_view map, std::string_view node, std::string_view robot,
                            Direction direction) const {
        const auto found = claims_.find({map, node});
        if (found == claims_.end()) return true;
        const auto& claims = found->second;
        if (direction.from.empty() || direction.to.empty()) return false;
        if (claims.has_third_robot) return claims.common_tail == direction;
        // Совпадать должны въезд и выезд. На самом слиянии ждут перед общей дорогой.
        return std::ranges::all_of(claims.owners, [&](const auto& owner) {
            return owner.robot.empty() || owner.robot == robot ||
                (!owner.retained && owner.direction == direction);
        });
    }

    // Только для проезда. На подходе ждём резерв лидера, дальше — только horizon.
    bool only_followers(std::string_view map, std::string_view node, std::string_view from,
                        std::string_view expected_holder, std::string_view to = {}) const {
        const auto it = claims_.find({map, node});
        if (it == claims_.end() || from.empty()) return false;
        const auto& c = it->second;
        return !c.mixed_entry && c.held_by == expected_holder && c.entry == from &&
            (to.empty() || c.exit == to);
    }

    // P уже в base лидера. На P и X проверяем всю очередь, включая
    // заявки за пределами owners. За X попутные роботы могут разойтись.
    bool followers_to_fork(std::string_view map, std::string_view robot,
                           std::string_view from, std::string_view p, std::string_view x) const {
        return !robot.empty() && from != x && from != p && p != x &&
            only_followers(map, p, from, robot) && only_followers(map, x, p, {});
    }

    // Для раннего проезда нужно знать каждого претендента на узел.
    // Если список переполнен, обычная очередь сохраняет право выбора.
    std::optional<std::array<std::string_view, 2>> other_owners(
        std::string_view map, std::string_view node, std::string_view robot) const {
        std::array<std::string_view, 2> owners{};
        const auto found = claims_.find({map, node});
        if (found == claims_.end()) return owners;
        if (found->second.has_third_robot) return std::nullopt;
        for (std::size_t i = 0; i < owners.size(); ++i)
            if (found->second.owners[i].robot != robot) owners[i] = found->second.owners[i].robot;
        return owners;
    }

private:
    struct Owner {
        std::string_view robot;
        bool retained = false;
        Direction direction;
    };

    struct Claims {
        // Проверка может исключить самого робота и один заменяемый хвост.
        // При трёх владельцах всегда останется чужая заявка на этот узел.
        std::array<Owner, 2> owners{};
        Direction common_tail{};
        std::string_view held_by, entry, exit;
        bool mixed_entry = false;
        bool has_third_robot = false;
        bool transit_only = true;
    };

    using Key = std::pair<std::string_view, std::string_view>;
    std::map<Key, Claims> claims_;
};

} // namespace traffic
