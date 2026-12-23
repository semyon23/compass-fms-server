#pragma once

#include "traffic/FixedRouteGate.hpp"

#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <vector>

namespace traffic {

// Один текущий шаг. plan включает неизменную base и ещё не выданный хвост.
struct PassageRoute {
    const ProtectedRoute& base;
    const ProtectedRoute& plan;
    // Только подтверждённые планировщиком заявки следующего шага из opposing_requests.
    std::span<const std::uint32_t> next_edges{};
};

struct PassageContact {
    std::string peer;
    std::size_t at, peer_at; // Индексы в полных маршрутах. Повторный визит имеет свой индекс.
    bool held, peer_held;    // Резерв именно этого узла, без прогноза по времени.
    bool following, opposing; // Попутный и встречный проезд по следующему ребру.
    bool operator==(const PassageContact&) const = default;
};

struct SharedSection {
    std::size_t first, last; // Включительно. Один общий узел тоже образует участок.
    std::vector<PassageContact> contacts;
    bool operator==(const SharedSection&) const = default;
};

struct FutureOpposition {
    std::string peer;
    std::size_t edge; // Индекс ребра текущего плана, которому навстречу может выйти сосед.
    bool operator==(const FutureOpposition&) const = default;
};

// Один сосед может встретиться несколько раз. Сохраняем самое строгое основание.
enum class PassageClaim { Base, Horizon, NextStep };
using PassageNeighbors = std::map<std::string, PassageClaim>;

struct LinkedPassages {
    std::vector<SharedSection> sections; // Ближайший участок и следующий на этом же шаге.
    std::vector<FutureOpposition> future; // Следующий шаг соседа не занимает дорогу.
    std::size_t approach_edges = 0;      // Новые рёбра до входа. Это ещё не разрешение.
    // first — абсолютный индекс в плане. Встречи до него уже учтены.
    [[nodiscard]] PassageNeighbors neighbors_from(std::size_t first) const;
    bool operator==(const LinkedPassages&) const = default;
};

using PassageSnapshot = std::map<std::string, LinkedPassages>;

// nullopt означает несогласованные данные. Пустой список участков означает,
// что общих узлов нет. Габариты и возможность остановки проверяем отдельно.
[[nodiscard]] std::optional<PassageSnapshot> linked_passages(
    const Graph& graph, std::span<const PassageRoute> routes);

struct PassageGroup {
    std::set<std::string> members; // Только текущие шаги, включая одиночные маршруты.
    std::set<std::string> future;  // Встречные заявки извне. Они не соединяют группы.
    bool operator==(const PassageGroup&) const = default;
};

// Один вариант пути на снимок linked_passages. Состав группы не даёт разрешения ехать.
[[nodiscard]] std::vector<PassageGroup> passage_groups(const PassageSnapshot& snapshot);

} // namespace traffic
