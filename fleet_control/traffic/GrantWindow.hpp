#pragma once

#include "traffic/TrafficForecast.hpp"

#include <bitset>
#include <functional>
#include <utility>

namespace traffic {

struct IntersectionApproach {
    std::span<const std::uint32_t> nodes; // От конца уже выданного base.
    std::span<const std::uint32_t> edges;
    Time to_boundary;                   // Оставшееся время по выданному base.
};

struct IntersectionOrder {
    std::size_t junction_index;  // В маршруте, который уступает.
    std::size_t last_shared_index; // Последний общий узел в том же маршруте.
    std::size_t stop_index;      // В маршруте, который может проехать первым.
    Time arrival;
    Time clearance;
};

struct IntersectionDependency {
    Time arrival; // Когда ожидающий робот достиг бы своей точки при свободном пути.
    Time release; // Когда первый робот освобождает эту точку в штатном порядке.
};

struct IntersectionWait {
    Time keep_order;
    Time give_way;
};

// Одна версия карты. Подбирает размер уже проверенной выдачи.
// Прогноз помогает выбрать момент продления и не снимает занятость ресурсов.
class GrantWindow {
public:
    static constexpr Time renew_before = 5'000;
    static constexpr std::size_t intersection_lookahead = 12;

    // Бит i отмечает ребро path[i] → path[i+1] общего участка.
    // Дополнительный бит проверяет выезд с последней допустимой остановки.
    using PassageEdges = std::bitset<intersection_lookahead + 1>;

    GrantWindow(const Graph& graph, double default_speed);

    // У узла два различных выезда и оба имеют встречное ребро.
    // Такое место считается частью двустороннего коридора без бокового выезда.
    bool inside_corridor(std::uint32_t node) const;

    // У тупиковой точки один и тот же сосед для въезда и выезда.
    std::optional<std::uint32_t> single_access(std::uint32_t node) const;

    // Индекс последней точки перед первым перекрёстком впереди.
    // Если перекрёстка нет или старт уже у въезда, отдельного подъезда нет.
    std::optional<std::size_t> approach_end(std::span<const std::uint32_t> path) const;

    bool is_junction(std::uint32_t node) const { return junctions_.at(node); }

    // P → X → Y. В X нет поперечной дороги. Все боковые ветви —
    // свободные тупики с единственным въездом и выездом через X.
    bool access_before_junction(std::uint32_t from, std::uint32_t stop, std::uint32_t crossing,
        const std::function<bool(std::uint32_t)>& vacant) const;
    // Из тупика можно занять X вслед за лидером только при свободных боковых выездах.
    bool exit_from_spur(std::uint32_t from, std::uint32_t stop, std::uint32_t crossing,
        const std::function<bool(std::uint32_t)>& vacant) const;
    bool at_entry(std::uint32_t node, std::uint32_t crossing) const;

    // issued начинается в последнем подтверждённом узле, path — в конце base.
    // clear — число свободных новых рёбер. nullopt оставляет обычное продление.
    std::optional<std::size_t> junction_end(std::span<const std::uint32_t> issued,
        std::span<const std::uint32_t> path, std::size_t clear, bool ends_step,
        const std::function<bool(std::size_t)>& safe_stop, const PassageEdges& shared = {}) const;

    // Вызов после подтверждения движения от предыдущего перекрёстка. Проверяем
    // каждый индекс нового участка, включая подход и выход. Ноль оставляет base прежней.
    // Одно ребро — отдельный подъезд к месту ожидания перед встречным участком.
    std::size_t rolling_junction_end(std::span<const std::uint32_t> issued,
        std::span<const std::uint32_t> path, std::size_t clear,
        const std::function<bool(std::size_t)>& safe_stop,
        const std::function<bool(std::size_t)>& uncontested,
        const std::function<bool(std::size_t)>& opposing_edge = {},
        const std::function<bool(std::size_t)>& only_followers = {}) const;

    // Первая пригодная остановка за ближайшим общим участком.
    // Результат — число рёбер от начала path, 0 оставляет прежнюю base.
    std::size_t shared_exit(std::span<const std::uint32_t> path, std::size_t clear,
        const PassageEdges& shared, const std::function<bool(std::size_t)>& safe_exit) const;

    struct Passage {
        std::size_t end;
        PassageEdges edges;
    };
    // Для робота, подтвердившего остановку перед въездом. shared_node(i) означает,
    // что другой текущий horizon использует те же въезд и выезд в узле i.
    std::optional<Passage> following_passage(std::span<const std::uint32_t> path,
        std::size_t clear, const std::function<bool(std::size_t)>& shared_node,
        const std::function<bool(std::size_t)>& opposing_edge,
        const std::function<bool(std::size_t)>& safe_exit) const;

    // Если между перекрёстками нельзя ждать, ищем первый безопасный выезд.
    // Вызываем только после остановки на границе base и проверки очереди.
    std::optional<Passage> through_passage(std::span<const std::uint32_t> path,
        std::size_t clear, const std::function<bool(std::size_t)>& opposing_edge,
        const std::function<bool(std::size_t)>& safe_exit) const;

    // Уступающий может приблизиться до первого перекрёстка и до общего пути.
    // before_conflict — число разрешённых рёбер до конфликта.
    std::size_t stage_before_group(std::span<const std::uint32_t> issued,
        std::span<const std::uint32_t> path, std::size_t clear, std::size_t before_conflict,
        const std::function<bool(std::size_t)>& can_hold) const;

    // end уже ограничен свободным участком. Ноль оставляет робота на старте.
    static std::size_t last_usable_stop(std::size_t end, const std::function<bool(std::size_t)>& can_stop);

    Time remaining_time(std::span<const std::uint32_t> edges,
                        const ForecastProgress& progress) const;
    std::optional<Time> confirmed_approach_time(std::span<const std::uint32_t> edges,
                                               const ForecastProgress& progress, Time now) const;

    // Рёбра от последнего узла в подтверждённом State движущегося робота.
    // Без запроса достаточно последнего ребра или короткого остатка в пределах renew_before.
    std::optional<Time> state_renewal_time(std::span<const std::uint32_t> edges,
                                           bool base_requested) const;

    bool clears_before_arrival(std::span<const std::uint32_t> edges, Time peer_arrival) const;

    struct PeerApproach {
        std::uint32_t base_end;
        Time to_base_end;
    };

    // Проверяем самый ранний приезд по любому направленному пути после
    // текущей base каждого соседа. Резервы по этому прогнозу не освобождаем.
    bool clears_before_peers(std::span<const std::uint32_t> path,
        std::span<const std::uint32_t> edges, std::span<const PeerApproach> peers) const;

    // На конце проезда учитываем встречную заявку и на следующем ребре за границей выдачи.
    template<class Shared>
    static bool opposing_stop_allowed(std::size_t index, std::size_t edges, bool clears_first, Shared shared) {
        return (index == 0 || clears_first || !shared(index - 1)) && (index >= edges || !shared(index));
    }

    // Сравниваем один перекрёсток или непрерывный участок, который роботы
    // проходят навстречу. can_clear проверяет допуск до узла за всем участком.
    // Для попутного слияния ближний освобождает первый общий перекрёсток.
    std::optional<IntersectionOrder> intersection_order(
        const IntersectionApproach& first, const IntersectionApproach& other,
        const std::function<bool(std::size_t)>& can_clear,
        bool following_merge = false) const;

    // Сумма ожиданий, которые меняются при выборе порядка. Узлы wait_at
    // и junction_index относятся к одному и тому же предлагаемому маршруту.
    IntersectionWait intersection_wait(const IntersectionApproach& first, const IntersectionOrder& order,
                                       std::size_t wait_at, Time other_to_boundary,
                                       std::span<const IntersectionDependency> dependents) const;

    // nodes начинается в последней выданной точке, далее идёт свободный участок.
    // Возвращает число новых рёбер, включая проезд до выбранной точки ожидания.
    // can_stop получает индекс в nodes и проверяет также конец свободного участка.
    // Ноль означает, что весь прежний base остаётся в силе.
    std::size_t limit(std::span<const std::uint32_t> nodes,
                      std::span<const std::uint32_t> edges,
                      Time already_issued,
                      const std::function<bool(std::uint32_t)>& can_wait,
                      const std::function<bool(std::size_t)>& can_stop = {}) const;

private:
    static constexpr Time target = 15'000;
    std::vector<Time> durations_;
    std::vector<std::vector<std::uint32_t>> outgoing_;
    std::vector<std::vector<std::pair<std::uint32_t, Time>>> incoming_time_;
    std::vector<bool> corridor_nodes_;
    std::vector<bool> single_access_nodes_;
    std::vector<bool> junctions_;
};

} // namespace traffic
