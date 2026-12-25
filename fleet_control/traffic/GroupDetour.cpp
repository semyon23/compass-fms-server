#include "traffic/GroupDetour.hpp"
#include "traffic/GroupPassage.hpp"
#include <set>

namespace traffic {
namespace {
using Path = std::span<const std::uint32_t>;
constexpr auto horizon = GrantWindow::intersection_lookahead;
constexpr Time margin = DetourTiming::limits.release_margin;

// Стоимость очереди и первый выезд должны использовать один порядок.
bool ahead(const ReadyPassage& a, const ReadyPassage& b) {
    return a.rank != b.rank ? a.rank > b.rank : a.path.key < b.path.key;
}

// Конец встречного участка в каждом из двух путей. Совпадения узла мало.
std::pair<std::size_t, std::size_t> overlap(Path a, Path b, GrantWindow::PassageEdges* touched = nullptr,
                                            GrantWindow::PassageEdges* reverse = nullptr) {
    std::size_t i_end = 0, j_end = 0;
    for (std::size_t i = 1; i < a.size(); ++i)
        for (std::size_t j = 1; j < b.size(); ++j)
            if (a[i - 1] == b[j] && a[i] == b[j - 1]) {
                if (touched) touched->set(i - 1).set(i);
                if (reverse) reverse->set(j - 1);
                i_end = i;
                j_end = std::max(j_end, j);
            }
    return {i_end, j_end};
}

std::size_t opposing_exit(const GrantWindow& window, Path direct, Path nodes,
                          GrantWindow::PassageEdges& reverse) {
    const auto last = overlap(direct, nodes, nullptr, &reverse).second;
    return window.shared_exit(nodes, nodes.size() - 1, reverse, [&](auto i) {
        return i > last && !std::ranges::contains(direct, nodes[i]);
    });
}
} // namespace

std::optional<OpposingQueue> opposing_clearance(const GrantWindow& window, const ProtectedRoute& self,
                                                std::span<const ReadyPassage> peers) {
    const auto ahead = [&](const ProtectedRoute& p) -> Path {
        if (p.map != self.map || p.version != self.version || p.nodes.size() != p.edges.size() + 1 ||
            p.reached >= p.edges.size()) return {};
        return Path(p.nodes).subspan(p.reached, 1 + std::min(horizon, p.edges.size() - p.reached));
    };
    const auto direct = ahead(self);
    if (direct.empty()) return {};
    OpposingQueue queue{.boundary = self.reached};
    for (const auto& peer : peers) {
        const auto& p = peer.path;
        const auto nodes = ahead(p);
        if (nodes.empty() || p.robot == self.robot) return {};
        GrantWindow::PassageEdges reverse;
        const auto exit = opposing_exit(window, direct, nodes, reverse);
        // Если сами перекроем выезд, ждать на этом месте нельзя.
        if (!exit || std::ranges::contains(nodes.first(exit + 1), direct.front())) return {};
        // Считаем проезды последовательно, лишь до выхода за общий участок.
        const auto edges = Path(p.edges).subspan(p.reached, exit);
        const auto drive = window.remaining_time(edges, {0, 1.0});
        if (drive >= GroupTurn::max_wait - queue.delay - margin) return {};
        if (!queue.members.emplace(p.robot, OpposingQueue::Passage{
                p.key, p.reached, {edges.begin(), edges.end()}}).second) return {};
        queue.delay += drive + margin;
    }
    return queue;
}

const OpposingQueue::Passage* queued_passage(const OpposingQueue& queue, const ProtectedRoute& owner) {
    // Проверяем всю согласованную часть до выхода, даже если State уже
    // подтвердил несколько промежуточных узлов. Хвост после выхода не важен.
    const auto member = queue.members.find(owner.robot);
    if (member == queue.members.end()) return nullptr;
    const auto& path = member->second;
    if (path.key != owner.key || owner.reached < path.reached || path.reached > owner.edges.size() ||
        path.edges.size() > owner.edges.size() - path.reached ||
        !std::ranges::equal(Path(owner.edges).subspan(path.reached, path.edges.size()), path.edges)) return nullptr;
    return owner.reached < path.reached + path.edges.size() ? &path : nullptr;
}

OpposingQueue issued_exits(const OpposingQueue& agreed, const ProtectedRoute& self,
    std::span<const ProtectedRoute> held, const GrantWindow& window, std::string_view owner) {
    OpposingQueue issued{.boundary = self.reached};
    if (agreed.boundary != self.reached || agreed.members.empty()) return issued;
    for (const auto& base : held) {
        if (base.robot == owner || base.robot == self.robot ||
            base.map != self.map || base.version != self.version) continue;
        // Сверяем попытку и все рёбра до выхода. Когда reached дошёл
        // до конца согласованного участка, этот проезд больше не нужен.
        const auto* path = queued_passage(agreed, base);
        if (!path) continue;
        if (!issued.members.emplace(base.robot, *path).second) continue;
        issued.delay += window.remaining_time(path->edges, {0, 1.0}) + margin;
    }
    return issued;
}

bool include_exits(OpposingQueue& queue, const OpposingQueue& issued) {
    if (queue.boundary != issued.boundary || std::ranges::any_of(issued.members,
            [&](const auto& member) { return queue.members.contains(member.first); })) return false;
    queue.members.insert(issued.members.begin(), issued.members.end());
    queue.delay += issued.delay;
    return true;
}

std::optional<DetourWait> follow_queued_exit(
    const DetourWait& wait, const ProtectedRoute& self, const ProtectedRoute& owner,
    const DetourObservation& state, const DetourTiming& timing) {
    if (!wait.confirmed_exit || !wait.queue || !timing.opposing_queue || timing.tick >= wait.until ||
        wait.route_key != self.key || wait.queue->boundary != self.reached ||
        owner.map != self.map || owner.version != self.version) return {};
    const auto* path = queued_passage(*wait.queue, owner);
    if (!path || state.confirmed_exit_edges < path->reached + path->edges.size() - owner.reached) return {};

    // Тот, кто получил base, исчезает из готовых заявок. Сравниваем
    // оставшихся и проверяем, что здесь по-прежнему разрешено ждать.
    const bool same = wait.blocker == owner.robot;
    if (same && (wait.blocker_key != owner.key || owner.reached < wait.blocker_reached)) return {};
    auto ready = timing.opposing_queue();
    if (!ready || ready->boundary != self.reached || !ready->members.emplace(owner.robot, *path).second) return {};
    auto next = wait;
    // У встречного уже есть своя base. Дальше проверяем её подтверждение.
    next.parallel_exit = false;
    if (!same) next.queue->members.erase(wait.blocker);
    if (ready->members != next.queue->members) return {};
    next.queue->delay = ready->delay + timing.planner.grant_window.remaining_time(path->edges, {0, 1.0}) + margin;
    next.blocker = owner.robot;
    next.blocker_key = owner.key;
    next.blocker_reached = owner.reached;
    next.review.reset();
    next.blocker_order = state.moving_order;

    // Окно предыдущего робота не относится к следующему. После подтверждения
    // base даём одну короткую проверку старта внутри исходного срока.
    const auto review_end = std::min(wait.until, timing.tick +
        std::chrono::milliseconds(DetourTiming::max_state_review));
    if (state.moving_order) {
        if (state.moving_order->map_version != self.version ||
            (same && wait.blocker_order && wait.blocker_order != state.moving_order)) return {};
    } else if (state.departure_state_ms) {
        if (same) {
            if (wait.blocker_order || !wait.review || timing.tick >= wait.review->until) return {};
            next.review = wait.review;
        } else {
            next.review = DetourStateReview{*state.departure_state_ms, review_end};
        }
    } else if (same && state.arrival && wait.blocker_order == state.arrival->order &&
               owner.reached + 1 == owner.edges.size() && !(wait.review && wait.review->awaiting_arrival)) {
        next.blocker_order = wait.blocker_order;
        next.review = DetourStateReview{state.arrival->state_at_ms, review_end, true, true};
    } else {
        return {};
    }
    return next;
}

void GroupTurn::Cost::add(Time drive, Time delay) {
    finish = std::max(finish, drive + std::min(delay, kForever - drive));
    wait += std::min(delay, kForever - wait);
}

bool GroupTurn::Cost::beats(Cost other) const {
    // При близких финишах сравниваем суммарный простой.
    return other.finish - finish > passage_tie ||
        (finish - other.finish <= passage_tie && other.wait - wait > passage_tie);
}

std::optional<ExitOrders> compare_exit_orders(const Graph& graph, const GrantWindow& window,
    const ProtectedRoute& self, const OpposingQueue& queue, Time release, Time detour) {
    if (queue.members.empty() || queue.delay <= 0 || release < 0 || queue.boundary != self.reached ||
        self.reached >= self.edges.size() || self.nodes.size() != self.edges.size() + 1) return {};
    const auto edges = Path(self.edges).subspan(self.reached);
    const auto nodes = Path(self.nodes).subspan(self.reached);
    const auto drive = window.remaining_time(edges, {0, 1.0});
    if (detour == kForever || detour <= drive) return {};

    // До какого узла нужно доехать по прямой, чтобы пропустить всю очередь.
    // Два выезда на одну и ту же остановку независимыми считать нельзя.
    std::set<std::uint32_t> occupied, stops;
    for (const auto& [robot, p] : queue.members) {
        if (p.edges.empty()) return {};
        for (auto e : p.edges) {
            const auto& edge = graph.edges.at(e);
            occupied.insert(edge.from);
            if (stops.contains(edge.from)) return {};
        }
        const auto stop = graph.edges.at(p.edges.back()).to;
        if (occupied.contains(stop) || !stops.insert(stop).second ||
            std::ranges::contains(nodes, stop)) return {};
    }
    std::size_t end = 0;
    for (std::size_t i = 0; i < nodes.size(); ++i)
        if (occupied.contains(nodes[i])) end = i + 1;
    if (!end || end >= nodes.size()) return {};
    const auto through = window.remaining_time(edges.first(end), {0, 1.0});
    if (through >= kForever - release - margin) return {};

    ExitOrders costs;
    // 1. Мы ждём лидера. Встречные ждут, пока мы освободим последний общий узел.
    costs.direct_first.add(drive, release);
    // Время выхода всей очереди одно. Задержку перед входом получает
    // каждый встречный. Ожидание внутри очереди одинаково во всех вариантах.
    for (std::size_t i = 0; i < queue.members.size(); ++i)
        costs.direct_first.add(queue.delay, release + through + margin);
    // 2. Очередь может выехать сейчас. Между собой встречные по-прежнему
    // едут последовательно. Только движение лидера перекрывается с их выездом.
    costs.queue_first.add(drive, std::max(release, queue.delay));
    costs.queue_first.add(queue.delay, 0);
    // 3. Сравниваем с лучшим случаем для объезда, без задержки на его пути.
    costs.detour.add(detour, 0);
    costs.detour.add(queue.delay, 0);
    return costs;
}

bool DepartureOrder::Entry::same_path(const ProtectedRoute& route) const {
    return robot == route.robot && key == route.key && route.nodes.size() == route.edges.size() + 1 &&
        anchor <= route.reached && route.reached <= route.edges.size() &&
        !edges.empty() && edges.size() <= route.edges.size() - anchor &&
        std::ranges::equal(edges, Path(route.edges).subspan(anchor, edges.size()));
}

bool DepartureOrder::Entry::matches(const ProtectedRoute& route) const {
    return same_path(route) && route.reached - anchor < edges.size();
}

bool DepartureOrder::issued(const ProtectedRoute& leader) const {
    return sequence.size() >= 3 && leader.map == map && leader.version == version &&
        sequence.front().matches(leader) &&
        leader.edges.size() - sequence.front().anchor == sequence.front().edges.size();
}

bool DepartureOrder::precedes(const ProtectedRoute& self, std::span<const ReadyPassage> peers) const {
    if (sequence.size() < 3 || peers.empty() || self.map != map || self.version != version) return false;
    const auto at = std::ranges::find(sequence, self.robot, &Entry::robot);
    if (at == sequence.begin() || at == sequence.end() || !at->matches(self)) return false;
    // Независимые заявки не удерживаем. Каждый встречный должен быть
    // в той же очереди, позади нас и на том же участке маршрута.
    return std::ranges::all_of(peers, [&](const auto& peer) {
        const auto& p = peer.path;
        return p.map == self.map && p.version == version &&
            std::any_of(at + 1, sequence.end(), [&](const Entry& entry) { return entry.matches(p); });
    });
}

std::optional<DepartureOrder> DepartureOrder::following() const {
    // У нового лидера должны остаться хотя бы две конкурирующие заявки.
    if (sequence.size() < 4) return {};
    auto next = *this;
    next.sequence.erase(next.sequence.begin());
    next.revision = 0; // Номер появится только после постановки следующей команды.
    return next;
}

const DepartureOrder* IssuedDepartures::retain(
    const GrantWindow& window, const DepartureGeometry& scene, std::span<const StoppedPassage> group,
    PassageExit& proposal, std::span<const std::size_t> selected,
    const std::function<bool(std::size_t, std::string_view)>& behind_leader) const {
    if (orders.empty() || group.size() < 2 || group.size() > max_passage_group ||
        proposal.member >= group.size() || !proposal.checked_edges[proposal.member] ||
        !std::ranges::all_of(group, &StoppedPassage::ready)) return nullptr;

    // После первой выдачи лидер вышел из списка заявок. Сопоставляем
    // остальных по роботу, шагу и пути до выхода, независимо от порядка опроса.
    const DepartureOrder* saved = nullptr;
    std::array<std::size_t, max_passage_group> previous{};
    for (const auto& [id, order] : orders) {
        if (order.epoch != epoch || !order.revision || !order.checked_exits ||
            order.sequence.size() != group.size() + 1) continue;
        const auto leader = bases.find(id);
        if (leader == bases.end() || !order.issued(leader->second)) continue;
        std::array<std::size_t, max_passage_group> indices{};
        std::size_t count = 0;
        for (const auto& entry : std::span(order.sequence).subspan(1)) {
            const auto base = bases.find(entry.robot);
            const auto it = std::ranges::find(group, entry.robot, &StoppedPassage::robot);
            if (base == bases.end() || it == group.end() || it->nodes.size() != it->edges.size() + 1) break;
            const auto& b = base->second;
            if (b.map != order.map || b.version != order.version || b.key != entry.key ||
                b.reached != entry.anchor || b.edges.size() != entry.anchor ||
                b.nodes.size() != entry.anchor + 1 || b.nodes.back() != it->nodes.front() ||
                entry.edges.empty() || entry.edges.size() > it->edges.size() ||
                !std::ranges::equal(entry.edges, it->edges.first(entry.edges.size()))) break;
            const auto i = static_cast<std::size_t>(it - group.begin());
            if (std::ranges::contains(std::span(indices).first(count), i)) break;
            const auto n = proposal.checked_edges[i];
            // Следующему нужен свободный выход сейчас. Более поздний
            // участник может ещё ждать освобождения первой base.
            if (n && n != entry.edges.size()) break;
            if (!n && (!count || !behind_leader || !behind_leader(i, id))) break;
            indices[count++] = i;
        }
        if (count != group.size()) continue;
        if (saved) return nullptr; // Две разные очереди требуют нового расчёта.
        saved = &order;
        previous = indices;
    }
    if (!saved) return nullptr;
    const auto next = previous.front();
    for (std::size_t i = 0; i < group.size(); ++i)
        if (proposal.checked_edges[i] && group[i].rank.score > group[next].rank.score) return nullptr;

    // Сравниваем оба порядка только на общих проверенных выездах.
    // Прогноз подъезда к занятому ребру сам по себе очередь не меняет.
    if (proposal.member != next) {
        std::array<StoppedPassage, max_passage_group> paths{};
        std::array<std::size_t, max_passage_group> old{}, fresh{}, index{};
        std::size_t count = 0;
        for (auto i : std::span(previous).first(group.size())) {
            const auto n = proposal.checked_edges[i];
            if (!n) continue;
            paths[count] = group[i];
            paths[count].nodes = group[i].nodes.first(n + 1);
            paths[count].edges = group[i].edges.first(n);
            index[i] = count;
            old[count] = count;
            ++count;
        }
        const auto schedule = departure_schedule(window, scene, std::span(paths).first(count));
        if (!schedule) return nullptr;
        if (selected.empty()) {
            // Нет прогноза по одному из соседей. Сравним только смену первого.
            fresh = old;
            const auto first = fresh.begin() + index[proposal.member];
            std::rotate(fresh.begin(), first, first + 1);
        } else {
            std::size_t size = 0;
            for (auto i : selected) {
                if (i >= group.size()) return nullptr;
                if (!proposal.checked_edges[i]) continue;
                if (std::ranges::contains(std::span(fresh).first(size), index[i])) return nullptr;
                fresh[size++] = index[i];
            }
            if (size != count) return nullptr;
        }
        const auto cost = [&](const auto& order) {
            const auto [finish, wait] = (*schedule)(std::span(order).first(count));
            return GroupTurn::Cost{finish, wait};
        };
        const auto before = cost(old);
        if (before.finish == kForever || cost(fresh).beats(before)) return nullptr;
    }
    proposal.member = next;
    proposal.edges = proposal.checked_edges[next];
    proposal.shared = group[next].shared;
    return saved;
}

std::optional<GroupTurn> group_detour(
    const GrantWindow& window, const ReadyPassage& self, const routing::Route& via,
    std::size_t grant, const ProtectedRoute& leader, const DetourObservation& motion,
    std::span<const ReadyPassage> peers, GroupTurn::Clock::time_point now,
    const FixedRouteGate::CanWait& safe, const DepartureOrder* order, const DetourWait* waiting,
    std::optional<GroupTurn::Clock::time_point> following_until) {
    const auto& a = self.path;
    const auto valid = [&](const ProtectedRoute& p) {
        return p.map == a.map && p.version == a.version && p.nodes.size() == p.edges.size() + 1 &&
               p.reached < p.edges.size();
    };
    if (!valid(a) || !valid(leader) || !motion.moving_order ||
        motion.moving_order->map_version != a.version || peers.empty() ||
        !grant || grant > horizon || grant > via.edges.size() || via.nodes.size() != via.edges.size() + 1 ||
        via.nodes.front() != a.nodes[a.reached] || via.nodes.back() != a.nodes.back()) return {};

    const auto drive = [&](Path edges) { return window.remaining_time(edges, {0, 1.0}); };
    const auto edges = Path(a.edges).subspan(a.reached);
    const auto path = Path(a.nodes).subspan(a.reached, 1 + std::min(horizon, edges.size()));
    const auto around = Path(via.nodes).first(grant + 1);
    const auto straight = drive(edges), detour = drive(via.edges);
    if (detour == kForever || detour <= straight) return {};
    const auto budget = std::min(detour - straight, GroupTurn::max_wait);
    // У ведомого и встречных может быть общая часть даже на объезде.
    // Ранее закреплённый порядок проверяется по прежним условиям.
    const bool following = !order && following_until.has_value();
    if (following && *following_until <= now) return {};
    // Готовность встречного сама по себе не отменяет очередь. Проверяем
    // разворот, тот же заказ лидера и ещё действующее ожидание.
    const bool agreed = order && waiting && waiting->confirmed_exit && !waiting->review &&
        !waiting->queue && waiting->until > now && waiting->route_key == a.key &&
        waiting->blocker == leader.robot && waiting->blocker_key == leader.key &&
        waiting->blocker_reached <= leader.reached && motion.moving_order->revision == order->revision &&
        (!waiting->blocker_order || waiting->blocker_order == motion.moving_order) &&
        budget > DetourTiming::max_exit_wait && a.reached && via.nodes[1] == a.nodes[a.reached - 1] &&
        order->issued(leader) && order->precedes(a, peers);
    if (order ? !agreed : !motion.fresh) return {};

    // Учитываем только подтверждённую часть base. Лидер должен выйти
    // за последний общий узел, не заезжая на занятую нами точку.
    GrantWindow::PassageEdges touched;
    auto leave = leader.reached;
    std::size_t last = 0;
    for (auto i = leader.reached; i < leader.nodes.size(); ++i) {
        const auto pos = std::ranges::find(path, leader.nodes[i]);
        if (pos == path.begin()) return {};
        if (pos == path.end()) continue;
        const auto index = static_cast<std::size_t>(pos - path.begin());
        touched.set(index);
        last = std::max(last, index);
        leave = i + 1;
    }
    const auto count = leave - leader.reached;
    if (!last || leave >= leader.nodes.size() || count > motion.confirmed_exit_edges) return {};
    const auto travel = drive(Path(leader.edges).subspan(leader.reached, count));
    if (travel >= budget - margin) return {};
    const auto release = travel + margin;
    if (!following && !agreed && release <= DetourTiming::max_exit_wait) return {};

    GroupTurn turn;
    turn.detour.add(detour, 0);
    turn.direct.add(straight, release);
    // Учитываем время до освобождения общей части, а не до входа на неё.
    struct Bid {
        const ReadyPassage* peer;
        Time drive, clear, crossing;
        bool can_pass;
    };
    std::vector<Bid> bids;
    Time after_peers = release;
    bool queue_on_detour = false;
    const auto clear = [&](Path route, std::size_t end) {
        if (!end) return Time{};
        const auto ms = drive(route.first(end + 1));
        return ms + std::min(margin, kForever - ms);
    };
    for (const auto& peer : peers) {
        const auto& b = peer.path;
        if (!valid(b) || b.robot == a.robot || b.robot == leader.robot) return {};
        const auto tail = Path(b.edges).subspan(b.reached);
        const auto nodes = Path(b.nodes).subspan(b.reached, 1 + std::min(horizon, tail.size()));
        const auto [end, back] = overlap(path, nodes, &touched);
        const auto via_end = overlap(around, nodes).first;
        if (!end && !via_end) continue;
        if (end + 1 >= path.size() || via_end >= grant || peer.rank.score > self.rank.score) return {};
        const auto through = clear(edges, end), around_time = clear(via.edges, via_end);
        const auto duration = drive(tail);
        if (through >= kForever - release || duration == kForever) return {};
        // Проезд независимого соседа не задерживаем из-за чужого выезда.
        const bool behind = following && std::ranges::any_of(
            Path(leader.nodes).subspan(leader.reached, count),
            [&](auto node) { return std::ranges::contains(nodes, node); });
        const auto start = behind ? release : Time{};
        turn.detour.add(duration, std::max(around_time, start));
        turn.direct.add(duration, end ? release + through : 0);
        turn.participants.push_back(b.key);
        last = std::max(last, end);
        queue_on_detour |= around_time > through;
        // Тот, кому нужна наша стартовая точка, первым проехать не может.
        const bool can_pass = end && (following || !via_end) && !std::ranges::contains(nodes, path.front());
        Time crossing = 0;
        if (can_pass) {
            if (back >= tail.size()) return {};
            turn.yielding.push_back(b.key);
            if (following) {
                GrantWindow::PassageEdges reverse;
                const auto exit = opposing_exit(window, path, nodes, reverse);
                if (!exit || exit <= back) return {};
                crossing = clear(tail, exit - 1);
            } else {
                after_peers = std::max(after_peers, clear(tail, back));
            }
        }
        bids.push_back({&peer, duration, through, crossing, can_pass});
    }
    if ((!queue_on_detour && !agreed && !following) || turn.yielding.empty()) return {};
    if (following) {
        std::ranges::sort(bids, [](const Bid& a, const Bid& b) { return ahead(*a.peer, *b.peer); });
        // Встречные освобождают полосу по очереди. Каждый доезжает до своего выхода.
        for (const auto& bid : bids) {
            if (!bid.can_pass) continue;
            turn.peers_first.add(bid.drive, after_peers);
            after_peers += std::min(bid.crossing, kForever - after_peers);
        }
    }
    turn.peers_first.add(straight, after_peers);
    for (const auto& bid : bids) {
        if (following && bid.can_pass) continue;
        turn.peers_first.add(bid.drive, bid.can_pass || !bid.clear ? 0 :
            after_peers + std::min(bid.clear, kForever - after_peers));
    }
    const bool peers_first = following ? turn.peers_first.beats(turn.direct) :
        after_peers < budget && !turn.direct.beats(turn.peers_first);
    // При изменении выгодного порядка новая проверка не навязывает старое решение.
    if (agreed && peers_first) return {};
    const auto best = peers_first ? turn.peers_first : turn.direct;
    if (!best.beats(turn.detour)) return {};

    // Не склеиваем два разных перекрёстка в одну длинную base.
    for (std::size_t i = 0; i < last; ++i) {
        if (!touched[i + 1]) return {};
        turn.shared.set(i);
    }
    const auto exit = window.shared_exit(path, path.size() - 1, turn.shared,
        [&](auto i) { return safe(path[i]); });
    if (!exit) return {};
    turn.route = a;
    turn.route.nodes.resize(a.reached + exit + 1);
    turn.route.edges.resize(a.reached + exit);
    if (peers_first) {
        // Запоминаем конкретную заявку и её выход. Порядок обхода роботов не важен.
        const ReadyPassage* first = nullptr;
        for (const auto& candidate : peers) {
            if (!std::ranges::contains(turn.yielding, candidate.path.key)) continue;
            if (first && !ahead(candidate, *first)) continue;
            const auto& b = candidate.path;
            const auto nodes = Path(b.nodes).subspan(b.reached, 1 + std::min(horizon, b.edges.size() - b.reached));
            GrantWindow::PassageEdges reverse;
            const auto end = opposing_exit(window, path, nodes, reverse);
            if (!end) continue;
            first = &candidate;
            turn.peer = b;
            turn.peer->nodes.resize(b.reached + end + 1);
            turn.peer->edges.resize(b.reached + end);
            turn.shared = reverse;
        }
        if (!turn.peer) return {};
        // Лидер мог уже освободить прямой путь, но ещё занимать выезд встречного.
        const auto crossing = Path(turn.peer->nodes).subspan(turn.peer->reached);
        for (auto i = leave; i < leader.nodes.size(); ++i)
            if (std::ranges::contains(crossing, leader.nodes[i])) leave = i + 1;
        const auto needed = leave - leader.reached;
        if (leave >= leader.nodes.size() || needed > motion.confirmed_exit_edges ||
            drive(Path(leader.edges).subspan(leader.reached, needed)) >= budget - margin) return {};
    }
    // Завершение лидера возможно при любом выбранном порядке проезда.
    turn.terminal_exit = leader.terminal_parking && leave + 1 == leader.nodes.size();
    turn.leader = leader.robot;
    turn.key = leader.key;
    turn.leave = leave;
    turn.exit_node = leader.nodes[leave];
    turn.revision = motion.moving_order->revision;
    turn.until = now + std::chrono::milliseconds(budget);
    if (following) turn.until = std::min(turn.until, *following_until);
    if (agreed) {
        using std::chrono::milliseconds;
        turn.order = *order;
        const auto limit = std::min({turn.until, waiting->continuation_deadline.value_or(waiting->until),
            now + milliseconds(release + DetourTiming::max_state_review)});
        turn.until = std::min(turn.until, waiting->until);
        if (limit > turn.until) turn.progress = GroupTurn::Progress{leader.reached, limit};
    }
    return turn;
}
GroupTurn::Next GroupTurn::review(const Graph& graph, std::span<const TrafficOccupant> fleet,
    std::span<const ProtectedRoute> bases, const DetourObservation& motion, Clock::time_point now) const {
    // У обоих участников должна остаться прежняя подтверждённая граница.
    const auto at_boundary = [&](const ProtectedRoute& path) {
        const auto base = std::ranges::find(bases, path.robot, &ProtectedRoute::robot);
        return base != bases.end() && base->key == path.key && base->map == path.map &&
            base->version == path.version && base->reached == path.reached &&
            base->edges.size() == path.reached && base->nodes.size() == path.reached + 1 &&
            std::ranges::mismatch(base->nodes, path.nodes).in1 == base->nodes.end() &&
            std::ranges::mismatch(base->edges, path.edges).in1 == base->edges.end();
    };
    const auto front = std::ranges::find(bases, leader, &ProtectedRoute::robot);
    if (!active || now >= until || route.map != graph.map_id || route.version != graph.version ||
        !at_boundary(route) || (peer && !at_boundary(*peer))) return Next::Replan;
    if (pair) {
        // Пока ждём, у встречного и владельца могли измениться резервы.
        if (!at_boundary(pair->b)) return Next::Replan;
        // Новый заказ начинается в точке прибытия. Ждём выдачу и State
        // в пределах прежнего срока. При движении пересчитываем очередь.
        if (front != bases.end() && pair->starting(*front))
            return motion.moving_order ? Next::Replan : Next::Hold;
        // Продление за выездом допустимо. Его остаток проверит clear ниже.
        if (front != bases.end() &&
            (front->reached < pair->owner.reached ||
             std::ranges::mismatch(pair->owner.nodes, front->nodes).in1 != pair->owner.nodes.end() ||
             std::ranges::mismatch(pair->owner.edges, front->edges).in1 != pair->owner.edges.end()))
            return Next::Replan;
    }
    const FixedRouteGate gate;
    const auto clear = [&](const auto& robots, const auto& held) {
        return gate.check(graph, robots, held, route).granted &&
            (!peer || gate.check(graph, robots, held, *peer).granted);
    };
    // У завершённой миссии резерв заменяется реальной стоянкой лидера.
    // Само исчезновение записи ничего не подтверждает.
    const auto idle_at_exit = [&] {
        const auto r = std::ranges::find(fleet, leader, &TrafficOccupant::robot);
        return terminal_exit && r != fleet.end() && r->map == route.map &&
            r->stationary && r->node == graph.nodes[exit_node].id;
    };
    if (front == bases.end())
        return !(pair && pair->review_only()) && idle_at_exit() && clear(fleet, bases)
            ? Next::Grant : Next::Replan;
    if (front->key != key || front->map != route.map || front->version != route.version ||
        leave >= front->nodes.size() ||
        front->nodes[leave] != exit_node) return Next::Replan;
    // Продление за выездом допустимо. Замена согласованных рёбер — нет.
    if (order && (order->sequence.empty() || !order->sequence.front().same_path(*front)))
        return Next::Replan;

    if (pair && pair->review_only()) {
        // State может уже показать остановку, пока в control ещё старый шаг.
        // Это основание только подождать. Оно не разрешает встречный проезд.
        const auto r = std::ranges::find(fleet, leader, &TrafficOccupant::robot);
        if (leave == front->edges.size() && r != fleet.end() && r->map == route.map &&
            r->node == graph.nodes[exit_node].id &&
            (front->reached == leave || (front->reached + 1 == leave && r->stationary)))
            return Next::Hold;
        if (front->reached >= leave) return Next::Replan;
    }

    // Выезд уже принят control. Только здесь проверяем настоящую выдачу.
    if (front->reached >= leave)
        return clear(fleet, bases) ? Next::Grant : Next::Replan;
    // State о прибытии может прийти раньше обновления резерва. Это возможно
    // и на промежуточном шаге. Пока ребро занято, разрешено только ждать.
    if (front->reached + 1 == leave && (idle_at_exit() ||
        ((terminal_exit || pair) && motion.arrival && motion.arrival->order.map_version == route.version &&
         motion.arrival->order.revision >= revision))) return Next::Hold;
    if (!motion.moving_order || motion.moving_order->map_version != route.version ||
        motion.moving_order->revision < revision) return Next::Replan;
    if (motion.confirmed_exit_edges < leave - front->reached) {
        // State уже впереди, а индекс резерва ещё не обновлён. Можно только ждать.
        const auto r = std::ranges::find(fleet, leader, &TrafficOccupant::robot);
        if (r == fleet.end() || !r->pose || r->pose->sequence / 2 <= front->reached ||
            motion.confirmed_exit_edges) return Next::Replan;
    }

    // Проверяем на копии, останется ли путь свободным после выезда лидера.
    // Остальные роботы, их габариты и все последующие резервы сохранены.
    std::vector<ProtectedRoute> future(bases.begin(), bases.end());
    std::vector<TrafficOccupant> robots(fleet.begin(), fleet.end());
    auto& base = future[front - bases.begin()];
    base.nodes.erase(base.nodes.begin(), base.nodes.begin() + leave);
    base.edges.erase(base.edges.begin(), base.edges.begin() + leave);
    base.reached = 0;
    for (auto& robot : robots) if (robot.robot == leader) {
        robot.pose.reset();
        robot.node = graph.nodes[exit_node].id;
    }
    return clear(robots, future) ? Next::Hold : Next::Replan;
}

GroupTurn::Next GroupTurn::advance(const Graph& graph, std::span<const TrafficOccupant> fleet,
    std::span<const ProtectedRoute> bases, const DetourObservation& motion, Clock::time_point now,
    const Submit& submit, const std::function<bool()>& try_branch) {
    auto next = review(graph, fleet, bases, motion, now);
    // Выезд по другой ветке допустим и при Hold. Он проходит свою проверку
    // на реальных резервах. При отказе сохраняем прежний порядок и срок.
    if (next != Next::Replan && order && !peer && try_branch && try_branch()) {
        active = false;
        return Next::Grant;
    }
    if (next == Next::Hold && progress && motion.moving_order) {
        const auto front = std::ranges::find(bases, leader, &ProtectedRoute::robot);
        if (front != bases.end() && front->reached > progress->reached) {
            until = progress->limit; // Один раз. Повторный State срок не сдвигает.
            progress.reset();
        }
    }
    // При временном отказе резерв не установлен. Повторяем проверку до исходного срока.
    if (next == Next::Grant && !submit(first(), shared)) next = Next::Hold;
    active = next == Next::Hold;
    return next;
}

} // namespace traffic
