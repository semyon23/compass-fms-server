#include "missions/QueueWait.hpp"

#include <algorithm>
#include <utility>

namespace traffic {
namespace {
using State = FollowingQueue::State;
using Source = QueueWait::Review::Source;
using namespace std::chrono;
}

QueueWait::QueueWait(const Request& r, std::string released_key, std::span<const std::string> bypasses)
    : path_(r.path), via_(r.via.edges), order_(r.order),
      target_(r.head.target), revision_(r.revision), released_key_(std::move(released_key)) {
    // Запоминаем только объезды, которые QueueRoute уже проверил на этом снимке.
    for (const auto& key : bypasses) {
        const auto base = std::ranges::find(r.held, key, &ProtectedRoute::key);
        if (base == r.held.end()) continue;
        const auto body = std::ranges::find(r.fleet, base->robot, &TrafficOccupant::robot);
        if (body != r.fleet.end()) bypasses_.push_back({*base, *body});
    }
}

bool QueueWait::on_bypass(const DepartureOrder::Entry& entry) const {
    return std::ranges::any_of(bypasses_, [&](const auto& b) {
        return b.base.robot == entry.robot && b.base.key == entry.key;
    });
}

bool QueueWait::Request::moving(const ProtectedRoute& owner) const {
    return head.state == State::Moving && head.direction == FollowingQueue::Direction::Other &&
        head.has_exit && head.occupied == head.progress && head.revision && head.revision == order.revision &&
        head.robot == owner.robot && head.key == owner.key && order.issued(owner);
}

QueueWait::Review QueueWait::review(const Request& r, const ProtectedRoute& owner) const {
    if (revision_ != r.revision || path_ != r.path || !same_detour(r.via) ||
        owner.map != path_.map || owner.version != path_.version || !r.order.issued(owner) ||
        r.head.robot != owner.robot || r.head.key != owner.key || r.head.revision != r.order.revision ||
        !r.order.revision || !r.order.checked_exits || !order_.checked_exits || r.order.epoch != order_.epoch) return {};

    if (r.order.sequence == order_.sequence && r.order.revision == order_.revision &&
        target_ == r.head.target) {
        if (arrival_ && owner.reached < arrival_->leader_at) return {};
        return {Source::Current, released_key_};
    }

    // Следующий робот мог получить base заранее. Ждём снятия старого резерва.
    if (!r.order.follows(order_) || !r.moving(owner) || !std::ranges::contains(r.held, owner)) return {};
    const auto& previous = order_.sequence.front();
    for (const auto& base : r.held)
        if (base.robot == previous.robot && base.key == previous.key) return {};
    return {Source::Successor, previous.key};
}

bool QueueWait::Review::supersedes(const DetourWait& wait) const {
    // Короткая проверка выезда закончилась вместе с прежним владельцем.
    // Общий предел ожидания и отдельный срок сверки State остаются в силе.
    return !released_key.empty() && wait.confirmed_exit && wait.blocker_key == released_key &&
        !wait.queue && !wait.parallel_exit && !wait.fork_exit && !wait.review;
}

std::optional<QueueRoute::Decision> QueueWait::Review::compare(const Request& r,
    const QueueRoute& scene, std::span<const ReadyPassage> peers,
    const QueueRoute::CanHold& can_hold, Time left) const {
    if (peers.empty() && source == Source::New) return {};
    // QueueRoute проверяет каждого по ключу. Число остановившихся уже
    // не описывает всю очередь, если кому-то выдали другой путь.
    auto choice = scene.compare(r.path, r.via, r.head.free_edges, can_hold, {left, source != Source::New});
    if (peers.empty() && released_key.empty() && choice && choice->bypasses.empty()) return {};
    return choice;
}

std::optional<QueueWait::Hold> QueueWait::sync(Reason reason, Tick now, Tick end) {
    // Повтор одного сообщения не открывает новое окно сверки.
    if (!sync_until_) sync_until_ = now + milliseconds(DetourTiming::max_state_review);
    sync_until_ = std::min(end, *sync_until_);
    if (now >= *sync_until_) return {};
    return Hold{reason, *sync_until_};
}

std::optional<QueueWait::Hold> QueueWait::resume(const Request& r, const ProtectedRoute& owner,
    const DetourObservation& motion, Tick now, Tick deadline, const Age& age) {
    if (now >= deadline) return {};
    const auto match = review(r, owner);
    if (match.source == Source::New) return {};
    // Без свежего прогноза сохраняем только уже проверенное расположение.
    // Другая позиция или новая base требуют повторной проверки геометрии.
    for (const auto& b : bypasses_)
        if (!std::ranges::contains(r.held, b.base) || !std::ranges::contains(r.fleet, b.body)) return {};

    // Итоговый State может опередить обновление резерва.
    if (r.head.state == State::OutOfSync && r.head.final_update && owner.reached + 1 == owner.edges.size())
        return sync(Reason::Release, now, deadline);

    if (!r.moving(owner) || motion.moving_order != DetourOrder{owner.version, r.head.revision} ||
        motion.confirmed_exit_edges != owner.edges.size() - owner.reached || !age) return {};
    return check_age(r, motion, now, deadline, age);
}

std::optional<QueueWait::Hold> QueueWait::check_age(const Request& r, const DetourObservation& motion,
    Tick now, Tick deadline, const Age& age) {
    // При задержке State ждём только остаток окна сверки. Ошибка, пауза
    // или смена шага не считаются запаздыванием сообщения.
    Time oldest{};
    for (const auto& peer : std::span(r.order.sequence).subspan(1)) {
        const auto ms = age(peer);
        if (!ms || *ms < 0) return {};
        oldest = std::max(oldest, *ms);
    }
    const auto late = oldest - DetourTiming::state_interval;
    if (late > 0) {
        if (late >= DetourTiming::max_state_review) return {};
        return sync(Reason::MemberState, now,
            std::min(deadline, now + milliseconds(DetourTiming::max_state_review - late)));
    }

    // Достоверность прогноза скорости истекла. Движение по той же base
    // подтверждено. Новый прогноз по старому State не строим.
    if (motion.fresh) return {};
    sync_until_.reset();
    return Hold{Reason::Forecast, deadline};
}

} // namespace traffic
