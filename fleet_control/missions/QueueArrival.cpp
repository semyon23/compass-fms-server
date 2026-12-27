#include "missions/QueueWait.hpp"
#include "missions/following/FollowingReview.hpp"

namespace traffic {

std::optional<QueueWait> QueueArrival::accept(const ProtectedRoute& issued,
    std::uint32_t revision, FollowingReview& bounds) && {
    auto& path = wait.path_;
    // Допуск мог сократить base или изменить маршрут. В этом случае
    // прежнее решение нельзя переносить на другую точку.
    if (!advance || !revision || revision != wait.revision_ + 1 ||
        path.reached >= path.edges.size() || advance >= path.edges.size() - path.reached ||
        path.nodes.size() != path.edges.size() + 1) return {};
    const auto end = path.reached + advance;
    if (issued.robot != path.robot || issued.key != path.key || issued.map != path.map ||
        issued.version != path.version || issued.reached != path.reached ||
        issued.edges.size() != end || issued.nodes.size() != end + 1 ||
        !std::ranges::equal(std::span(path.edges).first(end), issued.edges) ||
        !std::ranges::equal(std::span(path.nodes).first(end + 1), issued.nodes)) return {};

    // Сдвигаем только запись этого робота. Резервы и порядок группы не меняем.
    auto& members = wait.order_.sequence;
    const auto self = std::ranges::find(members, path.robot, &DepartureOrder::Entry::robot);
    if (self == members.end() || self == members.begin() || self->anchor != path.reached ||
        !self->matches(path) || advance >= self->edges.size()) return {};
    self->edges.erase(self->edges.begin(), self->edges.begin() + advance);
    self->anchor = end;
    wait.arrival_ = QueueWait::Arrival{path.reached, leader_at};
    wait.revision_ = revision;
    path.reached = end;
    bounds.limit_wait(path, until);
    return std::move(wait);
}

bool QueueWait::same_detour(const routing::Route& via) const {
    if (!arrival_) return via.edges == via_;
    // Из новой точки прежний объезд начинается с возврата до развилки.
    // Проверяем все узлы возврата и все рёбра после развилки.
    const auto back = path_.reached - arrival_->from;
    if (via.nodes.size() != via.edges.size() + 1 || via.edges.size() != back + via_.size()) return false;
    for (std::size_t i = 0; i <= back; ++i)
        if (via.nodes[i] != path_.nodes[path_.reached - i]) return false;
    return std::ranges::equal(std::span(via.edges).subspan(back), via_);
}

const DepartureOrder* QueueWait::arrival_order(const ProtectedRoute& path, const routing::Route& via,
    const FollowingQueue::Link& head, std::uint32_t revision, const ProtectedRoute& owner,
    std::uint64_t epoch) const {
    if (!arrival_ || order_.epoch != epoch) return nullptr;
    const Request request{path, via, order_, head, revision};
    if (review(request, owner).source != Review::Source::Current) return nullptr;
    return &order_;
}

void QueueWait::update(const Request& r, const ProtectedRoute& owner, const Review& review,
                       std::span<const std::string> bypasses) {
    QueueWait next(r, review.released_key, bypasses);
    // После нового сравнения объезд уже отсчитан от текущей границы.
    if (arrival_ && review.source == Review::Source::Current)
        next.arrival_ = Arrival{r.path.reached, owner.reached};
    *this = std::move(next);
}

} // namespace traffic
