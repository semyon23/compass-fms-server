#include "missions/GrantRoute.hpp"
#include <google/protobuf/util/time_util.h>

namespace {
using Route = traffic::QueueRoute;
using Wait = traffic::QueueWait;
using Source = Wait::Review::Source;
using json = nlohmann::json;

json cost(const std::optional<Route::Estimate>& estimate) {
    if (!estimate) return nullptr;
    return {{"finish_ms", estimate->group.finish}, {"wait_ms", estimate->group.wait},
            {"delay_ms", estimate->delay}};
}

void record_choice(json& row, const Route::Decision& choice, Route::Action action,
                   const traffic::DepartureOrder& order, const Wait::Review& review) {
    for (const auto& e : order.sequence)
        if (!std::ranges::contains(choice.bypasses, e.key)) row["sequence"].push_back(e.key);
    if (!choice.bypasses.empty()) row["bypasses"] = choice.bypasses;
    row["budget_ms"] = choice.budget;
    row["available_ms"] = choice.available;
    if (choice.kept) row["kept"] = true;
    row["wait"] = cost(choice.wait);
    row["approach"] = cost(choice.approach);
    row["detour"] = cost(choice.detour);
    row["advance_edges"] = choice.advance;
    row["action"] = action == Route::Action::Approach ? "approach" :
                    action == Route::Action::Wait ? "wait" : "detour";
    if (review.source == Source::Successor) row["previous_leader"] = review.released_key;
}
} // namespace

// Живёт в пределах одного вызова. Ссылки на объезд не сохраняются между проходами.
struct MissionRunner::GrantRoute::QueueDecision {
    GrantRoute& grant;
    const Wait::Request& request;
    GrantRequest& job = grant.job;
    TrafficRound& pass = job.pass;
    MissionRunner& runner = pass.runner;
    const traffic::ProtectedRoute& owner = pass.reservations.base(request.head.robot);
    Wait::Review review = previous();
    const std::optional<Wait::Tick> deadline = grant.following_deadline(review);

    void compare();
    bool hold();

private:
    Wait::Review previous() const;
    bool check_peers(std::vector<traffic::ReadyPassage>& peers) const;
    void apply(const Route::Decision& choice);
    std::optional<traffic::Time> age(const traffic::DepartureOrder::Entry& entry) const;
    std::optional<Wait::Hold> resume() const;
    void watch(Wait::Tick until) const;
};

std::optional<Wait::Request> MissionRunner::GrantRoute::queue_request() const {
    if (!allowed.bypassed_node || !allowed.detour || continuation.applied() ||
        pass.branches.orders.empty()) return {};
    const auto& chain = job.following();
    if (chain.size() != 1 || *allowed.bypassed_node != job.old_size + chain.front().free_edges) return {};
    const auto& head = chain.front();
    const auto it = pass.branches.orders.find(head.robot);
    if (it == pass.branches.orders.end() || it->second.epoch != pass.branches.epoch ||
        !it->second.checked_exits) return {};
    return Wait::Request{job.wanted, *allowed.detour, it->second, head, job.progress.revision(),
                         pass.reservations.held(), pass.snapshot.occupants()};
}

void MissionRunner::GrantRoute::review_queue() {
    if (detour_group || job.wait_for_step_confirmation) return;
    if (const auto r = queue_request()) QueueDecision{*this, *r}.compare();
}

bool MissionRunner::GrantRoute::hold_queue() {
    auto& saved = job.plan.queue_wait;
    if (!queue_offer && !saved) return false;
    const auto r = queue_request();
    if (r && QueueDecision{*this, *r}.hold()) return true;
    saved.reset();
    return false;
}

Wait::Review MissionRunner::GrantRoute::QueueDecision::previous() const {
    const auto& saved = job.plan.queue_wait;
    // Без исходного срока нельзя восстанавливать решение по одной лишь очереди.
    if (!saved) return {};
    const auto until = job.plan.following_review.deadline(job.current);
    if (!until || job.decision_tick >= *until) return {};
    return saved->review(request, owner);
}

bool MissionRunner::GrantRoute::QueueDecision::check_peers(std::vector<traffic::ReadyPassage>& peers) const {
    if (pass.branches.in_group(owner, &request.order)) return false;
    const auto nodes = std::span(request.path.nodes).subspan(request.path.reached);
    runner.has_ready_opposing(*job.graph, *job.mission, pass.opposing, nodes, pass.now, &peers);
    if (runner.has_ready_opposing(*job.graph, *job.mission, pass.opposing, request.via.nodes, pass.now))
        return false;
    // Новая встречная заявка требует обычного расчёта всей группы.
    const auto rest = std::span(request.order.sequence).subspan(1);
    return std::ranges::all_of(peers, [&](const auto& peer) {
        return std::ranges::any_of(rest, [&](const auto& entry) { return entry.matches(peer.path); });
    });
}

void MissionRunner::GrantRoute::QueueDecision::compare() {
    if (!request.moving(owner) || !grant.can_review_following(&request.order)) return;
    std::vector<traffic::ReadyPassage> peers;
    if (!check_peers(peers)) return;

    std::vector<traffic::ProtectedRoute> waiting;
    for (const auto& entry : std::span(request.order.sequence).subspan(1))
        if (auto member = grant.stopped_member(request.order, entry)) waiting.push_back(std::move(member->path));

    const auto motion = grant.timing.observe(owner);
    const Route scene{*job.graph, job.timed->grant_window, pass.snapshot.occupants(),
                      request.held, request.order, motion, waiting};
    const auto left = deadline ? std::chrono::ceil<std::chrono::milliseconds>(*deadline - job.decision_tick).count()
                               : traffic::kForever;
    const auto choice = review.compare(request, scene, peers, [&](auto n) { return grant.following_stop(n); }, left);
    if (choice) apply(*choice);
}

void MissionRunner::GrantRoute::QueueDecision::apply(const Route::Decision& choice) {
    auto action = choice.action;
    auto until = job.decision_tick + std::chrono::milliseconds(choice.available);
    // Округление до миллисекунд не должно сдвинуть первоначальный срок.
    if (deadline) until = std::min(until, *deadline);
    if (until <= job.decision_tick) action = Route::Action::Detour;
    if (action != Route::Action::Wait) job.plan.queue_wait.reset();
    if (action == Route::Action::Approach) {
        // Предлагаем только проверенный префикс. Обычная выдача проверит его ещё раз.
        auto prefix = traffic::FollowingReview::approach(*job.graph, pass.snapshot.occupants(),
            request.held, request.path, choice.advance);
        grant.checked = pass.turn_pass.revision_of(job.candidate);
        if (!prefix.granted || !grant.checked) return;
        grant.following_edges = choice.advance;
        grant.allowed = std::move(prefix);
    }
    if (action == Route::Action::Wait) grant.queue_offer = QueueOffer{until, choice.bypasses};
    pass.capture.observe([&](json& f) {
        record_choice(f["queue_route"], choice, action, request.order, review);
    });
}

std::optional<traffic::Time> MissionRunner::GrantRoute::QueueDecision::age(
    const traffic::DepartureOrder::Entry& entry) const {
    // Робот на проверенном объезде уже не обязан стоять в очереди.
    // Свежесть и исправность его State проверяем по общим правилам.
    if (!job.plan.queue_wait->on_bypass(entry)) {
        const auto member = grant.waiting_member(request.order, entry);
        if (!member || !entry.matches(member->path)) return {};
    }
    if (const auto stamp = pass.snapshot.state_time(entry.robot)) return pass.now - *stamp;
    // Проверяем причину пропуска. Паузу, ошибку и потерю связи не продлеваем.
    const auto* state = runner.live_traffic_state(entry.robot);
    if (!state) return {};
    const auto stamp = google::protobuf::util::TimeUtil::TimestampToMilliseconds(state->last_state_at());
    if (!traffic::TrafficSnapshot::usable_at(state, stamp)) return {};
    return pass.now - stamp;
}

std::optional<Wait::Hold> MissionRunner::GrantRoute::QueueDecision::resume() const {
    using Mode = traffic::BranchGuard::Review;
    const auto mode = request.head.final_update ? Mode::Release : Mode::Choice;
    if (!deadline || job.decision_tick >= *deadline || review.source == Source::New ||
        !grant.can_review_following(&request.order, mode) || !grant.following_stop(0)) return {};
    std::vector<traffic::ReadyPassage> peers;
    if (!request.head.final_update && !check_peers(peers)) return {};
    return job.plan.queue_wait->resume(request, owner, grant.timing.observe(owner), job.decision_tick,
                                       *deadline, [&](const auto& entry) { return age(entry); });
}

bool MissionRunner::GrantRoute::QueueDecision::hold() {
    if (grant.queue_offer) {
        // Меняем владельца ожидания только после проверки окна объезда.
        const auto until = job.plan.following_review.limit_wait(job.current, grant.queue_offer->until);
        if (until <= job.decision_tick) return false;
        job.plan.queue_wait.emplace(request, review.released_key, grant.queue_offer->bypasses);
        watch(until);
        return true;
    }
    const auto hold = resume();
    if (!hold) return false;
    pass.capture.observe([&](json& f) {
        const auto reason = hold->reason == Wait::Reason::Forecast ? "forecast" :
            hold->reason == Wait::Reason::MemberState ? "member_state" : "release";
        f["queue_hold"] = {{"reason", reason}, {"owner", request.head.key}, {"target", request.head.target}};
    });
    watch(hold->until);
    return true;
}

void MissionRunner::GrantRoute::QueueDecision::watch(Wait::Tick until) const {
    job.plan.base_wait.note("queue", request.head.robot);
    job.plan.grant_block.denied(traffic::GrantClock::now());
    for (const auto& peer : request.order.sequence)
        if (peer.robot != job.current.robot) runner.traffic_wakeup_.watch(peer.robot, until);
    pass.capture.observe([&](json& f) {
        f[grant.queue_offer ? "queue_route" : "queue_hold"]["left_ms"] =
            std::chrono::ceil<std::chrono::milliseconds>(until - job.decision_tick).count();
    });
}
