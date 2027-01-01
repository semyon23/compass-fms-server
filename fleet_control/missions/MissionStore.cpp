#include "missions/MissionStore.hpp"
#include "missions/MissionLifecycle.hpp"
#include "missions/MissionRecords.hpp"

#include <boost/asio/as_tuple.hpp>
#include <boost/asio/co_spawn.hpp>
#include <boost/asio/post.hpp>
#include <spdlog/spdlog.h>
#include <algorithm>
#include <stdexcept>

namespace dbv1 = fms::database::v1;
using Control = dbv1::ControlStorage::Stub;

namespace {

constexpr auto kRetryDelay = std::chrono::seconds(2);

bool uncertain(const grpc::Status& status) {
    const auto code = status.error_code();
    return code == grpc::StatusCode::UNAVAILABLE || code == grpc::StatusCode::DEADLINE_EXCEEDED ||
           code == grpc::StatusCode::CANCELLED || code == grpc::StatusCode::UNKNOWN;
}

void log_failure(std::exception_ptr error) {
    if (!error) return;
    try {
        std::rethrow_exception(error);
    } catch (const std::exception& e) {
        spdlog::error("[mission_store] coroutine failed: {}", e.what());
    }
}

}  // namespace

MissionStore::MissionStore(asio::io_context& io_context, Services& services)
    : io_context_(io_context), services_(services), creations_(io_context), wakeup_(io_context, 1), retry_timer_(io_context) {}

void MissionStore::start() {
    asio::co_spawn(io_context_, load(), log_failure);
    asio::co_spawn(io_context_, write_loop(), log_failure);
}

void MissionStore::stop() {
    stopped_ = true;
    creations_.stop();
    wakeup_.close();
    retry_timer_.cancel();
}

asio::awaitable<grpc::Status> MissionStore::save_new(const Mission& mission, const Expected& expected) {
    auto request = mission_records::create(mission, control_instance);
    request.set_expected_registration_id(expected.registration);
    request.set_expected_map_instance_id(expected.map_instance);
    request.set_expected_map_version(expected.map_version);
    asio::steady_timer retry(io_context_);
    while (!stopped_) {
        dbv1::SaveMissionResponse response;
        auto status = co_await services_.call<&Control::PrepareAsyncSaveMission>(*services_.control, request, response);
        if (mission.yield_from.empty() || !uncertain(status) || stopped_) co_return status;
        // Повторяем тот же документ с create_once. Потеря ответа не создаёт ещё одно событие.
        retry.expires_after(kRetryDelay);
        co_await retry.async_wait(asio::as_tuple(asio::use_awaitable));
    }
    co_return grpc::Status{grpc::StatusCode::CANCELLED, "control stopping"};
}

asio::awaitable<grpc::Status> MissionStore::create(Mission mission, MissingAfterReconciliation missing, Expected expected) {
    const auto id = mission.id;
    const auto map = mission.map_id;
    if (!loaded_ || stopped_) co_return grpc::Status{grpc::StatusCode::UNAVAILABLE, "missions unavailable"};
    if (mission.state != "QUEUED" || !mission_lifecycle::valid_active(mission))
        co_return grpc::Status{grpc::StatusCode::INVALID_ARGUMENT, "invalid new mission"};

    if (catalog_.latest(id) || reconciling_.contains(id) || !creations_.begin(id))
        co_return grpc::Status{grpc::StatusCode::ALREADY_EXISTS, "mission " + id + " already exists"};
    grpc::Status status;
    try {
        status = co_await save_new(mission, expected);
        if (uncertain(status) && !stopped_) {
            // HTTP получит ошибку. Не создаём отложенное задание без нового запроса оператора.
            reconciling_.insert(id);
            creations_.finish(id);
            asio::co_spawn(io_context_, reconcile_creation(std::move(mission), std::move(missing)), log_failure);
            co_return status;
        }
        if (status.ok() && !catalog_.accept(std::move(mission)))
            status = grpc::Status{grpc::StatusCode::ALREADY_EXISTS, "mission already active"};
    } catch (const std::exception& e) {
        status = grpc::Status{grpc::StatusCode::INTERNAL, e.what()};
    }
    creations_.finish(id);
    if (status.ok() && on_assignment_change) on_assignment_change(map);
    co_return status;
}

asio::awaitable<void> MissionStore::reconcile_creation(Mission mission, MissingAfterReconciliation missing) {
    // Если пропал только ответ, уже записанная заявка должна попасть в очередь без перезапуска.
    dbv1::GetMissionRequest request;
    request.set_mission_id(mission.id);
    bool absent = false;
    asio::steady_timer retry(io_context_);
    while (!stopped_) {
        dbv1::GetMissionResponse stored;
        const auto status = co_await services_.call<&Control::PrepareAsyncGetMission>(*services_.control, request, stored);
        if (status.error_code() == grpc::StatusCode::NOT_FOUND) {
            absent = true;
            break;
        }
        if (status.ok()) {
            try {
                auto document = mission_records::decode(stored.mission());
                if (!stopped_ && mission_json(document) == mission_json(mission)) {
                    const bool accepted = catalog_.accept(std::move(document));
                    if (accepted && on_assignment_change) on_assignment_change(mission.map_id);
                }
            } catch (const std::exception& e) {
                spdlog::error("[mission_store] cannot reconcile {}: {}", mission.id, e.what());
            }
            break;
        }
        retry.expires_after(kRetryDelay);
        co_await retry.async_wait(asio::as_tuple(asio::use_awaitable));
    }
    reconciling_.erase(mission.id);
    if (absent && !stopped_ && missing && !known(mission.id)) missing(mission);
}

asio::awaitable<std::pair<grpc::Status, std::optional<Mission>>> MissionStore::get(std::string id) {
    using Result = std::pair<grpc::Status, std::optional<Mission>>;
    const grpc::Status stopping{grpc::StatusCode::CANCELLED, "control stopping"};
    const grpc::Status verifying{grpc::StatusCode::UNAVAILABLE, "verifying mission creation"};
    co_await creations_.wait(id);
    if (stopped_) co_return Result{stopping, std::nullopt};
    if (reconciling_.contains(id)) co_return Result{verifying, std::nullopt};
    if (const auto* current = catalog_.latest(id)) co_return Result{grpc::Status::OK, *current};

    dbv1::GetMissionRequest request;
    request.set_mission_id(id);
    dbv1::GetMissionResponse response;
    const auto status = co_await services_.call<&Control::PrepareAsyncGetMission>(*services_.control, request, response);
    // Параллельный POST мог успеть сохранить миссию, пока читали прошлый снимок.
    co_await creations_.wait(id);
    if (stopped_) co_return Result{stopping, std::nullopt};
    if (reconciling_.contains(id)) co_return Result{verifying, std::nullopt};
    if (const auto* current = catalog_.latest(id)) co_return Result{grpc::Status::OK, *current};
    if (status.error_code() == grpc::StatusCode::NOT_FOUND) co_return Result{grpc::Status::OK, std::nullopt};
    if (!status.ok()) co_return Result{status, std::nullopt};
    try {
        if (response.mission().mission_id() != id) throw std::invalid_argument("unexpected mission id");
        auto job = mission_records::decode(response.mission());
        if (catalog_.remember_drop(job) && on_assignment_change) on_assignment_change(job.map_id);
        co_return Result{status, std::move(job)};
    } catch (const std::exception& e) {
        co_return Result{grpc::Status{grpc::StatusCode::DATA_LOSS, e.what()}, std::nullopt};
    }
}

std::optional<MapAccess::Lease> MissionStore::operator_access(const std::string& robot) {
    if (!operator_available(robot)) return {};
    return robot_access_.edit(robot);
}

void MissionStore::identify_map(Mission& job) const {
    if (!map_identity) return;
    const auto map = map_identity(job.map_id);
    job.trace.map_instance = map.instance;
    if (!job.trace.map_version) job.trace.map_version = map.version;
}

bool MissionStore::bind(const MissionCatalog::Decisions& decisions) {
    if (!loaded_ || stopped_ || (map_writable && !map_writable(decisions.map))) return false;
    for (const auto& pair : decisions.assignments)
        if (robot_access_.editing(pair.robot) || (can_assign && !can_assign(pair.robot, decisions.map))) return false;
    auto eligible = decisions;
    const auto map = map_identity ? map_identity(eligible.map) : MapIdentity{};
    for (auto& pair : eligible.assignments) {
        if (registration) pair.registration = registration(pair.robot);
        pair.map_instance = map.instance;
    }
    std::erase_if(eligible.skips, [&](const auto& skip) {
        const auto* job = catalog_.find(skip.mission);
        return job && !job->requested_robot_id.empty() && can_assign &&
               !can_assign(job->requested_robot_id, decisions.map);
    });
    if (!catalog_.bind(eligible)) return false;
    wakeup_.try_send(boost::system::error_code{});
    // Назначенный доставщик мог разблокировать Pick. Дождаться установки всех привязок карты.
    if (on_assignment_change) {
        asio::post(io_context_, [this, map = decisions.map] {
            if (!stopped_ && on_assignment_change) on_assignment_change(map);
        });
    }
    return true;
}

void MissionStore::record_trace(Mission& job) {
    catalog_.record_trace(job, now_ms());
    wakeup_.try_send(boost::system::error_code{});
}

nlohmann::json MissionStore::changed(Mission& mission, const std::string& why,
                                     std::uint64_t dispatch_final_version) {
    const bool finished = mission.finished();
    const auto id = mission.id;
    const auto now = finished && !dispatch_final_version ? mission.finished_at_ms.value_or(now_ms()) : now_ms();
    const auto map = mission.map_id;
    const auto revision = catalog_.revision(map);
    catalog_.publish(mission, now, why, dispatch_final_version);
    const auto document = mission_json(*catalog_.latest(id));
    wakeup_.try_send(boost::system::error_code{});
    if (revision != catalog_.revision(map) && on_assignment_change) on_assignment_change(map);
    return document;
}

asio::awaitable<void> MissionStore::load() {
    std::string last_error;
    while (!stopped_) {
        dbv1::ListActiveMissionsRequest request;
        dbv1::ListActiveMissionsResponse response;
        const auto status =
            co_await services_.call<&Control::PrepareAsyncListActiveMissions>(*services_.control, request, response);
        if (stopped_) co_return;
        auto error = status.error_message();
        if (status.ok()) {
            try {
                catalog_ = mission_records::restore(response);
                loaded_ = true;
            } catch (const std::exception& e) {
                error = e.what();
            }
        }
        if (loaded_) {
            spdlog::info("[mission_store] {} active missions loaded", response.missions_size());
            if (on_assignment_change) {
                std::set<std::string> maps;
                for (const auto* job : catalog_.active()) maps.insert(job->map_id);
                for (const auto& map : maps) on_assignment_change(map);
            }
            co_return;
        }
        if (last_error != error) {
            spdlog::error("[mission_store] cannot restore missions: {}; retrying", error);
            last_error = error;
        }
        retry_timer_.expires_after(kRetryDelay);
        co_await retry_timer_.async_wait(asio::as_tuple(asio::use_awaitable));
    }
}

asio::awaitable<bool> MissionStore::write(const MissionCatalog::Write& change) {
    const auto& id = change.mission.id;
    if (verify_before_retry_.contains(id)) {
        // Документ и история записываются одной транзакцией. Сначала проверяем потерянное подтверждение.
        dbv1::GetMissionRequest read;
        read.set_mission_id(id);
        dbv1::GetMissionResponse stored;
        const auto result = co_await services_.call<&Control::PrepareAsyncGetMission>(*services_.control, read, stored);
        if (!result.ok() || stopped_) co_return false;
        try {
            const auto saved = mission_records::decode(stored.mission());
            if (saved.id != id) co_return false;
            verify_before_retry_.erase(id);
            if (stored.mission().dispatch_final_version() == change.dispatch_final_version &&
                mission_json(saved) == mission_json(change.mission)) co_return true;
        } catch (const std::exception& e) {
            spdlog::error("[mission_store] cannot verify {}: {}", id, e.what());
            co_return false;
        }
    }

    const auto request = mission_records::save(change, control_instance);
    dbv1::SaveMissionResponse response;
    const auto status = co_await services_.call<&Control::PrepareAsyncSaveMission>(*services_.control, request, response);
    if (status.ok()) co_return true;
    if (uncertain(status)) verify_before_retry_.insert(id);
    spdlog::warn("[mission_store] cannot confirm {}: {}", id, status.error_message());
    co_return false;
}

asio::awaitable<void> MissionStore::write_loop() {
    while (!stopped_) {
        if (!catalog_.has_writes()) {
            auto [ec] = co_await wakeup_.async_receive(asio::as_tuple(asio::use_awaitable));
            if (ec) break;
            continue;
        }
        bool retry = false;
        const auto& batch = catalog_.begin_batch();
        for (auto it = batch.begin(); it != batch.end() && !stopped_;) {
            const auto& [id, change] = *it++;
            if (co_await write(change)) catalog_.acknowledge(id);
            else retry = true;
        }
        if (retry && !stopped_) {
            retry_timer_.expires_after(kRetryDelay);
            co_await retry_timer_.async_wait(asio::as_tuple(asio::use_awaitable));
        }
    }
}
