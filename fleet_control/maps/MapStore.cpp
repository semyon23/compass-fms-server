#include "MapStore.hpp"
#include "maps/PlanningMaps.hpp"

#include <boost/asio/as_tuple.hpp>
#include <boost/asio/co_spawn.hpp>
#include <boost/asio/use_awaitable.hpp>
#include <spdlog/spdlog.h>

namespace dbv1 = fms::database::v1;
using Control = dbv1::ControlStorage::Stub;

constexpr auto kRetryDelay = std::chrono::seconds(2);

MapStore::MapStore(asio::io_context& io_context, Services& services, double default_speed,
                   fleet_control::planning::PlanningMaps& planning)
    : io_context_(io_context), services_(services), planning_(planning),
      retry_timer_(io_context), default_speed_(default_speed) {}

void MapStore::start() {
    asio::co_spawn(io_context_, load(), [](std::exception_ptr error) {
        if (!error) return;
        try {
            std::rethrow_exception(error);
        } catch (const std::exception& e) {
            spdlog::error("[map_store] coroutine failed: {}", e.what());
        }
    });
}

void MapStore::stop() {
    stopped_ = true;
    retry_timer_.cancel();
    for (auto& [id, timer] : reloads_) timer.cancel();
}

MapLocation MapStore::locate(const std::string& map, const std::string& node) const {
    if (!loaded_) return std::unexpected(LocationIssue::Loading);
    if (uncertain(map)) return std::unexpected(LocationIssue::Reconciling);
    const auto* graph = find(map);
    if (!graph) return std::unexpected(LocationIssue::UnknownMap);
    if (auto point = planning_.position(map, graph->version, node)) return *point;

    // Редактор допускает неполные карты и станции без собственных рёбер.
    // Это координаты для API. В расчёт ядра такой граф не передаём.
    const auto index = graph->find_node(node);
    if (!index) return std::unexpected(LocationIssue::UnknownNode);
    const auto& point = graph->nodes[*index];
    return MapPosition{point.x, point.y, point.theta};
}

std::optional<StopIssue> MapStore::check_mission(const std::string& map, std::span<const std::string> stops) const {
    if (!loaded_ || uncertain(map)) return StopIssue{StopIssue::Reason::Unavailable};
    const auto* graph = find(map);
    if (!graph) return StopIssue{StopIssue::Reason::UnknownMap};
    if (const auto* network = planning_.network(map, graph->version)) return check_stops(*network, stops);

    // Для черновика сохраняем диагностику конкретного поля. Маршрут по черновику не разрешаем.
    for (std::size_t i = 0; i < stops.size(); ++i) {
        const auto node = graph->find_node(stops[i]);
        if (!node) return StopIssue{StopIssue::Reason::UnknownNode, i};
        if (graph->arrival_nodes(*node).empty()) return StopIssue{StopIssue::Reason::InvalidStop, i};
    }
    return StopIssue{StopIssue::Reason::Unavailable};
}

const Graph* MapStore::find(const std::string& map_id) const {
    if (uncertain(map_id)) return nullptr;
    auto it = maps_.find(map_id);
    return it == maps_.end() ? nullptr : &it->second.graph;
}

routing::Router* MapStore::router(const std::string& map_id) {
    if (uncertain(map_id)) return nullptr;
    auto it = maps_.find(map_id);
    return it == maps_.end() ? nullptr : &it->second.router;
}

const traffic::TimedDetourPlanner* MapStore::timed_detour(const std::string& map_id) {
    if (uncertain(map_id)) return nullptr;
    const auto it = maps_.find(map_id);
    if (it == maps_.end()) return nullptr;
    auto& map = it->second;
    // Планировщик относится к одной версии карты и удаляется вместе с ней.
    if (!map.detour) map.detour.emplace(map.graph, default_speed_);
    return &*map.detour;
}

void MapStore::put(const dbv1::MapRecord& record, Graph graph, routing::Router router, nlohmann::json document) {
    const auto id = graph.map_id;
    graph.version = record.version();
    if (const auto it = maps_.find(id); it != maps_.end()) {
        const auto& original = it->second.created_at;
        if (original.seconds() != record.created_at().seconds() || original.nanos() != record.created_at().nanos())
            planning_.remove(id);
    }
    planning_.save(id, graph.version, std::move(document));
    maps_.insert_or_assign(id, Map{record.created_at(), std::move(graph), std::move(router), {}});
    access_.reconciled(id);
    if (on_map_loaded) on_map_loaded(id);
    if (on_change) on_change();
}

void MapStore::remove(const std::string& map_id) {
    planning_.remove(map_id);
    maps_.erase(map_id);
    access_.reconciled(map_id);
    if (on_change) on_change();
}

void MapStore::reconcile(std::string id) {
    if (stopped_ || uncertain(id)) return;
    access_.mark_uncertain(id);
    planning_.suspend(id);
    if (on_change) on_change();
    reloads_.try_emplace(id, io_context_);
    asio::co_spawn(io_context_, reload(id), [id](std::exception_ptr error) {
        if (error) spdlog::error("[map_store] {} reconciliation failed, map remains suspended", id);
    });
}

asio::awaitable<void> MapStore::reload(std::string id) {
    while (!stopped_) {
        dbv1::GetMapRequest get;
        get.set_map_id(id);
        dbv1::GetMapResponse response;
        const auto status = co_await services_.call<&Control::PrepareAsyncGetMap>(*services_.control, get, response);
        if (stopped_) co_return;
        if (status.ok() && response.map().map_id() == id && response.map().version()) {
            reloads_.erase(id);
            add_record(response.map());
            co_return;
        }
        if (status.error_code() == grpc::StatusCode::NOT_FOUND) {
            reloads_.erase(id);
            remove(id);
            co_return;
        }
        auto& timer = reloads_.at(id);
        timer.expires_after(kRetryDelay);
        co_await timer.async_wait(asio::as_tuple(asio::use_awaitable));
    }
}

asio::awaitable<void> MapStore::load() {
    bool warned = false;
    while (!stopped_) {
        dbv1::ListMapsRequest request;
        dbv1::ListMapsResponse response;
        grpc::Status status = co_await services_.call<&Control::PrepareAsyncListMaps>(*services_.control, request, response);
        if (stopped_) co_return;
        if (status.ok()) {
            for (const auto& map : response.maps()) {
                add_record(map);
            }
            loaded_ = true;
            spdlog::info("[map_store] {} of {} maps loaded", maps_.size(), response.maps_size());
            if (on_change) on_change();
            co_return;
        }
        if (!warned) {   // база ещё не поднялась — не спамить каждые 2 с
            spdlog::warn("[map_store] cannot load maps: {}; retrying", status.error_message());
            warned = true;
        }
        retry_timer_.expires_after(kRetryDelay);
        co_await retry_timer_.async_wait(asio::as_tuple(asio::use_awaitable));
    }
}

// Карту с ошибками (например, записанную в базу в обход control) UI видит, но маршрутов по ней нет
void MapStore::add_record(const dbv1::MapRecord& map) {
    auto body = nlohmann::json::parse(map.body_json(), nullptr, false);
    MapCheck check = validate_map(body);
    if (!check.errors.empty()) {
        planning_.suspend(map.map_id());
        maps_.erase(map.map_id());
        access_.reconciled(map.map_id());
        if (on_change) on_change();
        spdlog::warn("[map_store] map {} v{} is not usable for routes: {}", map.map_id(), map.version(),
                     check.errors.front());
        return;
    }
    auto graph = build_graph(map.map_id(), map.version(), body);
    routing::Router router(graph, default_speed_);
    put(map, std::move(graph), std::move(router), std::move(body));
}
