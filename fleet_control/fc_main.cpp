#include <agrpc/asio_grpc.hpp>
#include <boost/asio/io_context.hpp>
#include <boost/asio/co_spawn.hpp>
#include <boost/asio/signal_set.hpp>
#include <chrono>
#include <cstdlib>
#include <exception>
#include <expected>
#include <string>
#include <utility>

#include "alarms/AlarmEngine.hpp"
#include "journal/Journal.hpp"
#include "journal/RobotEvents.hpp"
#include "api/HealthApi.hpp"
#include "api/MapApi.hpp"
#include "api/MissionApi.hpp"
#include "api/RobotApi.hpp"
#include "api/RouteApi.hpp"
#include "api/AlarmApi.hpp"
#include "assignment/MissionAssigner.hpp"
#include "assignment/PlanningAssignments.hpp"
#include "planning/runtime/PlanningRuntime.hpp"
#include "service_startup.hpp"
#include "fleet/FleetSync.hpp"
#include "fleet/FetchProfile.hpp"
#include "fleet/PlanningFleet.hpp"
#include "http_server.hpp"
#include "maps/MapStore.hpp"
#include "missions/MissionStore.hpp"
#include "missions/MissionRunner.hpp"
#include "services/Services.hpp"
#include "spdlog/spdlog.h"

namespace {

namespace planning = fleet_control::planning;

planning::snapshots::ClockSample sample_clocks() {
    using namespace std::chrono;
    return {time_point_cast<milliseconds>(system_clock::now()),
            duration_cast<milliseconds>(steady_clock::now().time_since_epoch())};
}

void read_passport(asio::io_context& io, Services& services, planning::PlanningFleet& fleet,
                   planning::ProfileRequest request) {
    auto lookup = planning::robot::fetch_profile(services, request.spec);
    asio::co_spawn(io, std::move(lookup),
        [&fleet, request = std::move(request)](std::exception_ptr error, planning::ProfileResult result) {
            if (error) {
                result = std::unexpected(planning::robot::RobotIssue{
                    planning::robot::RobotError::RegistryUnavailable, request.spec.robot_id(), "GetFactsheet"});
            }
            fleet.profile_received(request, std::move(result));
        });
}

} // namespace

int main(int argc, char** argv) {
    try {
        const auto args = service_startup::options(compass_config::Program::Control, argc, argv);
        const auto config = compass_config::load_control(args.config);
        const auto& http = config.service.http;
        if (args.check_only) {
            std::cout << compass_config::address(http.client) << ' '
                      << compass_config::gateway_probe(config.gateway) << '\n';
            return EXIT_SUCCESS;
        }
        service_startup::configure_logging(config.logging);
        const auto database_address = compass_config::address(config.database);
        const auto dispatch_address = compass_config::address(config.dispatch);
        const auto legacy = config.service.legacy.value_or(compass_config::LegacyControl{});

        asio::io_context io_context{1};
        agrpc::GrpcContext grpc_context;
        auto grpc_work = asio::make_work_guard(grpc_context);

        Services services{grpc_context, database_address, dispatch_address};
        // Наполняем контексты карт. Запуск планировщика и отправка команд здесь ещё отключены.
        const auto report = [](const std::string& id, const std::string& issue) {
            spdlog::warn("[planning_inputs] {}: {}", id, issue);
        };
        planning::PlanningRegistry registry{planning::runtime::base_horizon(config.service.traffic)};
        planning::PlanningMaps environments{registry, report};
        planning::PlanningFleet fleet{environments, config.service.monitoring.state_timeout, sample_clocks,
            [&](planning::ProfileRequest request) {
                read_passport(io_context, services, fleet, std::move(request));
            }, report};
        MapStore maps{io_context, services, legacy.default_speed_mps, environments};
        maps.on_map_loaded = [&](const std::string& id) { fleet.map_loaded(id); };
        MissionStore missions{io_context, services};
        const auto refresh_assignments = [&](const std::string& id) {
            auto* owner = environments.context(id);
            if (!owner || !missions.loaded()) return;
            const auto* stations = environments.stations(owner->assignment_environment().id);
            if (!stations) return;
            const auto deferred = planning::assignment::synchronize(*owner, *stations, missions.catalog(),
                [&missions](const auto& decisions) { return missions.bind(decisions); });
            for (const auto& [job, reason] : deferred) report(job, reason);
        };
        environments.on_prepared = refresh_assignments;
        missions.on_assignment_change = refresh_assignments;
        AvailabilityTracker availability{io_context, services,
            [&maps](const auto& map, const auto& node) { return maps.locate(map, node); },
            fleet, legacy.low_battery_percent, legacy.traffic_margin_m, config.service.monitoring.state_timeout};
        Journal journal{io_context, services};
        AlarmEngine alarm_engine{io_context, services, legacy.low_battery_percent};


        availability.on_availability = [&](const std::string& robot_id, const fms::database::v1::RobotAvailability* before,
                                           const fms::database::v1::RobotAvailability& after) {
            if (auto event = availability_event(before, after)) {
                journal.add("ROBOT", *event, robot_id);
            }
        };
        availability.on_robot_removed = [&](const std::string& robot_id) { alarm_engine.remove_robot(robot_id); };
        availability.on_keep_only = [&](const std::set<std::string>& robot_ids) { alarm_engine.keep_only(robot_ids); };
        availability.on_dispatch = [&](bool connected) { alarm_engine.set_dispatch_connected(connected); };

        MissionRunner runner{io_context, services, missions, maps};
        runner.configure_trace(args.trace_missions);
        runner.configure_traffic(availability, alarm_engine);


        MissionAssigner assigner{io_context, missions, availability, maps, runner};
        missions.on_queue_change = [&] { assigner.wake(); };
        availability.on_idle = [&] { assigner.wake(); };
        runner.on_checkpoint_jobs_drained = [&] { assigner.wake(); };
        runner.on_work_point_change = [&] { assigner.wake(); };
        availability.on_status_change = [&](const std::string& robot_id, const fms::v1::RobotStatus* before,
                                            const fms::v1::RobotStatus& after) {
            for (const auto& event : robot_status_events(before, after)) journal.add("ROBOT", event, robot_id);
            alarm_engine.on_robot(robot_id, &after);
            runner.on_traffic_state(before, after);
            if (assigner.waiting_for_arrival(robot_id) ||
                (runner.waiting_for_point_departure() &&
                 (!before || before->last_node_id() != after.last_node_id() || before->driving() != after.driving())))
                assigner.wake();
        };
        maps.on_change = [&] {
            availability.recompute_all();
            assigner.wake();
        };

        FleetSync fleet_sync{io_context, services, availability};
        ApiRouter router;
        HealthApi health_api{services, router};
        RobotApi robot_api{services, fleet_sync, availability, maps, journal, router};
        MapApi map_api{services, maps, journal, router, &runner};
        AlarmApi alarm_api{alarm_engine, router};
        MissionApi mission_api{services, missions,
            [&maps](const auto& map, auto stops) { return maps.check_mission(map, stops); },
            [&runner](const std::string& id) { return runner.cancel(id); }, router};
        RouteApi route_api{
            [&runner](const auto& map) { return runner.routes(map); },
            [&runner](const auto& mission, const auto& robot) {
                const auto assessment = runner.assess_route(mission, robot);
                return RouteApi::Assessment{assessment.route.granted, assessment.route.reason,
                                            assessment.instance, assessment.revision};
            }, router};
        HttpServer http_server{{asio::ip::make_address(http.listen), http.client.port}, io_context, router};

        http_server.start();
        availability.start();
        fleet_sync.start();
        maps.start();
        missions.start();
        assigner.start();
        runner.start();
        journal.start();
        alarm_engine.start();

        asio::signal_set signals{io_context, SIGINT, SIGTERM};
        signals.async_wait([&](const boost::system::error_code&, int signal) {
            spdlog::info("signal {} received, stopping", signal);
            http_server.stop();
            assigner.stop();
            runner.stop();
            fleet_sync.stop();
            fleet.open_stream({});
            maps.stop();
            missions.stop();
            availability.stop();
            alarm_engine.stop();
            journal.stop();
            grpc_work.reset();
        });

        spdlog::info("fleet_control started: HTTP {}; database {}, dispatch {}",
                     compass_config::listener(http), database_address, dispatch_address);
        agrpc::run(grpc_context, io_context, [&] { return grpc_context.is_stopped(); });

        spdlog::info("fleet_control stopped");
        return EXIT_SUCCESS;
    } catch (const std::exception& e) {
        spdlog::error("fleet_control failed: {}", e.what());
        return EXIT_FAILURE;
    }
}
