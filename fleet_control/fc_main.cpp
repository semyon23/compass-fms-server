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
#include "api/ConfigApi.hpp"
#include "api/HealthApi.hpp"
#include "api/MapApi.hpp"
#include "api/MissionApi.hpp"
#include "api/RobotApi.hpp"
#include "api/OperatorApi.hpp"
#include "api/RouteApi.hpp"
#include "api/TrafficApi.hpp"
#include "api/AlarmApi.hpp"
#include "control/PlanningControl.hpp"
#include "service_startup.hpp"
#include "fleet/FleetSync.hpp"
#include "fleet/FetchProfile.hpp"
#include "fleet/PlanningFleet.hpp"
#include "http_server.hpp"
#include "maps/MapStore.hpp"
#include "missions/MissionStore.hpp"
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
        auto document = compass_config::load_fms(args.config);
        auto config = compass_config::control_settings(document);
        const auto& http = config.service.http;
        if (args.check_only) {
            std::cout << compass_config::address(http.client) << ' '
                      << compass_config::gateway_probe(config.gateway) << '\n';
            return EXIT_SUCCESS;
        }
        service_startup::configure_logging(config.logging);
        const auto database_address = compass_config::address(config.database);
        const auto dispatch_address = compass_config::address(config.dispatch);

        asio::io_context io_context{1};
        agrpc::GrpcContext grpc_context;
        auto grpc_work = asio::make_work_guard(grpc_context);

        Services services{grpc_context, database_address, dispatch_address};
        const auto report = [](const std::string& id, const std::string& issue) {
            spdlog::warn("[planning_inputs] {}: {}", id, issue);
        };
        planning::runtime::PlanningRuntime runtime{io_context, config.service.traffic, sample_clocks,
            [](std::string_view id, std::exception_ptr error) {
                try { std::rethrow_exception(error); }
                catch (const std::exception& e) { spdlog::error("[planning] {}: {}", id, e.what()); }
                catch (...) { spdlog::error("[planning] unknown error on {}", id); }
            }};
        planning::PlanningMaps environments{runtime.registry(), report};
        planning::PlanningFleet fleet{environments, config.service.monitoring.state_timeout, sample_clocks,
            [&](planning::ProfileRequest request) {
                read_passport(io_context, services, fleet, std::move(request));
            }, report};
        MapStore maps{io_context, services, environments};
        maps.on_map_loaded = [&](const std::string& id) { fleet.map_loaded(id); };
        MissionStore missions{io_context, services};
        AvailabilityTracker availability{io_context, services,
            [&maps](const auto& map, const auto& node) { return maps.locate(map, node); },
            fleet, config.service.monitoring.state_timeout};
        Journal journal{io_context, services};
        AlarmEngine alarm_engine{io_context, services, [&fleet](const auto& id) { return fleet.critical_level(id); }};
        planning::PlanningControl control{{io_context, services, runtime, environments, fleet, maps, missions,
                                           availability, alarm_engine, config, sample_clocks, args.trace_missions}};

        availability.on_availability = [&](const std::string& robot_id, const fms::database::v1::RobotAvailability* before,
                                           const fms::database::v1::RobotAvailability& after) {
            if (auto event = availability_event(before, after)) {
                journal.add("ROBOT", *event, robot_id);
            }
        };
        availability.on_robot_removed = [&](const std::string& robot_id) {
            alarm_engine.remove_robot(robot_id);
            missions.forget_visit(robot_id);
        };
        availability.on_keep_only = [&](const std::set<std::string>& robot_ids) { alarm_engine.keep_only(robot_ids); };
        availability.on_dispatch = [&](bool connected) { alarm_engine.set_dispatch_connected(connected); };

        availability.on_status_change = [&](const std::string& robot_id, const fms::v1::RobotStatus* before,
                                            const fms::v1::RobotStatus& after) {
            for (const auto& event : robot_status_events(before, after)) journal.add("ROBOT", event, robot_id);
            alarm_engine.on_robot(robot_id, &after);
        };
        maps.on_change = [&] { availability.recompute_all(); };

        FleetSync fleet_sync{io_context, services, availability};
        ApiRouter router;
        fleet_control::settings::ConfigApi config_api{router, args.config, std::move(document),
            [&](const compass_config::ControlSettings& current, bool replan) {
                config = current;
                service_startup::configure_logging(config.logging);
                if (replan) control.reconfigure();
            }};
        HealthApi health_api{services, router};
        RobotApi robot_api{services, fleet_sync, availability, maps, missions, journal, router};
        MapApi map_api{services, maps, journal, router};
        AlarmApi alarm_api{alarm_engine, router};
        MissionApi mission_api{services, missions,
            [&maps](const auto& map, auto stops) { return maps.check_mission(map, stops); },
            [&control](const std::string& id) { return control.cancel(id); }, router};
        planning::api::TrafficApi traffic_api{maps, environments, fleet, missions,
            [&control](const auto& map, auto now) { return control.service_status(map, now); }, sample_clocks,
                                                config.service.monitoring.state_timeout, router};
        missions.control_instance = traffic_api.instance();
        planning::api::OperatorApi operator_api{services, availability, maps, environments, missions,
                                                  traffic_api.instance(), router};
        RouteApi route_api{
            [&](const auto& map) {
                auto routes = runtime.routes(map);
                for (auto& route : routes) {
                    const auto applied = maps.application(route.map_id);
                    if (applied.active && applied.active->id.map_version == route.map_version)
                        route.map_instance_id = maps.instance(route.map_id);
                    if (fleet.confirmed_on(route.robot_id, route.map_id))
                        route.registration_id = availability.registration(route.robot_id);
                }
                return routes;
            },
            [&control](const auto& mission, const auto& robot) { return control.assess(mission, robot); }, router};
        HttpServer http_server{{asio::ip::make_address(http.listen), http.client.port}, io_context, router};

        http_server.start();
        availability.start();
        fleet_sync.start();
        maps.start();
        missions.start();
        control.start();
        journal.start();
        alarm_engine.start();

        asio::signal_set signals{io_context, SIGINT, SIGTERM};
        signals.async_wait([&](const boost::system::error_code&, int signal) {
            spdlog::info("signal {} received, stopping", signal);
            http_server.stop();
            control.stop();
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
