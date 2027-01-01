#include <agrpc/asio_grpc.hpp>
#include <boost/asio/io_context.hpp>
#include <boost/asio/signal_set.hpp>
#include <boost/asio/as_tuple.hpp>
#include <boost/asio/co_spawn.hpp>
#include <boost/asio/use_awaitable.hpp>

#include "include/DispatchService.hpp"
#include "GrpcServer.hpp"
#include "include/RobotMessageRouter.hpp"
#include "service_startup.hpp"
#include "spdlog/spdlog.h"

int main(int argc, char** argv) {
    try {
        const auto args = service_startup::options(compass_config::Program::Dispatch, argc, argv);
        const auto config = compass_config::load_dispatch(args.config);
        MqttClientConfig mqtt_config;
        mqtt_config.host = config.mqtt.host;
        mqtt_config.port = config.mqtt.port;
        mqtt_config.client_id = config.service.mqtt_client_id;
        mqtt_config.username = config.service.mqtt_username;
        if (!mqtt_config.username.empty())
            mqtt_config.password = compass_config::password(args.config, compass_config::Credential::Dispatch);
        if (args.check_only) {
            std::cout << compass_config::address(config.service.grpc.client) << '\n';
            return EXIT_SUCCESS;
        }
        service_startup::configure_logging(config.logging);
        asio::io_context io_context{1};
        GrpcServer grpc_server{compass_config::listener(config.service.grpc)};
        bool stopping = false;
        MqttClientHandler mqtt{io_context, mqtt_config, [&](bool connected) {
            if (!stopping) grpc_server.set_serving(connected, "mqtt");
        }};
        Outbox outbox{io_context, 1000};

        RobotStatusHub status_hub{io_context};
        MissionStatusHub mission_hub{io_context};

        agrpc::GrpcContext grpc_context{grpc_server.add_completion_queue()};

        DatabaseWriter database{grpc_context, io_context, compass_config::address(config.database)};

        const auto& monitoring = config.monitoring;
        const SessionTiming timing{monitoring.state_timeout, monitoring.order_ack_timeout, monitoring.connection_timeout};
        FleetRegistry registry{io_context, outbox, status_hub, mission_hub, database, timing};
        RobotMessageRouter message_router{io_context, mqtt, registry, outbox};
        DispatchService dispatch_service{grpc_context, registry, status_hub, mission_hub, database};
        grpc_server.add_service(dispatch_service.grpc_service());


        grpc_server.start();
        grpc_server.set_serving(true, "robotMapAssignment");
        grpc_server.set_serving(false, "mqtt");
        mqtt.start();
        message_router.start();
        database.start();
        dispatch_service.start();
        asio::steady_timer retry(io_context);
        asio::co_spawn(io_context, [&]() -> asio::awaitable<void> {
            while (!stopping) {
                fms::database::v1::LoadDispatchSnapshotResponse response;
                auto status = co_await database.load_snapshot(response);
                if (stopping) co_return;
                if (status.ok() && response.has_snapshot()) {
                    std::optional<StartupInventory> inventory;
                    try {
                        inventory.emplace(std::move(*response.mutable_snapshot()));
                    } catch (const std::invalid_argument& error) {
                        registry.reject_startup();
                        spdlog::error("[startup] {}", error.what());
                    }
                    if (inventory) {
                        co_await registry.restore(std::move(*inventory));
                        if (stopping) co_return;
                        const auto& reason = registry.inventory()->reason;
                        grpc_server.set_serving(reason.empty());
                        spdlog::info("[startup] inventory loaded: {}", reason.empty() ? "ready" : reason);
                        co_return;
                    }
                } else {
                    spdlog::warn("[startup] snapshot unavailable: {}", status.error_message());
                }
                retry.expires_after(std::chrono::seconds(2));
                co_await retry.async_wait(asio::as_tuple(asio::use_awaitable));
            }
        }, [&](std::exception_ptr error) {
            if (!error || stopping) return;
            try { std::rethrow_exception(error); }
            catch (const std::exception& e) { spdlog::critical("[startup] {}", e.what()); }
        });


        asio::signal_set signals{io_context, SIGINT, SIGTERM};
        signals.async_wait([&](const boost::system::error_code&, int signal)
        {
            spdlog::info("signal {} received, stopping", signal);
            stopping = true;
            retry.cancel();
            grpc_server.set_serving(false, "mqtt");
            grpc_server.shutdown();
            status_hub.close_all();
            mission_hub.close_all();
            database.stop();
            registry.stop_all();
            outbox.close();
            mqtt.stop();
        });


        spdlog::info("fleet_dispatch started");
        agrpc::run(grpc_context, io_context, [&] { return grpc_context.is_stopped(); });


        grpc_server.destroy();
        spdlog::info("fleet_dispatch stopped");
        return EXIT_SUCCESS;
    }
    catch (const std::exception& e)
    {
        spdlog::error("fleet_dispatch failed: {}", e.what());
        return EXIT_FAILURE;
    }
}
