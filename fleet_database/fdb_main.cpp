#include <agrpc/asio_grpc.hpp>
#include <boost/asio/io_context.hpp>
#include <boost/asio/signal_set.hpp>
#include <cstdlib>
#include <string>

#include "Database.hpp"
#include "DatabaseService.hpp"
#include "GrpcServer.hpp"
#include "spdlog/spdlog.h"
#include "RestApi.hpp"
#include "service_startup.hpp"

int main(int argc, char** argv) {
    try {
        const auto args = service_startup::options(compass_config::Program::Database, argc, argv);
        const auto config = compass_config::load_database(args.config);
        const auto& http = config.service.http;
        const auto grpc_address = compass_config::listener(config.service.grpc);
        const auto connection = compass_config::postgres_connection(config.postgresql, args.config);
        if (!std::filesystem::is_directory(FMS_MIGRATIONS_DIR))
            throw std::runtime_error("database migrations directory missing");
        if (args.check_only) {
            std::cout << compass_config::address(config.service.grpc.client) << '\n';
            return EXIT_SUCCESS;
        }
        service_startup::configure_logging(config.logging);
        Database database{connection};
        database.migrate(FMS_MIGRATIONS_DIR);
        // Старая папка миграций не должна объявлять поддержку нового контракта.
        {
            pqxx::work schema{database.connection()};
            schema.exec("SELECT registration_id, assigned_map_id, config_revision, assigned_at FROM robots LIMIT 0");
            schema.exec("SELECT map_instance_id FROM maps LIMIT 0");
        }
        database.start();

        asio::io_context io_context{1};
        GrpcServer grpc_server{grpc_address};
        agrpc::GrpcContext grpc_context{grpc_server.add_completion_queue()};

        DatabaseService database_service{grpc_context, database};
        grpc_server.add_service(database_service.registry_service());
        grpc_server.add_service(database_service.storage_service());
        grpc_server.add_service(database_service.control_service());


        ApiRouter router;
        RestApi rest_api{database, router};
        HttpServer http_server{{asio::ip::make_address(http.listen), http.client.port}, io_context, router};

        grpc_server.start();
        database_service.start();
        http_server.start();
        grpc_server.set_serving(true);
        grpc_server.set_serving(true, "robotMapAssignment");

        asio::signal_set signals{io_context, SIGINT, SIGTERM};
        signals.async_wait([&](const boost::system::error_code&, int signal) {
            spdlog::info("signal {} received, stopping", signal);
            grpc_server.shutdown();
        });

        spdlog::info("fleet_database started: gRPC {}, HTTP {}", grpc_address, compass_config::listener(http));
        agrpc::run(grpc_context, io_context, [&] { return grpc_context.is_stopped(); });

        grpc_server.destroy();
        database.stop();
        http_server.stop();
        spdlog::info("fleet_database stopped");
        return EXIT_SUCCESS;
    } catch (const std::exception& e) {
        spdlog::error("fleet_database failed: {}", e.what());
        return EXIT_FAILURE;
    }
}
