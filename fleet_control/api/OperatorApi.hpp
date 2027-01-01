#pragma once

#include "fleet/AvailabilityTracker.hpp"
#include "fleet/OperatorPolicy.hpp"
#include "http_server.hpp"
#include "maps/MapStore.hpp"
#include "missions/MissionStore.hpp"

namespace fleet_control::planning::api {

class OperatorApi {
public:
    OperatorApi(Services& services, AvailabilityTracker& fleet, MapStore& maps, PlanningMaps& planning,
                MissionStore& missions, std::string instance, ApiRouter& router);

private:
    struct Assessment {
        OperatorDecision decision;
        std::string id;
        std::string recovery;
        std::string registration;
        std::string map;
        std::string map_instance;
        std::uint32_t version{};
        std::string dispatch;
        std::uint64_t epoch{};
        std::optional<std::uint32_t> header;
        std::string received;
    };

    Assessment assess(const std::string& robot) const;
    asio::awaitable<HttpResponse> recovery(const HttpRequest& req, std::string robot);
    asio::awaitable<HttpResponse> read(const HttpRequest& req, std::string id);
    asio::awaitable<HttpResponse> submit(const HttpRequest& req, std::string robot, OperatorAction action);
    asio::awaitable<HttpResponse> send(const HttpRequest& req, OperatorAction action,
                                        fms::database::v1::OperatorReservation input,
                                        fms::database::v1::OperatorCommandReply receipt);
    asio::awaitable<grpc::Status> store(const fms::database::v1::OperatorCommandRequest& request,
                                        fms::database::v1::OperatorCommandReply& reply);

    Services& services_;
    AvailabilityTracker& fleet_;
    MapStore& maps_;
    PlanningMaps& planning_;
    MissionStore& missions_;
    std::string instance_;
};

} // namespace fleet_control::planning::api
