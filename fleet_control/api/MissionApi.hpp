#pragma once

#include <boost/asio/awaitable.hpp>
#include <functional>
#include <string>

#include "http_server.hpp"
#include "maps/MissionStops.hpp"
#include "services/Services.hpp"

struct Mission;
class MissionStore;

class MissionApi {
public:
    using CheckStops = std::function<std::optional<StopIssue>(const std::string&, std::span<const std::string>)>;
    using Cancel = std::function<asio::awaitable<grpc::Status>(const std::string&)>;
    MissionApi(Services& services, MissionStore& missions, CheckStops check, Cancel cancel, ApiRouter& router);

private:
    asio::awaitable<HttpResponse> create_mission(const HttpRequest& req);
    asio::awaitable<HttpResponse> submit(const HttpRequest& req, Mission mission);
    asio::awaitable<HttpResponse> cancel_mission(const HttpRequest& req, std::string mission_id);

    Services& services_;
    MissionStore& missions_;
    CheckStops check_stops_;
    Cancel cancel_;
};
