#pragma once

#include "planning/movement/Status.hpp"
#include "http_server.hpp"

#include <boost/asio/awaitable.hpp>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

class RouteApi {
public:
    struct Assessment {
        bool granted;
        std::string reason;
        std::string instance;
        std::uint64_t revision;
        std::string reason_code{};
    };
    using Routes = std::vector<fleet_control::planning::movement::Route>;
    using Read = std::function<Routes(const std::string& map)>;
    using Assess = std::function<Assessment(const std::string& mission, const std::string& robot)>;

    RouteApi(Read read, Assess assess, ApiRouter& router);

private:
    asio::awaitable<HttpResponse> list(const HttpRequest& req);
    Read read_;
    Assess assess_;
};
