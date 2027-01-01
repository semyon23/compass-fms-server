#pragma once

#include "api/ConfigJson.hpp"
#include "http_server.hpp"

#include <boost/asio/thread_pool.hpp>
#include <functional>

namespace fleet_control::settings {

class ConfigApi {
public:
    using Publish = std::function<void(const compass_config::ControlSettings&, bool)>;
    ConfigApi(ApiRouter& router, std::filesystem::path file, compass_config::FmsConfig active, Publish publish);

private:
    asio::awaitable<HttpResponse> handle(const HttpRequest& request);
    void publish(const Report& report);

    ConfigEditor editor_;
    compass_config::FmsConfig active_;
    Publish publish_;
    Publication publication_;
    bool writing_{};
    asio::thread_pool files_{1};
};

} // namespace fleet_control::settings
