#ifndef FLEETMANAGERSYSTEM_RESTAPI_HPP
#define FLEETMANAGERSYSTEM_RESTAPI_HPP
#pragma once

#include <boost/asio/awaitable.hpp>
#include <string>

#include "Database.hpp"
#include "http_server.hpp"

class RestApi {
public:
    RestApi(Database& database, ApiRouter& router);

private:
    asio::awaitable<HttpResponse> list_robots(const HttpRequest& req);
    asio::awaitable<HttpResponse> get_robot(const HttpRequest& req, std::string robot_id);
    asio::awaitable<HttpResponse> get_factsheet(const HttpRequest& req, std::string robot_id);

    asio::awaitable<HttpResponse> list_maps(const HttpRequest& req);
    asio::awaitable<HttpResponse> get_map(const HttpRequest& req, std::string map_id);

    asio::awaitable<HttpResponse> list_missions(const HttpRequest& req);
    asio::awaitable<HttpResponse> list_mission_events(const HttpRequest& req, std::string mission_id);
    asio::awaitable<HttpResponse> get_assignment(const HttpRequest& req, std::string mission_id);
    asio::awaitable<HttpResponse> get_mission(const HttpRequest& req, std::string mission_id);

    asio::awaitable<HttpResponse> list_events(const HttpRequest& req);
    asio::awaitable<HttpResponse> list_alarms(const HttpRequest& req);
    asio::awaitable<HttpResponse> get_alarm(const HttpRequest& req, std::string alarm_id);

    Database& database_;
};


#endif //FLEETMANAGERSYSTEM_RESTAPI_HPP
