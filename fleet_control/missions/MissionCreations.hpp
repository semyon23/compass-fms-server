#pragma once

#include <utility>
#include <boost/asio/as_tuple.hpp>
#include <boost/asio/awaitable.hpp>
#include <boost/asio/io_context.hpp>
#include <boost/asio/steady_timer.hpp>
#include <boost/asio/use_awaitable.hpp>
#include <map>
#include <memory>
#include <string>

// Один писатель на ID в цикле Control. Соседние заявки не ждут друг друга.
class MissionCreations {
    using Timer = boost::asio::steady_timer;
public:
    explicit MissionCreations(boost::asio::io_context& io) : io_(io) {}

    [[nodiscard]] bool pending(const std::string& id) const { return signals_.contains(id); }

    [[nodiscard]] bool begin(const std::string& id) {
        if (pending(id)) return false;
        signals_.emplace(id, std::make_shared<Timer>(io_, Timer::time_point::max()));
        return true;
    }

    boost::asio::awaitable<void> wait(std::string id) {
        namespace asio = boost::asio;
        while (pending(id)) {
            auto ready = signals_.at(id);
            co_await ready->async_wait(asio::as_tuple(asio::use_awaitable));
        }
    }

    void finish(const std::string& id) {
        auto signal = signals_.extract(id);
        if (!signal.empty()) signal.mapped()->cancel();
    }

    void stop() {
        for (auto& [id, ready] : signals_) ready->cancel();
        signals_.clear();
    }

private:
    boost::asio::io_context& io_;
    std::map<std::string, std::shared_ptr<Timer>> signals_;
};
