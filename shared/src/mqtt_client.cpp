#include "../include/mqtt_client.hpp"
#include <boost/asio/as_tuple.hpp>
#include "spdlog/spdlog.h"
constexpr auto use_nothrow_awaitable = boost::asio::as_tuple(asio::deferred);

MqttClientHandler::MqttClientHandler(asio::io_context& ioc, const MqttClientConfig& config, ConnectionObserver observer)
    : mqtt_client(ioc, {}, ConnectionEvents{std::move(observer)}),
      client_config(config), network_strand(asio::make_strand(ioc)), message_channel(ioc, 100) {}

MqttClientHandler::~MqttClientHandler(){
    spdlog::info("[mqtt_client] client stopped");
}

void MqttClientHandler::start(){


    boost::mqtt5::will last_will("fms_client", "online", boost::mqtt5::qos_e::at_least_once,
                                 boost::mqtt5::retain_e::no);

    mqtt_client.brokers(client_config.host, client_config.port)
    .will(std::move(last_will))
    .credentials(client_config.client_id, client_config.username, client_config.password)
    .async_run(boost::asio::detached);

    asio::co_spawn(network_strand, listen_loop(), boost::asio::detached);
    spdlog::info("[mqtt_client] Client started, connection to the broker {}:{}", client_config.host, client_config.port);
}

void MqttClientHandler::stop(){
    message_channel.cancel();
    mqtt_client.cancel();
    spdlog::info("[mqtt_client] client stops");
}

asio::awaitable<void> MqttClientHandler::co_subscribe(){
    std::vector<std::string> topics_to_restore;
    {
        std::lock_guard<std::mutex> lock(topics_mutex);
        topics_to_restore.assign(active_topics.begin(), active_topics.end());
    }

    if (topics_to_restore.empty()){
        co_return;
    }

    std::vector<boost::mqtt5::subscribe_topic> mqtt_topics;
    mqtt_topics.reserve(topics_to_restore.size());


    boost::mqtt5::subscribe_options options;
    options.max_qos = boost::mqtt5::qos_e::at_least_once;
    options.no_local = boost::mqtt5::no_local_e::no;
    options.retain_as_published = boost::mqtt5::retain_as_published_e::retain;
    options.retain_handling = boost::mqtt5::retain_handling_e::send;

    for (const auto& topic_str : topics_to_restore){
        mqtt_topics.emplace_back(topic_str, options);
    }

    spdlog::info("[mqtt_client] Bulk resubscribing to {} topics", mqtt_topics.size());
    auto&& [ec, sub_codes, props] = co_await mqtt_client.async_subscribe(
        mqtt_topics, boost::mqtt5::subscribe_props{}, use_nothrow_awaitable);

    if (ec){
        spdlog::error("[mqtt_client] Bulk subscribe network error: ", ec.message());
    } else{
        spdlog::error("[mqtt_client] Bulk subscribe completed successfully. Verifying reason codes");
        for (size_t i = 0; i < sub_codes.size(); ++i){
            if (sub_codes[i]){
                std::cerr << "[MQTT] Broker rejected topic [" << topics_to_restore[i] << "]. Reason: " << sub_codes[i].
                    message() << std::endl;
            }
        }
    }
    co_return;
}

asio::awaitable<std::optional<MqttMessage>> MqttClientHandler::get_message_received(){
    auto received = co_await message_channel.async_receive(use_nothrow_awaitable);
    auto& [ec, msg] = received;
    if (ec) co_return std::nullopt;

    co_return std::move(msg);
}


asio::awaitable<void> MqttClientHandler::listen_loop(){
    while (true){
        auto received = co_await mqtt_client.async_receive(use_nothrow_awaitable);
        auto& [ec, topic, payload, props] = received;

        if (!ec){
            if (!topic.empty()){
                message_channel.try_send(boost::system::error_code{},
                                         MqttMessage{std::move(topic), std::move(payload)});
            }
        } else if (ec == boost::mqtt5::client::error::session_expired){
            spdlog::warn("[mqtt_client] Session expired on broker : ({}). Waiting before resubscribing...", ec.message());
            asio::steady_timer timer(co_await asio::this_coro::executor);
            timer.expires_after(std::chrono::seconds(1));
            co_await timer.async_wait(use_nothrow_awaitable);

            spdlog::info("[mqtt_client] Attempting to restore active_topics....");
            co_await co_subscribe();
            continue;
        } else{
            if (ec == asio::error::operation_aborted){
                spdlog::info("[mqtt_client] Listen loop stopped gracefully");
                break;
            }

            spdlog::warn("[mqtt_client] Receive error: ()", ec.message());
            asio::steady_timer timer(co_await asio::this_coro::executor);
            timer.expires_after(std::chrono::seconds(2));
            co_await timer.async_wait(use_nothrow_awaitable);
        }
    }
}

void MqttClientHandler::subscribe_topic(const std::string& topic){
    active_topics.insert(topic);
    boost::asio::co_spawn(network_strand, [this, topic]() -> asio::awaitable<void>{
        boost::mqtt5::subscribe_topic sub_topic = boost::mqtt5::subscribe_topic{
            topic, boost::mqtt5::subscribe_options{
                boost::mqtt5::qos_e::at_least_once,
                boost::mqtt5::no_local_e::no, boost::mqtt5::retain_as_published_e::retain,
                boost::mqtt5::retain_handling_e::send
            }
        };

        spdlog::info("[mqtt_client] Sending SUBSCRIBE for topic: {}", topic);
        auto&& [ec, sub_codes, props] = co_await mqtt_client.async_subscribe(
            sub_topic, boost::mqtt5::subscribe_props{}, use_nothrow_awaitable);

        if (ec){
            spdlog::error("[mqtt_client] Subscribe network error : {}",  ec.message());
        } else if (!sub_codes.empty() && sub_codes[0]){
            spdlog::error("[mqtt_client] Broker rejected subscription. Reason: {}",  sub_codes[0].message());
        } else{
            spdlog::info("[mqtt_client] Successfully subscribed to : {}", topic);
        }
        co_return;
    }, boost::asio::detached);
}

void MqttClientHandler::unsubscribe_topic(const std::string& topic){
    active_topics.erase(topic);
    boost::asio::co_spawn(network_strand, [this, topic]() -> asio::awaitable<void>{
        spdlog::info("[mqtt_client] Sending UNSUBSCRIBE for topic : {}", topic);

        auto&& [ec, unsub_codes, props] = co_await mqtt_client.async_unsubscribe(
            topic, boost::mqtt5::unsubscribe_props{}, use_nothrow_awaitable);

        if (ec){
            spdlog::error("[mqtt_client] Unsubscribe network error: : {}",  ec.message() );
        } else if (!unsub_codes.empty() && unsub_codes[0]){
            spdlog::error("[mqtt_client] Broker rejected unsubscribe: {}", unsub_codes[0].message());
        } else{
            spdlog::info("[mqtt_client] Successfully unsubscribed from: {}", topic);
        }
        co_return;
    }, boost::asio::detached);
}

void MqttClientHandler::publish_topic(const std::string& topic_string, const std::string& payload_string, int qos,
                                      bool retained){
    boost::asio::co_spawn(network_strand, do_publish(topic_string, payload_string, qos, retained),
                          boost::asio::detached);
}

// QoS у async_publish — параметр шаблона, а от него зависит и результат операции:
//   QoS 0 -> (error_code)                          брокер ничего не подтверждает
//   QoS 1 -> (error_code, reason_code, puback_props)
//   QoS 2 -> (error_code, reason_code, pubcomp_props)
// Поэтому выбор QoS во время работы — через switch.
asio::awaitable<void> MqttClientHandler::do_publish(std::string topic, std::string payload, int qos, bool retained){
    using boost::mqtt5::qos_e;
    const auto retain = retained ? boost::mqtt5::retain_e::yes : boost::mqtt5::retain_e::no;

    boost::system::error_code ec;
    // Для QoS 0 брокер не отвечает — считаем успехом. reason_code{} по умолчанию — НЕ успех.
    boost::mqtt5::reason_code rc = boost::mqtt5::reason_codes::success;

    switch (qos){
    case 0: {
        auto [e] = co_await mqtt_client.async_publish<qos_e::at_most_once>(
            topic, payload, retain, boost::mqtt5::publish_props{}, use_nothrow_awaitable);
        ec = e;
        break;
    }
    case 1: {
        auto published = co_await mqtt_client.async_publish<qos_e::at_least_once>(
    topic, payload, retain, boost::mqtt5::publish_props{}, use_nothrow_awaitable);
        auto& [e, r, props] = published;
        ec = e;
        rc = r;
        break;
    }
    case 2: {
        auto published = co_await mqtt_client.async_publish<qos_e::exactly_once>(
    topic, payload, retain, boost::mqtt5::publish_props{}, use_nothrow_awaitable);
        auto& [e, r, props] = published;
        ec = e;
        rc = r;
        break;
    }
    default:
        spdlog::error("[mqtt_client] Invalid QoS :{} for topic :{}",qos, topic);
        co_return;
    }

    if (ec){
        spdlog::error("[mqtt_client] Publish network error on topic {} : {}",topic, ec.message());
    } else if (rc){
        spdlog::error("[mqtt_client] Broker rejected publish on topic {} Reason :{}",topic, ec.message());
    }
}
