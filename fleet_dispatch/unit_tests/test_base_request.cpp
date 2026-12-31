#include "../include/OrderTracker.hpp"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("a base request belongs to the confirmed order update", "[base-request]") {
    vda5050::Order order;
    order.order_id = "trip-s0";
    order.order_update_id = 2;
    order.nodes = {{.node_id = "A", .sequence_id = 0, .released = true},
                   {.node_id = "B", .sequence_id = 2, .released = true},
                   {.node_id = "C", .sequence_id = 4}};
    OrderTracker tracker(order, OrderTracker::Clock::now());

    vda5050::State state;
    state.order_id = order.order_id;
    state.last_node_id = "A";
    state.driving = true;
    state.node_states = {{.node_id = "B", .sequence_id = 2, .released = true},
                         {.node_id = "C", .sequence_id = 4}};
    state.new_base_request = true;

    // Устаревший кадр от того же заказа не открывает выдачу на ходу.
    state.order_update_id = 1;
    tracker.on_state(state);
    CHECK_FALSE(tracker.base_requested());

    state.order_update_id = 2;
    tracker.on_state(state);
    CHECK(tracker.base_requested());
    CHECK_FALSE(tracker.waiting_for_release());

    // После отправки следующего update прежний запрос уже использован.
    tracker.update_sent(3, 3);
    CHECK_FALSE(tracker.base_requested());
    tracker.on_state(state);
    CHECK_FALSE(tracker.base_requested());

    state.order_update_id = 3;
    tracker.on_state(state);
    CHECK(tracker.base_requested());

    // Без опционального флага остановка на конце base видна по обычному state.
    state.new_base_request.reset();
    state.last_node_id = "B";
    state.last_node_sequence_id = 2;
    state.node_states.erase(state.node_states.begin());
    state.driving = false;
    tracker.on_state(state);
    CHECK_FALSE(tracker.base_requested());
    CHECK(tracker.waiting_for_release());
}

TEST_CASE("A missed acknowledgement requests verification and allows a late State", "[order-ack]") {
    using namespace std::chrono_literals;
    const auto sent = OrderTracker::Clock::time_point{};
    vda5050::Order order;
    order.order_id = "late";
    OrderTracker tracker(order, sent);
    CHECK_FALSE(tracker.acknowledgement_due(sent + 349ms, 350ms));
    CHECK(tracker.acknowledgement_due(sent + 350ms, 350ms));
    CHECK(tracker.acknowledgement_due(sent + 2min, 350ms));
    CHECK(tracker.phase() == OrderTracker::Phase::Sent);
    CHECK_FALSE(tracker.done());

    vda5050::State state;
    state.order_id = order.order_id;
    state.driving = true;
    tracker.on_state(state);
    CHECK(tracker.phase() == OrderTracker::Phase::Accepted);
    CHECK_FALSE(tracker.acknowledgement_due(sent + 2min, 350ms));

    const auto update = sent + 3min;
    tracker.update_sent(1, 3, update);
    state.driving = false;
    tracker.on_state(state); // The old base ended while the new revision was in flight.
    CHECK_FALSE(tracker.done());
    CHECK_FALSE(tracker.acknowledgement_due(update + 349ms, 350ms));
    CHECK(tracker.acknowledgement_due(update + 350ms, 350ms));
    state.order_update_id = 1;
    state.driving = true;
    tracker.on_state(state);
    CHECK_FALSE(tracker.acknowledgement_due(update + 1min, 350ms));

    state.order_update_id = 0;
    state.driving = false;
    tracker.on_state(state);
    CHECK(tracker.confirmed_update_id() == 1);
    CHECK_FALSE(tracker.done());
    state.order_update_id = 1;
    tracker.on_state(state);
    CHECK(tracker.phase() == OrderTracker::Phase::Finished);
}

TEST_CASE("An explicit refusal still stops acknowledgement checks", "[order-ack]") {
    using namespace std::chrono_literals;
    vda5050::Order order;
    order.order_id = "refused";
    const auto sent = OrderTracker::Clock::time_point{};
    OrderTracker tracker(order, sent);
    vda5050::State state;
    auto& error = state.errors.emplace_back();
    error.error_type = "orderError";
    error.error_references = std::vector<vda5050::ErrorReference>{{"orderId", order.order_id}};
    tracker.on_state(state);
    CHECK(tracker.phase() == OrderTracker::Phase::Rejected);
    CHECK_FALSE(tracker.acknowledgement_due(sent + 1min, 100ms));
}
