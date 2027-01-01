#include "../include/ActiveMission.hpp"
#include "../include/OrderBuilder.hpp"

#include <catch2/catch_test_macros.hpp>

namespace {

fms::v1::Mission exchange_mission() {
    fms::v1::Mission mission;
    mission.set_mission_id("exchange");
    for (const bool pick : {false, true}) {
        auto* step = mission.add_nodes();
        step->set_id(pick ? "s1" : "s0");
        if (pick) step->set_after_drop_load_id("001");
        auto* move = step->mutable_move();
        move->set_released_nodes(1);
        auto* node = move->add_nodes();
        node->set_node_id("approach");
        node->set_map_id("floor");
        auto* action = node->add_actions();
        action->set_action_id(pick ? "p" : "d");
        action->set_action_type(pick ? "pick" : "drop");
        action->set_blocking_type(fms::v1::BLOCKING_TYPE_HARD);
        auto* param = action->add_parameters();
        param->set_key("loadId");
        param->mutable_value()->set_string_value(pick ? "002" : "001");
    }
    return mission;
}

TEST_CASE("Dispatch holds the second order until the matching State proves the drop") {
    const auto request = exchange_mission();
    REQUIRE(validate_exchanges(request).empty());
    const auto now = ActiveMission::Clock::now();
    ActiveMission active(request, now);
    const auto order = build_move_order(active.current_order_id(), active.current_step().move());
    active.order_sent(order, now);
    vda5050::State state;
    state.order_id = order.order_id;
    state.last_node_id = "approach";
    auto& action = state.action_states.emplace_back();
    action.action_id = "d";
    action.action_type = "drop";
    action.action_status = vda5050::ActionStatus::Finished;

    SECTION("Failure terminates the exchange without a pickup") {
        action.action_status = vda5050::ActionStatus::Failed;
        state.loads.emplace();
        active.on_state(state);
        CHECK(active.status().state() == fms::v1::MISSION_STATE_FAILED);
        CHECK_FALSE(active.order_needed());
        return;
    }
    active.on_state(state);
    active.on_tick(now);
    CHECK(active.current_index() == 0);
    CHECK_FALSE(active.order_needed());
    SECTION("A failure while waiting for inventory revokes the earlier result") {
        action.action_status = vda5050::ActionStatus::Failed;
        active.on_state(state);
        CHECK(active.status().state() == fms::v1::MISSION_STATE_FAILED);
        CHECK_FALSE(active.order_needed());
        return;
    }
    state.loads.emplace();
    active.on_state(state, false);
    CHECK_FALSE(active.order_needed());
    state.loads->emplace_back().load_id = "001";
    active.on_state(state);
    CHECK_FALSE(active.order_needed());
    state.loads->clear();
    state.order_update_id = 1;
    active.on_state(state);
    CHECK_FALSE(active.order_needed());
    state.order_update_id = 0;
    state.header.header_id = 42;
    active.on_state(state);
    REQUIRE(active.order_needed());
    REQUIRE(active.current_index() == 1);
    CHECK(active.exchange_confirmation() == 42);
    const auto pickup = build_move_order(active.current_order_id(), active.current_step().move());
    active.order_sent(pickup, now);
    state.order_id = pickup.order_id;
    action.action_id = "p";
    action.action_type = "pick";
    action.action_status = vda5050::ActionStatus::Failed;
    active.on_state(state);
    CHECK(active.status().steps(0).state() == fms::v1::STEP_STATE_COMPLETED);
    CHECK(active.status().steps(1).state() == fms::v1::STEP_STATE_FAILED);
}

TEST_CASE("A pickup cannot change the approach or skip the drop on failure") {
    auto mission = exchange_mission();
    SECTION("different approach") {
        mission.mutable_nodes(1)->mutable_move()->mutable_nodes(0)->set_node_id("other");
    }
    SECTION("failure bypass") {
        mission.mutable_nodes(0)->set_on_failure(fms::v1::FAILURE_ACTION_SKIP);
    }
    SECTION("combined order") {
        *mission.mutable_nodes(0)->mutable_move()->mutable_nodes(0)->add_actions() =
            mission.nodes(1).move().nodes(0).actions(0);
    }
    REQUIRE_FALSE(validate_exchanges(mission).empty());
}

} // namespace
