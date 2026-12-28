#include "traffic_planning_core/model/TransportNetwork.hpp"

#include <catch2/catch_test_macros.hpp>

namespace traffic_planning_core::test {

TEST_CASE("A forbidden stop excludes both a mission destination and rotation in place", "[rules]") {
    NetworkNode node{Node{"M", {1, 0}}};
    node.point.rules.stop = Permission::Forbidden;
    CHECK_FALSE(node.allows_stop());
    CHECK_FALSE(node.allows_destination());
    CHECK_FALSE(node.allows_rotation());
}

TEST_CASE("A destination or rotation ban alone does not forbid waiting", "[rules]") {
    NetworkNode node{Node{"M", {1, 0}}};
    SECTION("destination") {
        node.point.rules.destination = Permission::Forbidden;
        CHECK_FALSE(node.allows_destination());
        CHECK(node.allows_rotation());
    }
    SECTION("rotation") {
        node.point.rules.rotation = Permission::Forbidden;
        CHECK(node.allows_destination());
        CHECK_FALSE(node.allows_rotation());
    }
    CHECK(node.allows_stop());
}

} // namespace traffic_planning_core::test
