
#ifndef ROBOTSTATUSBUILDER_HPP
#define ROBOTSTATUSBUILDER_HPP

#include "fms_types.pb.h"
#include "vda5050.hpp"
#include <cstdint>
#include <optional>


void record_order_ack(fms::v1::RobotStatus& status);

void fill_status(const vda5050::State& state, fms::v1::RobotStatus& status);
void fill_observed_order(const vda5050::State& state, std::uint64_t observation_epoch,
                         fms::v1::RobotStatus& status);
std::optional<double> traffic_body_radius(const vda5050::Factsheet& factsheet);

fms::v1::ActionStatus to_proto(vda5050::ActionStatus status);
bool record_charging_stop(const vda5050::ActionState& action, std::uint32_t header, fms::v1::RobotStatus& status);

fms::v1::ConnectionState to_proto(vda5050::ConnectionState state);




#endif //ROBOTSTATUSBUILDER_HPP
