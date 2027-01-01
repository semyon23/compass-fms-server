
#include "../include/RobotStatusBuilder.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

void record_order_ack(fms::v1::RobotStatus& status) {
    if (!status.has_order_timing() || !status.has_last_state_at()) return;
    const auto& order = status.observed_order();
    const auto& sample = order.sample();
    const auto& timing = status.order_timing();
    if (timing.has_acknowledged_tick_us() || !sample.has_received_tick_us() ||
        !timing.has_queued_at() || sample.received_tick_us() < timing.queued_tick_us() ||
        sample.observation_epoch() != timing.observation_epoch() ||
        timing.order_id().empty() || order.order_id() != timing.order_id() ||
        order.update_id() != timing.update_id()) return;
    auto* accepted = status.mutable_order_timing();
    *accepted->mutable_acknowledged_at() = status.last_state_at();
    accepted->set_acknowledged_tick_us(sample.received_tick_us());
    accepted->set_header_id(sample.header_id());
}

fms::v1::ActionStatus to_proto(vda5050::ActionStatus status) {
    switch (status) {
        case vda5050::ActionStatus::Waiting:      return fms::v1::ACTION_STATUS_WAITING;
        case vda5050::ActionStatus::Initializing: return fms::v1::ACTION_STATUS_INITIALIZING;
        case vda5050::ActionStatus::Running:      return fms::v1::ACTION_STATUS_RUNNING;
        case vda5050::ActionStatus::Paused:       return fms::v1::ACTION_STATUS_PAUSED;
        case vda5050::ActionStatus::Retriable:    return fms::v1::ACTION_STATUS_RETRIABLE;
        case vda5050::ActionStatus::Finished:     return fms::v1::ACTION_STATUS_FINISHED;
        case vda5050::ActionStatus::Failed:       return fms::v1::ACTION_STATUS_FAILED;
    }
    return fms::v1::ACTION_STATUS_UNSPECIFIED;
}

bool record_charging_stop(const vda5050::ActionState& action, std::uint32_t header, fms::v1::RobotStatus& status) {
    if (!status.has_charging_stop() || !status.observed_order().has_sample() || !status.has_last_state_at())
        return false;
    const auto& stop = status.charging_stop();
    const auto& sample = status.observed_order().sample();
    if (sample.header_id() != header || sample.observation_epoch() != stop.observation_epoch() ||
        action.action_id.empty() || action.action_id != stop.action_id() ||
        (action.action_type && *action.action_type != "stopCharging") ||
        stop.result() == fms::v1::ACTION_STATUS_FINISHED || stop.result() == fms::v1::ACTION_STATUS_FAILED)
        return false;
    auto* command = status.mutable_charging_stop();
    command->set_result(to_proto(action.action_status));
    *command->mutable_observed_at() = status.last_state_at();
    return true;
}

namespace {

double box_radius(double length, double width) {
    if (!std::isfinite(length) || !std::isfinite(width) || length <= 0 || width <= 0) return 0;
    return std::hypot(length * 0.5, width * 0.5);
}

double load_radius(const std::optional<vda5050::LoadDimensions>& dimensions,
                   const std::optional<vda5050::BoundingBoxReference>& center) {
    if (!dimensions || !center || !std::isfinite(center->x) || !std::isfinite(center->y)) return 0;
    const auto radius = box_radius(dimensions->length, dimensions->width);
    // Центр груза может выступать вперёд или вбок. Огибающая покрывает любой разворот.
    return radius > 0 ? std::hypot(center->x, center->y) + radius : 0;
}

void copy_load(const vda5050::Load& load, fms::v1::Load& out) {
    out.set_load_id(load.load_id.value_or(""));
    out.set_load_type(load.load_type.value_or(""));
    if (load.load_position) out.set_position(*load.load_position);
    if (load.weight) out.set_weight_kg(*load.weight);
    if (const auto& size = load.load_dimensions) {
        auto* dimensions = out.mutable_dimensions();
        dimensions->set_length_m(size->length);
        dimensions->set_width_m(size->width);
        if (size->height) dimensions->set_height_m(*size->height);
    }
    if (const auto& box = load.bounding_box_reference) {
        auto* reference = out.mutable_reference();
        reference->set_x_m(box->x);
        reference->set_y_m(box->y);
        reference->set_z_m(box->z);
        if (box->theta) reference->set_theta_rad(*box->theta);
    }
}

void copy_loads(const std::optional<std::vector<vda5050::Load>>& loads, fms::v1::RobotStatus& status) {
    status.clear_loads();
    status.set_loads_observed(loads.has_value());
    double radius = 0;
    if (loads) {
        for (const auto& load : *loads) {
            copy_load(load, *status.add_loads());
            radius = std::max(radius, load_radius(load.load_dimensions, load.bounding_box_reference));
        }
    }
    status.set_traffic_load_radius(radius);
}

fms::v1::OperatingMode to_proto(vda5050::OperatingMode mode) {
    switch (mode) {
        case vda5050::OperatingMode::Startup:       return fms::v1::OPERATING_MODE_STARTUP;
        case vda5050::OperatingMode::Automatic:     return fms::v1::OPERATING_MODE_AUTOMATIC;
        case vda5050::OperatingMode::Semiautomatic: return fms::v1::OPERATING_MODE_SEMIAUTOMATIC;
        case vda5050::OperatingMode::Intervened:    return fms::v1::OPERATING_MODE_INTERVENED;
        case vda5050::OperatingMode::Manual:        return fms::v1::OPERATING_MODE_MANUAL;
        case vda5050::OperatingMode::Service:       return fms::v1::OPERATING_MODE_SERVICE;
        case vda5050::OperatingMode::TeachIn:       return fms::v1::OPERATING_MODE_TEACH_IN;
    }
    return fms::v1::OPERATING_MODE_UNSPECIFIED;
}

fms::v1::ErrorLevel to_proto(vda5050::ErrorLevel level) {
    switch (level) {
        case vda5050::ErrorLevel::Warning:  return fms::v1::ERROR_LEVEL_WARNING;
        case vda5050::ErrorLevel::Urgent:   return fms::v1::ERROR_LEVEL_URGENT;
        case vda5050::ErrorLevel::Critical: return fms::v1::ERROR_LEVEL_CRITICAL;
        case vda5050::ErrorLevel::Fatal:    return fms::v1::ERROR_LEVEL_FATAL;
    }
    return fms::v1::ERROR_LEVEL_UNSPECIFIED;
}

fms::v1::EmergencyStop to_proto(vda5050::EmergencyStop stop) {
    switch (stop) {
        case vda5050::EmergencyStop::None:   return fms::v1::EMERGENCY_STOP_NONE;
        case vda5050::EmergencyStop::Manual: return fms::v1::EMERGENCY_STOP_MANUAL;
        case vda5050::EmergencyStop::Remote: return fms::v1::EMERGENCY_STOP_REMOTE;
    }
    return fms::v1::EMERGENCY_STOP_UNSPECIFIED;
}

}  // namespace

fms::v1::ConnectionState to_proto(vda5050::ConnectionState state) {
    switch (state) {
        case vda5050::ConnectionState::Online:           return fms::v1::CONNECTION_STATE_ONLINE;
        case vda5050::ConnectionState::Offline:          return fms::v1::CONNECTION_STATE_OFFLINE;
        case vda5050::ConnectionState::Hibernating:      return fms::v1::CONNECTION_STATE_HIBERNATING;
        case vda5050::ConnectionState::ConnectionBroken: return fms::v1::CONNECTION_STATE_CONNECTION_BROKEN;
    }
    return fms::v1::CONNECTION_STATE_UNSPECIFIED;
}

std::optional<double> traffic_body_radius(const vda5050::Factsheet& factsheet) {
    const auto& physical = factsheet.physical_parameters;
    auto radius = box_radius(physical.length, physical.width);
    if (const auto& envelopes = factsheet.mobile_robot_geometry.envelopes2d) {
        for (const auto& envelope : *envelopes) {
            if (envelope.vertices.size() < 3) continue;
            for (const auto& vertex : envelope.vertices) {
                if (std::isfinite(vertex.x) && std::isfinite(vertex.y))
                    radius = std::max(radius, std::hypot(vertex.x, vertex.y));
            }
        }
    }
    if (radius <= 0 || !std::isfinite(radius)) return std::nullopt;
    // Объявленный габарит груза защищает и шаг, на котором груз ещё только поднимут.
    if (const auto& loads = factsheet.load_specification.load_sets) {
        for (const auto& load : *loads)
            radius = std::max(radius, load_radius(load.load_dimensions, load.bounding_box_reference));
    }
    return std::isfinite(radius) ? std::optional{radius} : std::nullopt;
}

void fill_observed_order(const vda5050::State& state, std::uint64_t observation_epoch,
                         fms::v1::RobotStatus& status) {
    const auto finished = [](const vda5050::ActionState& action) {
        return action.action_status == vda5050::ActionStatus::Finished ||
               action.action_status == vda5050::ActionStatus::Failed;
    };
    const auto active = [&](const vda5050::ActionState& action) {
        return !finished(action) && action.action_status != vda5050::ActionStatus::Waiting;
    };
    auto* observed = status.mutable_observed_order();
    observed->set_order_id(state.order_id);
    observed->set_update_id(state.order_update_id);
    observed->set_node_sequence(state.last_node_sequence_id);
    observed->set_idle(vda5050::is_idle(state) && std::ranges::all_of(state.instant_action_states, finished));

    auto* sample = observed->mutable_sample();
    sample->Clear();
    sample->set_header_id(state.header.header_id);
    sample->set_observation_epoch(observation_epoch);
    sample->set_new_base_request(state.new_base_request.value_or(false));
    sample->set_route_pending(!state.node_states.empty() || !state.edge_states.empty());
    sample->set_action_active(std::ranges::any_of(state.action_states, active) ||
                              std::ranges::any_of(state.instant_action_states, active) ||
                              (state.zone_action_states && std::ranges::any_of(*state.zone_action_states, active)));
    sample->set_factsheet_revision(status.factsheet_revision());
    if (status.has_factsheet_received_at())
        *sample->mutable_factsheet_received_at() = status.factsheet_received_at();
    if (const auto& velocity = state.velocity) {
        if (velocity->vx) sample->set_vx(*velocity->vx);
        if (velocity->vy) sample->set_vy(*velocity->vy);
        if (velocity->omega) sample->set_omega(*velocity->omega);
    }
    if (!state.edge_states.empty() && state.edge_states.front().released) {
        const auto& edge = state.edge_states.front();
        sample->set_next_edge_id(edge.edge_id);
        sample->set_next_edge_sequence(edge.sequence_id);
    }
}

void fill_status(const vda5050::State& state, fms::v1::RobotStatus& status) {
    status.set_operating_mode(to_proto(state.operating_mode));

    if (state.mobile_robot_position) {
        const auto& position = *state.mobile_robot_position;
        auto* pose = status.mutable_pose();
        pose->set_x(position.x);
        pose->set_y(position.y);
        pose->set_theta(position.theta);
        pose->set_map_id(position.map_id);
        status.set_localized(position.localized);
    } else {
        status.clear_pose();
        status.set_localized(false);
    }

    status.set_last_node_id(state.last_node_id);
    status.set_driving(state.driving);
    status.set_paused(state.paused.value_or(false));

    auto* power = status.mutable_power();
    power->set_state_of_charge(state.power_supply.state_of_charge);
    power->set_charging(state.power_supply.charging);
    if (state.power_supply.battery_voltage) {
        power->set_voltage(*state.power_supply.battery_voltage);
    } else {
        power->clear_voltage();
    }
    if (state.power_supply.range) {
        power->set_range(*state.power_supply.range);
    } else {
        power->clear_range();
    }

    auto* safety = status.mutable_safety();
    safety->set_emergency_stop(to_proto(state.safety_state.active_emergency_stop));
    safety->set_field_violation(state.safety_state.field_violation);

    status.clear_errors();
    for (const auto& error : state.errors) {
        auto* out = status.add_errors();
        out->set_error_type(error.error_type);
        out->set_level(to_proto(error.error_level));
        out->set_description(error.error_description.value_or(""));
        out->set_hint(error.error_hint.value_or(""));
        if (error.error_references) {
            for (const auto& reference : *error.error_references) {
                (*out->mutable_references())[reference.reference_key] = reference.reference_value;
            }
        }
    }

    copy_loads(state.loads, status);
}
