#ifndef DISPATCHSERVICE_HPP
#define DISPATCHSERVICE_HPP
#pragma once

#include <agrpc/asio_grpc.hpp>
#include <boost/asio/awaitable.hpp>
#include "DatabaseWriter.hpp"
#include "FleetRegistry.hpp"
#include "fleet_dispatch.grpc.pb.h"

namespace asio = boost::asio;
namespace dv1 = fms::dispatch::v1;

class DispatchService {
public:
    explicit DispatchService(agrpc::GrpcContext& grpc_context, FleetRegistry& registry, RobotStatusHub& status_hub, MissionStatusHub& mission_hub, DatabaseWriter& database);
    grpc::Service& grpc_service();
    void start();

private:
    asio::awaitable<grpc::Status> add_robot(const dv1::AddRobotRequest& request, dv1::AddRobotResponse& response);
    asio::awaitable<grpc::Status> remove_robot(const dv1::RemoveRobotRequest& request, dv1::RemoveRobotResponse& response);
    asio::awaitable<grpc::Status> add_mission(const dv1::AddMissionRequest& request, dv1::AddMissionResponse& response,
        const dv1::MotionScope* scope = nullptr);
    asio::awaitable<grpc::Status> cancel_mission(const dv1::CancelMissionRequest& request, dv1::CancelMissionResponse& response);
    asio::awaitable<grpc::Status> extend_mission(const dv1::ExtendMissionRequest& request, dv1::ExtendMissionResponse& response,
        const dv1::MotionScope* scope = nullptr);
    asio::awaitable<grpc::Status> get_mission(const dv1::GetMissionRequest& request, dv1::GetMissionResponse& response);
    asio::awaitable<grpc::Status> pause_robot(const dv1::PauseRobotRequest& request, dv1::PauseRobotResponse& response);
    asio::awaitable<grpc::Status> resume_robot(const dv1::ResumeRobotRequest& request, dv1::ResumeRobotResponse& response);
    asio::awaitable<grpc::Status> stop_charging(const dv1::StopChargingRequest& request, dv1::StopChargingResponse& response);
    asio::awaitable<grpc::Status> initialize_position(const dv1::InitializePositionRequest& request, dv1::InitializePositionResponse& response);

    RobotSession* find_online_robot(const std::string& robot_id, grpc::Status& status);

    grpc::Status startup_gate(bool needs_clear, const std::string& motion_robot = {}) const;

    grpc::Status validate_add(const fms::v1::Mission& mission, RobotSession*& session, bool scoped);

    DatabaseWriter& database_;
    agrpc::GrpcContext& grpc_context_;
    FleetRegistry& fleet_registry_;
    RobotStatusHub& status_hub_;
    MissionStatusHub& mission_hub_;
    dv1::FleetDispatch::AsyncService service_;
};



#endif //DISPATCHSERVICE_HPP
