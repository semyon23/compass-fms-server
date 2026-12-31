
#include "../include/GrpcServer.hpp"
#include <grpcpp/ext/proto_server_reflection_plugin.h>
#include <grpcpp/health_check_service_interface.h>
#include <stdexcept>
#include "spdlog/spdlog.h"

GrpcServer::GrpcServer(std::string address) : address_(std::move(address)) {
    grpc::EnableDefaultHealthCheckService(true);
    grpc::reflection::InitProtoReflectionServerBuilderPlugin();
    builder_.emplace();
    builder_->AddListeningPort(address_, grpc::InsecureServerCredentials());

    builder_->SetMaxReceiveMessageSize(32 * 1024 * 1024);
}

std::unique_ptr<grpc::ServerCompletionQueue> GrpcServer::add_completion_queue() {
    return builder_->AddCompletionQueue();
}

void GrpcServer::add_service(grpc::Service& service) {
    builder_->RegisterService(&service);
}

void GrpcServer::start() {
    server_ = builder_->BuildAndStart();
    if (!server_) {
        throw std::runtime_error("gRPC server failed to start on " + address_);
    }
    set_serving(false);   // готов станет, когда DispatchApp всё восстановит
    spdlog::info("[grpc_server] listening on {}", address_);
}

void GrpcServer::set_serving(bool serving, const std::string& service) {
    auto* health = server_->GetHealthCheckService();
    health->SetServingStatus(service, serving);
}

void GrpcServer::shutdown() {
    set_serving(false);
    shutdown_thread_ = std::thread([this] {
        server_->Shutdown(std::chrono::system_clock::now() + std::chrono::seconds(2));
        spdlog::info("[grpc_server] stopped");
    });
}

void GrpcServer::destroy() {
    if (shutdown_thread_.joinable()) {
        shutdown_thread_.join();
    }
    server_.reset();
}
