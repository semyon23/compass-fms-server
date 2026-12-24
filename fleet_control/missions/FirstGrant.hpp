#pragma once

#include "missions/TurnPass.hpp"

// Данные одной заявки до общей очереди. Резерв читаем заново после каждой выдачи.
struct MissionRunner::FirstGrant {
    const TurnPass& pass;
    const Graph& graph;
    const traffic::TimedDetourPlanner& planner;
    const GrantCandidate& candidate;
    const traffic::ProtectedRoute& current;
    traffic::IssuedDepartures issued;
    traffic::GrantTime started;
};

struct MissionRunner::Crossing {
    const FirstGrant& request;
    const RequestIndex& requests;
    std::size_t self;
    traffic::passage::Approach approach;
    traffic::IntersectionApproach route;
    const GrantCandidate* distant;
    std::string_view linked_peer;
    const traffic::ProtectedRoute& wanted;
    bool at_entry;
    bool in_group;
    bool at_boundary;
    bool detour;
};
