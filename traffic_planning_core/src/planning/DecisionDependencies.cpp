#include "planning/DecisionValidation.hpp"

#include <set>
#include <vector>

namespace traffic_planning_core::validation {
namespace {

using Ids = std::set<std::string>;

class Dependencies {
public:
    void link(const std::string& a, const std::string& b) {
        links_[a].insert(b);
        links_[b].insert(a);
    }

    void join(const std::vector<std::string>& group) {
        for (const auto& id : group) link(group.front(), id);
    }

    Ids connected(const std::string& id) const {
        Ids seen{id};
        std::vector<std::string> pending{id};
        while (!pending.empty()) {
            const auto links = links_.find(pending.back());
            pending.pop_back();
            if (links == links_.end()) continue;
            for (const auto& next : links->second) {
                if (seen.insert(next).second) pending.push_back(next);
            }
        }
        return seen;
    }

private:
    DecisionDependencies links_;
};

} // namespace

DecisionDependencies dependencies_for(const PlanningResult& result, bool admission) {
    Dependencies graph;
    Ids candidates;
    for (const auto& members : result.conflicts.groups) graph.join(members);
    for (const auto& group : result.proposals) {
        graph.join(group.members);
        for (const auto& [id, route] : group.routes) {
            if (!admission && !group.failure) candidates.insert(id);
            if (!route.route.schedule) continue;
            for (const auto& dependency : route.route.schedule->dependencies) graph.link(id, dependency.owner);
        }
        for (const auto& order : group.order) graph.link(order.before.robot_id, order.after.robot_id);
        for (const auto& queued : group.queue)
            graph.link(queued.first.passage.robot_id, queued.waiting.passage.robot_id);
        for (const auto& transfer : group.transfers)
            graph.link(transfer.source.passage.robot_id, transfer.through.robot_id);
        for (const auto& clearance : group.clearances)
            graph.link(clearance.waiting.passage.robot_id, clearance.blocker);
    }
    for (const auto& [id, conflict] : result.blockers) graph.link(id, conflict.owner);
    for (const auto& wait : result.waiting.dependencies) graph.link(wait.waiting.robot_id, wait.owner);
    for (const auto& clearance : result.waiting.clearances)
        graph.link(clearance.waiting.passage.robot_id, clearance.blocker);
    for (const auto& cycle : result.waiting.cycles) graph.join(cycle.members);
    for (const auto& section : result.flow.sections) {
        graph.join(section.holders);
        graph.join(section.entries);
        if (!section.holders.empty() && !section.entries.empty())
            graph.link(section.holders.front(), section.entries.front());
        for (const auto& gap : section.gaps) graph.link(gap.leader, gap.follower);
    }
    for (const auto& [id, limit] : result.flow.limits) {
        if (limit.blocker) graph.link(id, *limit.blocker);
    }
    for (const auto& plan : result.plans) {
        if (!plan.required.empty()) candidates.insert(plan.robot_id);
        if (plan.blocker) graph.link(plan.robot_id, *plan.blocker);
    }
    DecisionDependencies result_ids;
    for (const auto& id : candidates) {
        if (result_ids.contains(id)) continue;
        const auto members = graph.connected(id);
        for (const auto& member : members) {
            if (candidates.contains(member)) result_ids.emplace(member, members);
        }
    }
    return result_ids;
}

} // namespace traffic_planning_core::validation
