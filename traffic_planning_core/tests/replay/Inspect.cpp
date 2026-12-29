#include "Warehouse.hpp"

#include <algorithm>
#include <charconv>
#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace traffic_planning_core::replay {
namespace {

int positive(std::string_view text, int limit) {
    int value{};
    const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), value);
    if (error != std::errc{} || end != text.data() + text.size() || value < 1 || value > limit) {
        throw std::invalid_argument("Expected an integer between 1 and " + std::to_string(limit));
    }
    return value;
}

// Публикации MQTT после решения служат только для сравнения и не попадают в restore().
std::string_view historical_order(std::string_view name) {
    if (name == "A-194") return "97  #6  n055 > n005 > n004";
    if (name == "A-195") return "99  #11 n054 > n021 > n053 > n067";
    if (name == "A-502") return "199 #11 n018 > n007 > n047";
    if (name == "A-503") return "202 #7  n044 > n006 > n043";
    if (name == "A-504") return "203 #3  n050 > n008 > n070 > n058";
    if (name == "B41-918") return "282 #7  n058 > n070 > n008 > n050 > n007 > n018 > n006 > n044";
    if (name == "B41-919") return "285 #11 n071 > n009 > n060";
    throw std::logic_error("Missing archived order");
}

void print_group(const GroupProposal& group) {
    std::cout << "  PBS branches=" << group.branches << " limited=" << group.limited
              << " routes=" << group.routes.size();
    if (!group.routes.empty()) std::cout << " loss_ms=" << group.cost.total_loss.count();
    std::cout << '\n';
    for (const auto& [robot, candidate] : group.routes) {
        std::cout << "    " << robot << " length_m=" << candidate.route.length_m
                  << " free_ms=" << candidate.free_travel.count() << " loss_ms=" << candidate.loss.count();
        if (candidate.route.schedule) std::cout << " wait_ms=" << candidate.route.schedule->waiting.count();
        std::cout << '\n';
    }
}

void print(const Frame& frame, const PlanningResult& result, const PlanningEnvironment& environment) {
    std::cout << "  archive mqtt.tsv:" << historical_order(frame.name) << '\n';
    std::cout << "  review_in_ms=" << (result.review_at - result.now).count() << '\n';
    for (const auto& group : result.proposals) print_group(group);
    for (const auto& plan : result.plans) {
        const auto found = std::ranges::find(frame.robots, plan.robot_id, &Trace::robot);
        if (found == frame.robots.end()) throw std::logic_error("Unknown robot in plan");
        const auto& input = *found;
        std::cout << "  " << plan.robot_id << " #" << input.mission;
        if (input.state_line) std::cout << " state=" << input.state_line << " age_ms=" << input.age_ms;
        else std::cout << " state=missing";
        if (input.request_line) std::cout << " control=" << input.request_line << " goal=" << input.nodes.back();
        std::cout << " now=" << input.nodes.at(input.reached)
                  << " base=" << input.nodes.at(plan.previous_end) << " held=" << input.nodes.at(input.held)
                  << " " << decision_name(plan.decision) << " " << reason_name(plan.reason)
                  << " blocker=" << plan.blocker.value_or("-") << " rights=" << plan.required.size()
                  << " new=";
        for (auto i = plan.previous_end; i < plan.base_end; ++i) {
            if (i > plan.previous_end) std::cout << ",";
            std::cout << environment.network().edges.at(plan.edges.at(i)).edge.to;
        }
        if (plan.required.empty()) std::cout << "-";
        if (!plan.required.empty() && plan.base_end < plan.edges.size()) {
            std::cout << " forecast=";
            for (auto i = plan.base_end; i < plan.edges.size(); ++i) {
                if (i > plan.base_end) std::cout << ",";
                std::cout << environment.network().edges.at(plan.edges.at(i)).edge.to;
            }
        }
        std::cout << '\n';
    }
}

void inspect(const PlanningEnvironment& environment, const Frame& frame, int runs, Milliseconds age,
             std::size_t branches) {
    const auto snapshot = restore(frame, age);
    std::cout << frame.name << " max_age_ms=" << age.count() << " max_branches=" << branches << '\n';
    const auto initial = calculate(environment, snapshot, branches);
    if (!initial) throw std::runtime_error("Planning error " + std::to_string(static_cast<int>(initial.error())));
    print(frame, *initial, environment);
    std::vector<double> samples;
    for (int i = 0; i < runs; ++i) {
        const auto start = std::chrono::steady_clock::now();
        const auto result = calculate(environment, snapshot, branches);
        const auto elapsed = std::chrono::steady_clock::now() - start;
        if (!result || result->plans != initial->plans || result->reservations != initial->reservations ||
            result->proposals != initial->proposals) throw std::runtime_error("Non-repeatable calculation");
        samples.push_back(std::chrono::duration<double, std::milli>(elapsed).count());
    }
    std::ranges::sort(samples);
    std::cout << std::fixed << std::setprecision(3) << "  plan_ms n=" << runs << " p50=" << samples[(runs - 1) / 2]
              << " p95=" << samples[(runs * 95 - 1) / 100] << " max=" << samples.back() << '\n';
}

} // namespace
} // namespace traffic_planning_core::replay

int main(int argc, char** argv) try {
    using namespace traffic_planning_core;
    using namespace traffic_planning_core::replay;
    const std::string_view name = argc > 1 ? argv[1] : "all";
    if (argc > 5 || (name != "all" && std::ranges::find(frames(), name, &Frame::name) == frames().end())) {
        std::cerr << "Usage: traffic_planning_core_replay [all|A-194|A-195|A-502|A-503|A-504|B41-918|B41-919]"
                     " [runs=1] [max_age_ms=500] [max_branches=" << default_branches << "]\n";
        return 2;
    }
    const auto runs = argc > 2 ? positive(argv[2], 10000) : 1;
    const Milliseconds age{argc > 3 ? positive(argv[3], 60000) : 500};
    const std::size_t branches = argc > 4 ? positive(argv[4], 10000) : default_branches;
    std::cout << std::fixed << std::setprecision(3);
    std::cout << "Warehouse v10 | independent snapshots | experimental assumptions | no dispatch\n";
    const auto environment = prepare_warehouse();
    for (const auto& frame : frames()) {
        if (name == "all" || frame.name == name) inspect(environment, frame, runs, age, branches);
    }
} catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
}
