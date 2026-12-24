#include "missions/MissionRunner.hpp"
#include "missions/TrafficChanges.hpp"

using traffic::TrafficChanges;

// Обработчик только отмечает изменение. Проход создаёт снимок после возврата
// в io_context, когда обработчик закончит обновление данных.
bool MissionRunner::wake_traffic(Wake::Cause cause) {
    return !stopped_ && traffic_wakeup_.notify(cause, std::chrono::steady_clock::now()) &&
        traffic_timer_.cancel() != 0;
}

bool MissionRunner::paired_move(const Mission& job) const {
    if (!traffic_snapshot_ || !traffic_availability_ || job.state != "RUNNING" ||
        !job.current_step || *job.current_step < 0) return false;
    const auto step = static_cast<std::size_t>(*job.current_step);
    const auto plan = plans_.find(job.id);
    if (plan == plans_.end() || step >= plan->second.progress.size() ||
        step >= plan->second.step_attempts.size()) return false;
    const auto* robot = live_traffic_state(job.robot_id);
    const auto& p = plan->second;
    const TrafficChanges::Step current{p.status_instance, job.robot_id, job.id,
        step, p.step_attempts[step], p.progress[step], extensions_.contains(job.id)};
    return robot && current.matches(*robot, mission_stream_instance_, now_ms());
}

void MissionRunner::on_traffic_state(const fms::v1::RobotStatus* before, const fms::v1::RobotStatus& after) {
    const auto received = std::chrono::steady_clock::now();
    const auto change = TrafficChanges::robot(before, after, now_ms());
    bool cancelled = false;
    if (change == TrafficChanges::Robot::Context) {
        cancelled = wake_traffic(Wake::Cause::Context);
    } else if (change == TrafficChanges::Robot::Move) {
        const auto* job = missions_.find(after.mission_id());
        if (job && job->robot_id == after.robot_id() && paired_move(*job))
            cancelled = wake_traffic(Wake::Cause::State);
    }
    pass_trace_.robot(after, cancelled, received);
}
