#include "missions/grants/JointStart.hpp"
#include "fleet/Availability.hpp"
#include "missions/RecoveryAssessment.hpp"

namespace traffic {

bool awaiting_joint_start(const Graph& graph, const std::string& mission, std::size_t step,
                          const fms::v1::MoveProgress& progress, const fms::v1::RobotStatus& state) {
    if (progress.revision() || progress.confirmed_revision() || !progress.update_rejected().empty() ||
        progress.released_nodes() != 1 || progress.last_node_index() || progress.total_nodes() <= 1 ||
        !stopped_on_node(state, graph, progress.last_node_id())) return false;

    // State может прийти раньше статуса шага. Ждём второй источник,
    // но не считаем эту проверку подтверждением готовности к движению.
    if (!progress.waiting_for_release() &&
        recovery_assessment::matches_move(state, mission, step, progress)) return true;

    const auto& order = state.observed_order();
    if (step) return order.order_id() == mission + "-s" + std::to_string(step - 1);

    // Между миссиями диспетчер уже знает старт, а State ещё содержит
    // завершённый заказ. Чужой действующий заказ не даёт основания ждать.
    return state.has_observed_order() && order.idle() && !order.order_id().empty() &&
           order.order_id() != mission + "-s0";
}

} // namespace traffic
