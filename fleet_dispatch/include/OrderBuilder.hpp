#ifndef FLEETMANAGERSYSTEM_ORDERBUILDER_H
#define FLEETMANAGERSYSTEM_ORDERBUILDER_H

#pragma once
#include <string>
#include <string_view>

#include "fms_types.pb.h"
#include "fleet_dispatch.pb.h"
#include "vda5050.hpp"

// Проверить шаг до построения order'а. Пустая строка — всё в порядке, иначе текст ошибки
// (уйдёт в INVALID_ARGUMENT).
std::string validate_exchanges(const fms::v1::Mission& mission);
std::string_view action_load_id(const fms::v1::Action& action);
std::string validate_move_step(const fms::v1::MoveStep& step);
std::string validate_action_step(const fms::v1::ActionStep& step);

// Собрать новую геометрию, сохранив выданный префикс и цель.
// order_id первой попытки позволяет сохранить невыданные pick/drop на цели.
// При ошибке result сохраняется, результат функции содержит причину.
std::string prepare_move_tail(const fms::v1::MoveStep& current,
                              const fms::dispatch::v1::RouteTail& tail,
                              std::uint32_t wanted, fms::v1::MoveStep& result,
                              std::string_view order_id = {});

// MoveStep → VDA order: маршрут по узлам и рёбрам, base и horizon по released_nodes.
// Заголовок не заполняется — это делает сессия при отправке.
vda5050::Order build_move_order(const std::string& order_id, const fms::v1::MoveStep& step);

// ExtendMission: order update того же order'а, base — до step.released_nodes узлов.
// Первый узел — последний узел прежней base (stitching, old_released - 1) со всем содержимым, как
// в первом order'е (VDA: содержимое decision point не меняется); узлы и рёбра до него не повторяются.
// sequenceId выданной части и actionId существующих действий сохраняются.
vda5050::Order build_move_update(const std::string& order_id, std::uint32_t order_update_id,
                                 const fms::v1::MoveStep& step, int old_released);

// ActionStep → VDA order из одного узла — того, где робот стоит, — с действиями на нём.
// У робота должны быть last_node_id и pose (он на графе).
vda5050::Order build_action_order(const std::string& order_id, const fms::v1::ActionStep& step,
                                  const fms::v1::RobotStatus& robot);

#endif //FLEETMANAGERSYSTEM_ORDERBUILDER_H
