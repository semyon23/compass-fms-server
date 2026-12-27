# Попутное движение

Модуль сравнивает ожидание, подъезд за ведущим и объезд. Ведущий занимает участок, который нужен следующему роботу. Решение модуля не изменяет выданную `base`.

| Кто отвечает | Вход | Результат | Проверка Catch2 |
|---|---|---|---|
| [FollowingQueue::inspect](FollowingQueue.hpp) | Путь, фактические позиции, резервы, состояние команд | Цепочка роботов, направление, состояние выезда | [following-queue](../../unit_tests/test_following_queue.cpp) |
| [RouteRequest::before_turn](RouteRequest.hpp) | Исходный путь, объезд, ближайший робот, встречные заявки | Причина повторно проверить путь перед разворотом | [route-request](../../unit_tests/test_route_request.cpp) |
| [FollowingReview::choose](FollowingReview.hpp) | Цепочка, стоимость путей, допустимые остановки, прежний срок | Действие, адресат, срок и число рёбер | [following-results](../../unit_tests/test_following_results.cpp), [following-boundary](../../unit_tests/test_following_boundary.cpp) |
| [FollowingOrder::compare](FollowingOrder.hpp) | Порядок проезда, выезд лидера и оставшаяся группа | Сравнение очереди, попутного проезда и объезда | [following-order](../../unit_tests/test_following_order.cpp) |
| [FollowingRelease::propose](FollowingRelease.hpp) | Путь, ведущий, резервы, проверка остановки и встречного движения | Допустимый участок для подъезда | [following-release](../../unit_tests/test_following_queue.cpp) |

[FollowingDecision.cpp](../FollowingDecision.cpp) связывает проверки с планом миссии. Вызовы зависят от ситуации. Например, `before_turn` нужен при выборе разворота. [BaseManager](../BaseManager.hpp) отвечает за резерв. Истечение срока ожидания не подтверждает освобождение участка.
