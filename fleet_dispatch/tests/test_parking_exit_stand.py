"""Keep a departure from an already granted intermediate destination."""

import json
import os
import threading
from contextlib import ExitStack

import grpc
import pytest

import fleet_database_pb2 as db
from test_control_checkpoint_stand import Proxy
from test_deadlock_stand import create, released
from test_move_restart_stand import wait
from test_multi_release_forecast_stand import add_free_robot
from test_sipp_detour_stand import SippStand


pytestmark = pytest.mark.skipif(os.getenv("PARKING_EXIT_STAND") != "1",
                                reason="isolated parking exit stand")
LEAD, PARK = "parking-lead", "parking-terminal"
WAIT = "passing-approach"


def layout(*, intermediate_stop=False):
    points = {"S": (1, 4), "L": (14, 4), "X": (17, 4), "G": (20, 4),
              "P": (16, 8), "J": (19, 8), "T": (16, 11), "E": (23, 4)}
    roads = ("SL", "LX", "XG", "LP", "PJ", "JG", "TP", "GE")
    if intermediate_stop:
        # У A есть два пути из L к G. T–P длиннее окна выдачи, поэтому
        # робот D с целью Y может получить P как промежуточную границу.
        points.update(L=(17, 4), X=(20, 4), G=(23, 4), P=(18, 8),
                      Y=(20, 8), J=(22, 8), T=(1, 14), E=(26, 4))
        roads = ("SL", "LX", "XG", "LP", "PY", "YJ", "JG", "TP", "GE")
    return dict(id="map_1", name="Parking exit", width=550, height=300,
                meta={"resolution": .05, "origin": [0, 0, 0]},
                waypoints=[dict(id=node, u=round(x / .05), v=300 - round(y / .05))
                           for node, (x, y) in points.items()],
                edges=[dict(id=e, **{"from": e[0], "to": e[1]})
                       for road in roads for e in (road, road[::-1])],
                stations=[], zones=[], assignedRobots=[])


class ParkingAck(Proxy):
    def __init__(self, stack, upstream):
        self.armed = None
        self.whole_step = False
        self.committed = threading.Event()
        self.release = threading.Event()
        super().__init__(stack, upstream)
        stack.callback(self.release.set)

    def service(self, details):
        handler = super().service(details)
        if not details.method.endswith("/PutControlCommand"):
            return handler

        def unary(raw, context):
            command = db.PutControlCommandRequest.FromString(raw).command
            reply = handler.unary_unary(raw, context)
            if (command.mission_id == self.armed and
                    command.kind == db.CONTROL_COMMAND_KIND_EXTEND_MISSION):
                if self.whole_step:
                    snap = json.loads(command.recovery_json)
                    step = int(command.move_node_id[1:])
                    if len(snap["protectedBase"]["nodes"]) < len(snap["routes"][step]):
                        return reply
                self.armed = None
                self.committed.set()
                while not self.release.wait(.02):
                    if not context.is_active():
                        context.abort(grpc.StatusCode.CANCELLED, "parking ACK hold expired")
            return reply

        return grpc.unary_unary_rpc_method_handler(unary)


class ParkingStand(SippStand):
    def control(self):
        self.parking_ack = ParkingAck(self.stack, self.dbaddr)
        self.ctl = self.launch("control", ["stdbuf", "-oL", self.build / "fleet_control/fleet_control"],
                               database=f"127.0.0.1:{self.parking_ack.port}",
                               dispatch=self.fdaddr, http=self.ctladdr)
        wait(lambda: self.http("GET", "/api/health")[0] == 200, "control HTTP", 25)


def grant(stand, mid, step, node):
    return next((i + 1 for i, (kind, msg) in enumerate(stand.events())
                 if kind == "order" and msg["orderId"] == f"{mid}-s{step}" and node in released(msg)), None)


def parked_denial(stand):
    return ("parking at P would close the exit from L to G for mission " + LEAD
            in (stand.tmp / "control.log").read_text())


@pytest.mark.parametrize("case", ["occupied", "free", "after-journal"])
def test_parking_exit(case, tmp_path):
    with ExitStack() as stack:
        stand = ParkingStand(stack, tmp_path)
        stand.prepare(lead_start="S", peer_start="T", layout=layout())
        add_free_robot(stand)
        if case == "occupied":
            stand.place("E", "X")

        create(stand, LEAD, "A", "L", "G")
        wait(lambda: grant(stand, LEAD, 0, "L"), "A has permission to arrive at L")
        if case == "after-journal":
            stand.parking_ack.armed = PARK
        stand.trip(PARK, "D", "P")

        if case == "after-journal":
            # На первой проверке X свободен. Перекрываем X между COMMIT
            # и отправкой парковки. D должен дождаться повторного освобождения.
            try:
                assert stand.parking_ack.committed.wait(10), "the parking grant was not journaled"
                stand.place("E", "X")
                stand.broker_barrier()
            finally:
                stand.parking_ack.release.set()
            wait(lambda: parked_denial(stand), "parking was rechecked after journal ACK", 6)
            stand.broker_barrier()
            assert not grant(stand, PARK, 0, "P")
            stand.place("E", "E")

        if case == "occupied":
            wait(lambda: parked_denial(stand), "protection starts while A is approaching L")
            stand.broker_barrier()
            assert not grant(stand, PARK, 0, "P")
            stand.wire.state(stand.mark, lambda st: st["orderId"] == LEAD + "-s1"
                             and st["lastNodeId"] == "J", "A clears P via J", timeout=40)

        wait(lambda: stand.sealed(LEAD) and stand.sealed(PARK), "both missions completed", 55)
        stand.broker_barrier()
        parking_order = grant(stand, PARK, 0, "P")
        assert parking_order is not None
        if case == "occupied":
            clear = next(i + 1 for i, (kind, msg) in enumerate(stand.events())
                         if kind == "state" and msg["orderId"] == LEAD + "-s1" and msg["lastNodeId"] == "J")
            assert clear < parking_order
        elif case == "free":
            assert parking_order < grant(stand, LEAD, 1, "X")
        stand.check_grants("D", PARK, ["T", "P"])


@pytest.mark.parametrize("case", ["last-exit", "alternate-exit", "after-journal"])
def test_intermediate_stop_preserves_exit(case, tmp_path):
    with ExitStack() as stack:
        stand = ParkingStand(stack, tmp_path)
        stand.prepare(lead_start="S", peer_start="T", layout=layout(intermediate_stop=True))
        add_free_robot(stand)
        if case == "last-exit":
            stand.place("E", "X")

        create(stand, LEAD, "A", "L", "G")
        wait(lambda: grant(stand, LEAD, 0, "L"), "A has permission to arrive at L")
        if case == "after-journal":
            stand.parking_ack.armed = WAIT
        create(stand, WAIT, "D", "T", "Y")
        wait(lambda: grant(stand, WAIT, 1, "T"), "D requests its second step from T")

        refusal = f"mission {WAIT}: waiting at P would close the exit from L to G for mission {LEAD}"
        if case == "after-journal":
            # Граница P уже записана, но MQTT-выдачу ещё можно удержать.
            try:
                assert stand.parking_ack.committed.wait(10), "the approach was not journaled"
                stand.place("E", "X")
                stand.broker_barrier()
            finally:
                stand.parking_ack.release.set()
            wait(lambda: refusal in (tmp_path / "control.log").read_text(), "P was rechecked after journal ACK", 6)
            stand.broker_barrier()
            assert not grant(stand, WAIT, 1, "P")
            stand.place("E", "E")

        if case == "last-exit":
            # До входа A в L проезд T–P свободен, но остановка в P оставит
            # A без выезда. D ждёт в T, пока A подтвердит проезд за P.
            wait(lambda: refusal in (tmp_path / "control.log").read_text(), "D is held before P", 12)
            stand.broker_barrier()
            assert not grant(stand, WAIT, 1, "P")
            stand.wire.state(stand.mark, lambda st: st["orderId"] == LEAD + "-s1"
                             and st["lastNodeId"] == "Y", "A clears P via Y", timeout=50)

        wait(lambda: stand.sealed(LEAD) and stand.sealed(WAIT), "both original missions completed", 65)
        stand.broker_barrier()
        enter_p = grant(stand, WAIT, 1, "P")
        assert enter_p is not None
        if case == "last-exit":
            clear_p = next(i + 1 for i, (kind, msg) in enumerate(stand.events())
                           if kind == "state" and msg["orderId"] == LEAD + "-s1" and msg["lastNodeId"] == "Y")
            assert clear_p < enter_p
        elif case == "alternate-exit":
            direct = grant(stand, LEAD, 1, "X")
            assert direct is not None and enter_p < direct
            kind, approach = stand.events()[enter_p - 1]
            assert kind == "order" and released(approach) == ["T", "P"]
