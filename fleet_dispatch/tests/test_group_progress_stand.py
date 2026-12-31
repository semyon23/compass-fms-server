"""Complete four missions sharing intersecting routes and one service node."""

import os
from contextlib import ExitStack

import pytest
import yaml

import fms_types_pb2 as fms
from test_deadlock_stand import released
from test_intersection_order_stand import map_layout
from test_junction_passage_stand import event
from test_move_restart_stand import wait
from test_shared_service_stop_stand import check_one_action, mission, robot_at, task, waiting_at
from test_sipp_detour_stand import SippStand


pytestmark = pytest.mark.skipif(os.getenv("GROUP_PROGRESS_STAND") != "1",
                                reason="isolated group progress stand")

POINTS = {"A": (1, 6), "J": (4, 6), "B": (4, 3), "X": (6, 6),
          "E": (6, 9), "M": (8, 6), "K": (10, 6), "C": (10, 9),
          "T": (10, 12), "N": (12, 6), "L": (14, 6), "D": (14, 9),
          "F": (14, 12), "R": (16, 6), "S": (18, 6), "P": (20, 6),
          "G": (18, 9), "Q": (21, 12)}
# Дальний объезд сохраняет выезд к станции, когда робот ждёт в R.
# Действующие заказы в этом тесте идут по короткому пути L–R–S.
ROADS = ("AJ", "BJ", "JX", "XE", "XM", "MK", "KC", "CT", "KN", "NL",
         "LD", "DF", "LR", "RS", "SP", "SG", "LQ", "QS")
PARK, VISIT, INBOUND, CROSS = "park", "visit", "inbound", "cross"


def add_robot(s, robot, serial, at):
    cfg = yaml.safe_load((s.tmp / "simulator.yaml").read_text())
    cfg["mqtt"]["client_id"] = f"group-progress-{serial}"
    cfg["robots"][0]["serial_number"] = str(serial)
    path = s.tmp / f"simulator-{serial}.yaml"
    path.write_text(yaml.safe_dump(cfg))

    s.launch(f"simulator-{serial}", [s.build / "robot_simulation/robot_simulation"], profile=path)
    s.wire.sub.clear()
    rc, _ = s.wire.client.subscribe(f"amr/v3/ktc/amr{serial}/#", qos=1)
    assert rc == 0 and s.wire.sub.wait(5)
    reply = s.http("POST", "/api/fms/robots",
                   dict(id=robot, manufacturer="ktc", serialNumber=f"amr{serial}"))
    assert reply[0] == 201, reply
    wait(lambda: (r := s.status(robot)) and r.connection == fms.CONNECTION_STATE_ONLINE,
         f"{robot} online", 25)
    s.place(robot, at)


def grant(s, mid, step, node):
    return event(s.events(), "order", f"{mid}-s{step}", lambda m: node in released(m))


def arrive(s, mid, step, node):
    return event(s.events(), "state", f"{mid}-s{step}", lambda m: m["lastNodeId"] == node)


@pytest.mark.parametrize("blocked", [False, True], ids=["clear", "occupied-exit"])
def test_shared_station_can_wait_while_the_group_makes_progress(blocked, tmp_path):
    with ExitStack() as stack:
        s = SippStand(stack, tmp_path, max_state_interval_ms=30_000)
        s.prepare(lead_start="A", peer_start="B", layout=map_layout(POINTS, ROADS, 460, 300))
        add_robot(s, "E", 103, "C")
        add_robot(s, "F", 104, "D")
        # M holds both directions while the four initial orders are confirmed.
        add_robot(s, "G", 105, "M")
        wait(lambda: robot_at(s, "G", "M", idle=True), "blocker is visible to FMS")
        s.mark = s.wire.mark()
        mission(s, PARK, "A", [task("A", "pick", PARK), task("P", "drop", PARK)], "HIGH")
        mission(s, VISIT, "D", [task("P", "pick", VISIT), task("F", "drop", VISIT)])
        mission(s, INBOUND, "E", [task("B", "pick", INBOUND), task("E", "drop", INBOUND)])
        mission(s, CROSS, "F", [task("T", "pick", CROSS), task("C", "drop", CROSS)])
        for mid, step, node in ((PARK, 1, "A"), (VISIT, 0, "B"), (INBOUND, 0, "C"), (CROSS, 0, "D")):
            waiting_at(s, mid, step, node)

        if blocked:
            # Leave the strip free and park on its only usable exit.
            s.place("G", "R")
            wait(lambda: robot_at(s, "G", "R", idle=True), "R is occupied")
            wait(lambda: f"mission {VISIT}: node R is reserved" in
                 (tmp_path / "control.log").read_text(), "FMS checked the occupied exit")
            s.broker_barrier()
            assert grant(s, VISIT, 0, "J") is None
            assert grant(s, PARK, 1, "J") is None
            assert grant(s, INBOUND, 0, "K") is None

        # No operator input is needed from this point on.
        s.place("G", "G")
        first, order = wait(lambda: grant(s, VISIT, 0, "R"), "visitor clears the opposing strip", 30)
        assert released(order) == list("BJXMKNLR")
        assert not any(n["released"] for n in order["nodes"] if n["nodeId"] == "P")
        wait(lambda: all(s.sealed(mid) for mid in (PARK, VISIT, INBOUND, CROSS)),
             "all four original missions completed", 160)
        s.broker_barrier()
        assert first < arrive(s, VISIT, 0, "L")[0] < grant(s, CROSS, 0, "L")[0]
        assert arrive(s, VISIT, 0, "N")[0] < grant(s, INBOUND, 0, "K")[0]
        assert arrive(s, INBOUND, 0, "M")[0] < grant(s, CROSS, 0, "C")[0]
        assert arrive(s, CROSS, 0, "L")[0] < grant(s, VISIT, 0, "P")[0]
        assert arrive(s, VISIT, 1, "R")[0] < grant(s, PARK, 1, "P")[0]
        events = s.events()
        for mid in (PARK, VISIT, INBOUND, CROSS):
            check_one_action(events, mid, 0, "pick")
            check_one_action(events, mid, 1, "drop")
