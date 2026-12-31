"""Use confirmed future releases in control, with real simulator telemetry."""

import json
import os
import signal
from contextlib import ExitStack

import pytest
import yaml

import fleet_database_pb2 as db
import fms_types_pb2 as fms
from test_move_restart_stand import wait
from test_sipp_detour_stand import SippStand


pytestmark = pytest.mark.skipif(os.getenv("MULTI_RELEASE_FORECAST_STAND") != "1",
                                reason="isolated traffic forecast stand")
POINTS = {"B": (1, 5), "X": (4, 5), "C": (8, 5),
          "P": (4, 1), "Y": (4, 12), "W": (4, 16), "E": (8, 16)}
EDGES = ["BX", "XB", "XC", "CX", "PX", "XP", "XY", "YX",
         "BW", "WB", "WC", "CW", "EC", "CE"]
PEER = "multi-release-peer"
LEAD = "multi-release-lead"


def outgoing_from_p(s):
    s.trip(PEER, "D", "Y")
    s.state("D", PEER, lambda state: state["orderUpdateId"] == 1
            and state["lastNodeId"] == "P" and state["driving"]
            and 1.8 < state["mobileRobotPosition"]["y"] < 3.,
            "D is on P–X with X–Y already released")
    wait(lambda: s.remaining(PEER, "mission_stream") == ["P", "X", "Y"],
         "control sees both confirmed edges", 2)


def test_sipp_waits_for_a_future_junction(tmp_path):
    with ExitStack() as stack:
        s = SippStand(stack, tmp_path)
        s.prepare((POINTS, EDGES), peer_start="P", lead_start="B")
        outgoing_from_p(s)
        # Удерживаем момент до X. Прогноз только одного ребра в этот момент
        # оставит X занятым без срока и заставит A сразу взять длинный объезд.
        os.killpg(s.peer.pid, signal.SIGSTOP)
        try:
            peer = s.status("D")
            assert peer.last_node_id == "P" and peer.driving
            s.trip(LEAD, "A", "C")

            def waiting():
                assert all(json.loads(raw)["orderUpdateId"] == 0 for raw in s.orders("A", LEAD))
                return any(f"mission {LEAD}:" in line and "SIPP waits for confirmed release" in line
                           for line in (tmp_path / "control.log").read_text().splitlines())

            wait(waiting, "SIPP chose to wait while D is still on P–X", 1.8)
        finally:
            os.killpg(s.peer.pid, signal.SIGCONT)

        s.arrived("A", LEAD, "C")
        wait(lambda: s.sealed(LEAD), "A completed the original mission", 25)
        s.broker_barrier()
        events = s.events()
        releases = [(i, message) for i, (kind, message) in enumerate(events)
                    if kind == "order" and message["orderId"] == LEAD + "-s0"
                    and message["orderUpdateId"] > 0]
        ((issued, order),) = releases
        assert [node["nodeId"] for node in order["nodes"] if node["released"]] == ["B", "X", "C"]
        departed = next(i for i, (kind, message) in enumerate(events) if kind == "state"
                        and message["orderId"] == PEER + "-s0" and message["lastNodeId"] == "Y")
        assert departed < issued


def add_free_robot(s, *, robot="E", serial=103, at="E"):
    cfg = yaml.safe_load((s.tmp / "simulator.yaml").read_text())
    label = "third" if serial == 103 else str(serial)
    cfg["mqtt"]["client_id"] = f"forecast-{label}"
    cfg["robots"][0]["serial_number"] = str(serial)
    path = s.tmp / f"simulator-{label}.yaml"
    path.write_text(yaml.safe_dump(cfg))

    s.launch(f"simulator-{label}", [s.build / "robot_simulation/robot_simulation"], profile=path)
    reply = s.http("POST", "/api/fms/robots",
                   dict(id=robot, manufacturer="ktc", serialNumber=f"amr{serial}"))
    assert reply[0] == 201, reply
    wait(lambda: (r := s.status(robot)) and r.connection == fms.CONNECTION_STATE_ONLINE,
         f"{robot} online", 25)
    s.place(robot, at)


@pytest.mark.parametrize("moving", [True, False], ids=["delayed-shortcut", "clear-shortcut"])
def test_automatic_assignment_uses_traffic_time(moving, tmp_path):
    with ExitStack() as stack:
        s = SippStand(stack, tmp_path)
        s.prepare((POINTS, EDGES), peer_start="P" if moving else "Y", lead_start="B")
        add_free_robot(s)
        if moving:
            outgoing_from_p(s)

        # У A 7 м через X, у E 11 м по свободному пути. Во время P–X
        # ожидание выезда D из X делает E быстрее. При свободном X побеждает A.
        reply = s.http("POST", "/api/fms/missions",
                       dict(id=LEAD, name=LEAD, mapId="map_1", steps=[{"nodeId": "C"}]))
        assert reply[0] == 201, reply
        wait(lambda: s.sealed(LEAD), "auto-assigned mission completed", 55)
        record = s.storage.GetMission(db.GetMissionRequest(mission_id=LEAD), timeout=3).mission
        assert record.robot_id == ("E" if moving else "A")
