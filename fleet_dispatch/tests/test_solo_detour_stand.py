"""Automatic detour through control, with real dispatch, robots, MQTT and PostgreSQL."""
import json
import os
import threading
import time
from contextlib import ExitStack

import grpc
import pytest

import fleet_database_pb2 as db
import fleet_dispatch_pb2 as dp
import fms_types_pb2 as fms
from test_control_checkpoint_stand import MID, Proxy, Stand
from test_independent_motion_stand import MotionStand
from test_move_restart_stand import wait


pytestmark = pytest.mark.skipif(os.getenv("SOLO_DETOUR_STAND") != "1", reason="private WSL detour stand")
OID = MID + "-s1"


class DetourProxy(Proxy):
    def __init__(self, stack, upstream):
        self.hold_ack = False
        self.lose_reply = False
        self.committed = threading.Event()
        self.release_ack = threading.Event()
        super().__init__(stack, upstream)
        stack.callback(self.release_ack.set)

    def service(self, details):
        handler = super().service(details)
        name = details.method.rsplit("/", 1)[-1]
        if name not in {"PutControlCommand", "ExtendMission"}:
            return handler

        def unary(raw, context):
            if name == "PutControlCommand":
                row = db.PutControlCommandRequest.FromString(raw).command
                is_tail = (row.kind == db.CONTROL_COMMAND_KIND_EXTEND_MISSION and
                           dp.ExtendMissionRequest.FromString(row.request_proto).HasField("replace_tail"))
                response = handler.unary_unary(raw, context)
                if is_tail and self.hold_ack:
                    self.committed.set()
                    # Postgres уже записал команду. Control ещё ждёт подтверждения.
                    while not self.release_ack.wait(.02):
                        if not context.is_active():
                            context.abort(grpc.StatusCode.CANCELLED, "held journal acknowledgement")
                    if context.is_active():
                        self.hit("tail ACK")
                return response

            request = dp.ExtendMissionRequest.FromString(raw)
            if request.HasField("replace_tail"):
                self.hit("tail RPC")
            response = handler.unary_unary(raw, context)
            if request.HasField("replace_tail") and self.lose_reply:
                self.lose_reply = False
                self.hit("lost tail reply")
                context.abort(grpc.StatusCode.UNAVAILABLE, "detour sent, reply lost")
            return response

        return grpc.unary_unary_rpc_method_handler(unary)


class DetourStand(MotionStand):
    def control(self):
        self.dbproxy = DetourProxy(self.stack, self.dbaddr)
        self.fdproxy = DetourProxy(self.stack, self.fdaddr)
        Stand.control(self)

    def prepare_detour(self, case):
        import yaml

        peers = [("blocker", "102", "X")]
        if case != "free":
            peers.append(("extra", "103", "D" if case == "blocked" else "P"))
        for robot, suffix, _ in peers:
            cfg = yaml.safe_load((self.tmp / "simulator.yaml").read_text())
            cfg["mqtt"]["client_id"] = "detour-" + suffix
            cfg["robots"][0]["serial_number"] = suffix
            path = self.tmp / f"simulator-{robot}.yaml"
            path.write_text(yaml.safe_dump(cfg))

            self.launch(f"simulator-{robot}", [self.build / "robot_simulation/robot_simulation"], profile=path)

        self.wire.client.on_message = lambda c, u, m: None if m.dup else self.wire.message(c, u, m)
        points = [("A", 1., 2.5), ("B", 4., 2.5), ("X", 8., 2.5), ("C", 16., 2.5),
                  ("D", 8., 5.5), ("P", 4., 7.5)]
        roads = ["AB", "BA", "BX", "XB", "XC", "CX", "BD", "DB", "DC", "CD", "DP", "PD"]
        layout = dict(id="map_1", name="Single detour", width=400, height=180,
                      meta={"resolution": .05, "origin": [0, 0, 0]},
                      waypoints=[dict(id=id_, u=round(x / .05), v=180 - round(y / .05))
                                 for id_, x, y in points],
                      edges=[{"id": e, "from": e[0], "to": e[1]} for e in roads],
                      stations=[], zones=[], assignedRobots=[])

        def save_map():
            code, body = self.http("POST", "/api/fms/maps", layout)
            if code == 503:
                return False
            assert code == 201, (code, body)
            return True

        wait(save_map, "detour map saved")
        for robot, suffix, start in [("A", "101", "A"), *peers]:
            reply = self.http("POST", "/api/fms/robots", dict(
                id=robot, manufacturer="ktc", serialNumber="amr" + suffix))
            assert reply[0] == 201, reply
            wait(lambda: (r := self.status(robot)) and r.connection == fms.CONNECTION_STATE_ONLINE,
                 f"{robot} online", 25)
            self.place(robot, start)
        self.mark = self.wire.mark()

    def place(self, robot, node):
        reply = self.http("POST", f"/api/fms/robots/{robot}/position", dict(mapId="map_1", nodeId=node))
        assert reply[0] == 202, reply
        wait(lambda: (r := self.status(robot)) and r.last_node_id == node and
             r.HasField("observed_order") and r.observed_order.idle, f"{robot} localized at {node}", 25)

    def step_orders(self):
        orders = (json.loads(raw) for raw in self.wire.raw("order", self.mark))
        return [order for order in orders if order["orderId"] == OID]

    def second_step_route(self):
        code, body = self.http("GET", "/api/fms/routes?mapId=map_1")
        if code == 200:
            return next((r for r in body["items"] if r["missionId"] == MID and r["stepIndex"] == 1), None)

    def still_waiting(self, seconds):
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            assert [o["orderUpdateId"] for o in self.step_orders()] == [0]
            r = self.status("A")
            assert r.last_node_id == "B" and not r.driving, r
            time.sleep(.15)


@pytest.mark.parametrize("case", ["free", "blocked", "recheck_after_ack"])
def test_solo_detour(case, tmp_path):
    with ExitStack() as stack:
        s = DetourStand(stack, tmp_path)
        s.prepare_detour(case)
        s.dbproxy.hold_ack = case == "recheck_after_ack"
        s.fdproxy.lose_reply = s.dbproxy.hold_ack
        response = s.http("POST", "/api/fms/missions", dict(
            id=MID, name="Detour after B", mapId="map_1", requestedRobotId="A",
            steps=[{"nodeId": "B"}, {"nodeId": "C"}]))
        assert response[0] == 201, response

        s.wire.state(s.mark, lambda st: st["orderId"] == OID and st["orderUpdateId"] == 0 and
                     st["lastNodeId"] == "B" and not st["driving"] and
                     [(n["nodeId"], n["released"]) for n in st["nodeStates"]] == [("X", False), ("C", False)],
                     "A begins second step at B with X still in the horizon")

        if case == "blocked":
            wait(lambda: "node X is reserved by robot blocker" in (tmp_path / "control-1.log").read_text(),
                 "control names the blocked node")
            s.still_waiting(3)
            assert not any(row.command.move_node_id == "s1" for row in s.commands())
            s.place("blocker", "P")

        if case == "recheck_after_ack":
            assert s.dbproxy.committed.wait(12), "control did not persist a detour"
            row = next(r.command for r in s.commands() if r.command.move_node_id == "s1")
            issued = row.request_proto
            assert dp.ExtendMissionRequest.FromString(issued).HasField("replace_tail")
            assert json.loads(row.recovery_json)["protectedBase"]["nodes"] == [1, 4, 3]
            route = wait(s.second_step_route, "old route while waiting for the write ACK")
            assert route["planned"]["nodes"] == ["B", "X", "C"]

            # Имитируем смену обстановки между записью и отправкой команды.
            s.place("extra", "D")
            s.dbproxy.release_ack.set()
            wait(lambda: s.dbproxy.count("tail ACK"), "control receives the durable write acknowledgement")
            s.still_waiting(3)
            assert s.fdproxy.count("tail RPC") == 0
            s.place("extra", "P")

        via = "X" if case == "blocked" else "D"
        if via == "D":
            route = wait(lambda: (r := s.second_step_route()) and "D" in r["released"]["nodes"] and r,
                         "Live Map shows the confirmed detour")
            assert "X" not in route["released"]["nodes"] + route["planned"]["nodes"]
        s.wire.state(s.mark, lambda st: st["orderId"] == OID and st["orderUpdateId"] == 1 and
                     st["lastNodeId"] == via, f"A passes {via} on the same order")
        s.wire.state(s.mark, lambda st: st["orderId"] == OID and st["orderUpdateId"] == 1 and
                     st["lastNodeId"] == "C" and not st["driving"] and not st["nodeStates"],
                     "A arrives at the original destination C")
        s.wait_final("COMPLETED")
        rows = wait(lambda: (r := s.commands()) and all(row.resolved for row in r) and r,
                    "journal closed for the original mission", 25)
        assert sum(row.command.kind == db.CONTROL_COMMAND_KIND_ADD_MISSION for row in rows) == 1
        (row,) = [r.command for r in rows if r.command.move_node_id == "s1"]
        request = dp.ExtendMissionRequest.FromString(row.request_proto)
        assert request.revision == 1 and request.released_nodes == 3
        assert request.HasField("replace_tail") == (case != "blocked")
        if case == "recheck_after_ack":
            assert s.fdproxy.count("lost tail reply") == 1
            assert row.request_proto == issued

        s.broker_barrier()
        old, new = s.step_orders()
        assert [old["orderUpdateId"], new["orderUpdateId"]] == [0, 1]
        assert [n["nodeId"] for n in old["nodes"]] == ["B", "X", "C"]
        assert [n["nodeId"] for n in new["nodes"]] == ["B", via, "C"]
        assert old["nodes"][0] == new["nodes"][0]
        assert all(n["released"] for n in new["nodes"])
