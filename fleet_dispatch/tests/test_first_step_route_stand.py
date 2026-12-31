"""The first moving update of step s1 must compare the n005 and n019 branches."""

import json
import os
import threading
from contextlib import ExitStack
from pathlib import Path

import grpc
import pytest

import fleet_database_pb2 as db
import fleet_dispatch_pb2 as dp
from test_control_checkpoint_stand import MID, Proxy, Stand
from test_dispatch_startup import first
from test_move_restart_stand import wait
from test_sipp_detour_stand import SippStand


pytestmark = pytest.mark.skipif(os.getenv("FIRST_STEP_ROUTE_STAND") != "1",
                                reason="isolated two-simulator traffic stand")
ORDER_ID = MID + "-s1"
STRAIGHT = ["n040", "n008", "n007", "n018", "n006", "n005",
            "n004", "n003", "n002", "n001"]
DETOUR = ["n040", "n008", "n007", "n018", "n006", "n019", "n001"]


class StepDatabaseProxy(Proxy):
    def __init__(self, stack, upstream):
        self.hold_start = False
        self.hold_grant = False
        self.start_pending = threading.Event()
        self.grant_committed = threading.Event()
        self.release_start = threading.Event()
        self.release_grant = threading.Event()
        super().__init__(stack, upstream)
        stack.callback(self.release_start.set)
        stack.callback(self.release_grant.set)

    @staticmethod
    def wait_for_release(event, context):
        while not event.wait(.02):
            if not context.is_active():
                context.abort(grpc.StatusCode.CANCELLED, "held database acknowledgement")

    def service(self, details):
        handler = super().service(details)
        name = details.method.rsplit("/", 1)[-1]
        if name not in {"SaveMissionExecution", "PutControlCommand"}:
            return handler

        def unary(raw, context):
            if name == "SaveMissionExecution" and self.hold_start:
                execution = db.SaveMissionExecutionRequest.FromString(raw).execution
                if (execution.HasField("order") and execution.order.order_id == ORDER_ID
                        and execution.order.order_update_id == 0):
                    # Dispatch ещё не опубликовал order. Замораживаем симулятор до публикации.
                    self.start_pending.set()
                    self.wait_for_release(self.release_start, context)

            reply = handler.unary_unary(raw, context)
            if name == "PutControlCommand" and self.hold_grant:
                command = db.PutControlCommandRequest.FromString(raw).command
                if (command.kind == db.CONTROL_COMMAND_KIND_EXTEND_MISSION
                        and command.mission_id == MID and command.move_node_id == "s1"):
                    self.grant_committed.set()
                    self.wait_for_release(self.release_grant, context)
            return reply

        return grpc.unary_unary_rpc_method_handler(unary)


class StepStand(SippStand):
    control = Stand.control

    def dispatch(self):
        self.dbproxy = StepDatabaseProxy(self.stack, self.dbaddr)
        self.fd = self.launch("dispatch", ["stdbuf", "-oL", self.build / "fleet_dispatch/fleet_dispatch"],
                              dispatch=self.fdaddr,
                              database=f"127.0.0.1:{self.dbproxy.port}",
                              mqtt_port=str(self.mqtt_port))
        wait(lambda: first(self.api.StreamRobotStatus, dp.StreamRobotStatusRequest()).HasField("snapshot"),
             "dispatch inventory", 25)

    def orders_for_step(self):
        return [order for raw in self.wire.raw("order", self.mark)
                if (order := json.loads(raw))["orderId"] == ORDER_ID]

    def step_grants(self):
        return [row for row in Stand.commands(self) if row.command.move_node_id == "s1"
                and row.command.kind == db.CONTROL_COMMAND_KIND_EXTEND_MISSION]


@pytest.mark.parametrize("case", ["direct", "detour", "recheck"])
def test_first_step_route(case, tmp_path):
    layout_path = Path(__file__).with_name("fixtures") / "n040-step-layout.json"
    layout = json.loads(layout_path.read_text())
    layout["id"] = "map_1"

    with ExitStack() as stack:
        s = StepStand(stack, tmp_path)
        s.prepare(layout=layout, lead_start="n009",
                  peer_start="n004" if case == "detour" else "n030")
        s.dbproxy.hold_start = case == "detour"
        s.dbproxy.hold_grant = case == "recheck"

        code, result = s.http("POST", "/api/fms/missions", dict(
            id=MID, name=MID, requestedRobotId="A", mapId="map_1",
            steps=[{"nodeId": "n040"}, {"nodeId": "n001"}]))
        assert code == 201, (code, result)

        if case == "detour":
            assert s.dbproxy.start_pending.wait(20), "dispatch did not reach step s1"
            s.frozen_sim(True)
            try:
                s.dbproxy.release_start.set()
                log = tmp_path / "control-1.log"
                wait(lambda: "waiting for new step confirmation" in log.read_text(),
                     "control handled the conflict before the robot confirmed s1", 5)
                s.broker_barrier()
                assert [o["orderUpdateId"] for o in s.orders_for_step()] == [0]
                assert not s.step_grants()
            finally:
                s.frozen_sim(False)

        if case == "recheck":
            assert s.dbproxy.grant_committed.wait(20), "the first grant was not committed"
            (saved,) = s.step_grants()
            # n018 входит в реально записанный первый участок. n004 пока в horizon.
            s.place("D", "n018")
            extensions = s.fdproxy.count("ExtendMission")
            checks = s.fdproxy.count("GetMission")
            s.dbproxy.release_grant.set()
            wait(lambda: s.fdproxy.count("GetMission") >= checks + 2,
                 "control rechecked the first grant after database ACK", 10)
            s.broker_barrier()
            assert [o["orderUpdateId"] for o in s.orders_for_step()] == [0]
            assert s.fdproxy.count("ExtendMission") == extensions
            s.place("D", "n030")

        expected = DETOUR if case == "detour" else STRAIGHT
        first_grant = wait(lambda: next((order for order in s.orders_for_step()
                                        if order["orderUpdateId"] > 0), None),
                           "first moving order for s1", 20)
        assert first_grant["orderUpdateId"] == 1
        assert [node["nodeId"] for node in first_grant["nodes"]] == expected
        assert [node["nodeId"] for node in first_grant["nodes"] if node["released"]] == expected[:4]
        assert expected[3:5] == ["n018", "n006"]

        s.wire.state(s.mark, lambda state: state["orderId"] == ORDER_ID
                     and state["lastNodeId"] == "n001" and not state["driving"]
                     and not state["nodeStates"] and not state["edgeStates"],
                     "A completes the second step at n001")
        s.wait_final("COMPLETED")
        s.broker_barrier()
        initial, *updates = s.orders_for_step()
        assert initial["orderUpdateId"] == 0 and updates[0] == first_grant
        assert [o["orderUpdateId"] for o in updates] == list(range(1, len(updates) + 1))
        assert updates[-1]["nodes"][-1]["nodeId"] == "n001" and updates[-1]["nodes"][-1]["released"]
        assert [node["nodeId"] for node in initial["nodes"] if node["released"]] == ["n040"]
        assert [node["nodeId"] for node in initial["nodes"]] == STRAIGHT
        assert initial["nodes"][0] == first_grant["nodes"][0]

        (row,) = [row for row in s.step_grants() if row.command.revision == 1]
        command = dp.ExtendMissionRequest.FromString(row.command.request_proto)
        assert command.revision == 1
        assert command.released_nodes == 4
        assert command.HasField("replace_tail") == (case == "detour")
        if case == "recheck":
            assert row.command.request_proto == saved.command.request_proto
