"""One simulated robot changes its route through the real dispatch and database."""
import json
import os
import threading
from contextlib import ExitStack

import grpc
import pytest

import fleet_database_pb2 as db
import fleet_database_pb2_grpc as db_rpc
import fleet_dispatch_pb2 as dp
import fleet_dispatch_pb2_grpc as dp_rpc
import fms_types_pb2 as fms
from dispatch_client import move_mission, node
from test_control_checkpoint_stand import Proxy, Stand
from test_move_restart_stand import BASE, RID, stop, wait


pytestmark = pytest.mark.skipif(os.getenv("REPLACE_TAIL_STAND") != "1",
                                reason="isolated WSL route-replacement stand")
MID, OID = "tail-detour", "tail-detour-s1"


class TailProxy(Proxy):
    def __init__(self, stack, upstream):
        self.hold_commit = False
        self.committed = threading.Event()
        self.release_ack = threading.Event()
        self.lose_reply = False
        super().__init__(stack, upstream)
        stack.callback(self.release_ack.set)

    def service(self, details):
        handler = super().service(details)
        name = details.method.rsplit("/", 1)[-1]
        if name not in {"SaveMissionExecution", "ExtendMission"}:
            return handler

        def unary(raw, context):
            reply = handler.unary_unary(raw, context)
            if name == "SaveMissionExecution" and self.hold_commit:
                saved = db.SaveMissionExecutionRequest.FromString(raw).execution
                if saved.HasField("tail_revision") and saved.HasField("order"):
                    # Postgres has the new update. Hold its ACK before dispatch can publish.
                    self.committed.set()
                    while not self.release_ack.wait(.02):
                        if not context.is_active():
                            context.abort(grpc.StatusCode.CANCELLED, "held execution ACK")
            if name == "ExtendMission" and self.lose_reply:
                self.lose_reply = False
                context.abort(grpc.StatusCode.UNAVAILABLE, "lost reply after ExtendMission")
            return reply

        return grpc.unary_unary_rpc_method_handler(unary)


class TailStand(Stand):
    def control(self):
        # The test uses the same dispatch RPC that control will call.
        pass

    def launch(self, label, args, **env):
        if label.startswith("dispatch-"):
            if not hasattr(self, "tail_storage"):
                self.tail_storage = TailProxy(self.stack, self.dbaddr)
            env["database"] = f"127.0.0.1:{self.tail_storage.port}"
        return super().launch(label, args, **env)

    def saved(self, update):
        row = self.sql.execute(
            "SELECT execution FROM dispatch_execution_orders "
            "WHERE mission_id=%s AND order_id=%s AND update_id=%s", (MID, OID, update)
        ).fetchone()
        return db.MissionExecution.FromString(bytes(row[0])) if row else None

    def final(self):
        row = self.sql.execute("SELECT execution FROM dispatch_execution_heads WHERE mission_id=%s",
                               (MID,)).fetchone()
        if not row:
            return None
        state = db.MissionExecution.FromString(bytes(row[0]))
        return state if state.status.state == fms.MISSION_STATE_COMPLETED else None

    def mission(self):
        return self.api.GetMission(dp.GetMissionRequest(mission_id=MID), timeout=3)

    def probe_reply(self, since, previous_token=""):
        def answered(state):
            sent = {action["actionId"] for raw in self.wire.raw("instantActions", since)
                    for action in json.loads(raw)["actions"]
                    if action["actionType"] == "stateRequest"}
            return any(a["actionId"] != previous_token and a["actionId"] in sent and
                       a["actionStatus"] == "FINISHED" for a in state["instantActionStates"])

        state = self.wire.state(since, answered, "reply to dispatch startup probe")
        sent = [a["actionId"] for raw in self.wire.raw("instantActions", since)
                for a in json.loads(raw)["actions"] if a["actionType"] == "stateRequest"]
        observed = {a["actionId"] for a in state["instantActionStates"]
                    if a["actionStatus"] == "FINISHED"}
        return state, next(t for t in reversed(sent) if t in observed and t != previous_token)

    def published_orders(self, since):
        mark = self.wire.mark()
        self.wire.client.publish(BASE + "barrier", b"done", qos=1).wait_for_publish(3)
        wait(lambda: self.wire.raw("barrier", mark) == [b"done"], "observer drained orders")
        return self.wire.raw("order", since)


@pytest.mark.parametrize("case", ["partial", "accepted_restart", "unpublished_restart"])
def test_replace_tail(case, tmp_path):
    with ExitStack() as stack:
        s = TailStand(stack, tmp_path)
        channel = stack.enter_context(grpc.insecure_channel(s.dbaddr))
        db_rpc.RobotRegistryStub(channel).CreateRobot(db.CreateRobotRequest(
            spec=db.RobotSpec(robot_id=RID, manufacturer="ktc", serial_number="amr101")), timeout=5)
        s.api.AddRobot(dp.AddRobotRequest(robot_id=RID, manufacturer="ktc", serial_number="amr101"), timeout=5)
        wait(lambda: (r := s.robot()) and r.connection == fms.CONNECTION_STATE_ONLINE, "robot online")
        s.api.InitializePosition(dp.InitializePositionRequest(
            robot_id=RID, last_node_id="A", pose=fms.Pose(map_id="map_1", x=1., y=2.5, theta=0.)), timeout=5)
        wait(lambda: s.robot().last_node_id == "A", "initialize at A")

        initial = s.wire.mark()
        goal = node("C", 18., 2.5, map_id="map_1")
        route = [node("A", 1., 2.5, map_id="map_1"), node("B", 4., 2.5, map_id="map_1"), goal]
        s.api.AddMission(dp.AddMissionRequest(mission=move_mission(MID, RID, route, released_nodes=2)), timeout=8)

        def waiting(state, at, update, remaining):
            return (state["orderId"] == OID and state["orderUpdateId"] == update and
                    state["lastNodeId"] == at and not state["driving"] and
                    [(n["nodeId"], n["released"]) for n in state["nodeStates"]] == [(remaining, False)])

        s.wire.state(initial, lambda st: waiting(st, "B", 0, "C"), "robot waits at B on old order")
        wait(lambda: s.mission().status.steps[0].move.waiting_for_release and
             (r := s.robot()) and r.HasField("observed_order") and
             r.observed_order.node_sequence == 2 and not r.driving, "dispatch observed B")

        command = dp.ExtendMissionRequest(mission_id=MID, move_node_id="s1", revision=1,
                                          released_nodes=3 if case == "partial" else 4)
        tail = command.replace_tail
        tail.from_index = 1
        tail.nodes.extend([node("D", 8., 5.5, map_id="map_1"), goal])
        for edge_id in ("BD", "DC"):
            tail.edges.add(edge_id=edge_id)

        if case == "unpublished_restart":
            s.tail_storage.hold_commit = True
            call = s.api.ExtendMission.future(command, timeout=15)
            assert s.tail_storage.committed.wait(7), "new update was not stored"
            stored = s.saved(1)
            assert stored and stored.tail_revision.request_proto == command.SerializeToString()
            assert s.published_orders(initial) == [s.saved(0).order.sent_order_json.encode()]
            stop(s.fd, abrupt=True)
            call.cancel()
            s.tail_storage.release_ack.set()
            since = s.wire.mark()
            s.dispatch()
            # A second probe proves this is an older known update, still awaiting confirmation.
            old, token = s.probe_reply(since)
            again, _ = s.probe_reply(since, token)
            assert waiting(old, "B", 0, "C") and waiting(again, "B", 0, "C")
            assert s.saved(1) == stored
            assert s.published_orders(initial) == [s.saved(0).order.sent_order_json.encode()]
            return

        if case == "partial":
            proxy = TailProxy(stack, s.fdaddr)
            proxy.lose_reply = True
            link = stack.enter_context(grpc.insecure_channel(f"127.0.0.1:{proxy.port}"))
            with pytest.raises(grpc.RpcError) as error:
                dp_rpc.FleetDispatchStub(link).ExtendMission(command, timeout=8)
            assert error.value.code() == grpc.StatusCode.UNAVAILABLE
            assert error.value.details() == "lost reply after ExtendMission"
        else:
            s.api.ExtendMission(command, timeout=8)

        order = s.saved(1)
        assert order and order.tail_revision.previous_move == s.saved(0).mission.nodes[0].move
        assert order.tail_revision.request_proto == command.SerializeToString()
        before = json.loads(s.saved(0).order.sent_order_json)
        update = json.loads(order.order.sent_order_json)
        assert update["orderId"] == before["orderId"] == OID
        assert update["nodes"][0] == before["nodes"][1]
        assert [(n["nodeId"], n["sequenceId"], n["released"]) for n in update["nodes"]] == [
            ("B", 2, True), ("D", 4, True), ("C", 6, case != "partial")
        ]

        if case == "partial":
            s.wire.state(initial, lambda st: waiting(st, "D", 1, "C"), "robot stops at D on new route")
            state = wait(lambda: (m := s.mission()).status.steps[0].move.confirmed_revision == 1 and m,
                         "confirmed revised move")
            assert [n.node_id for n in state.mission.nodes[0].move.nodes] == ["A", "B", "D", "C"]
            assert state.status.steps[0].move.total_nodes == 4
            replay = s.api.ExtendMission(command, timeout=4)
            assert replay.progress.revision == replay.progress.confirmed_revision == 1
            other = dp.ExtendMissionRequest()
            other.CopyFrom(command)
            other.replace_tail.nodes[0].y += 1
            with pytest.raises(grpc.RpcError) as error:
                s.api.ExtendMission(other, timeout=4)
            assert error.value.code() == grpc.StatusCode.ALREADY_EXISTS
            assert s.published_orders(initial) == [
                s.saved(i).order.sent_order_json.encode() for i in (0, 1)
            ]
            s.api.ExtendMission(dp.ExtendMissionRequest(
                mission_id=MID, move_node_id="s1", revision=2, released_nodes=4), timeout=8)
            final_update = 2
        else:
            s.wire.state(initial, lambda st: st["orderId"] == OID and st["orderUpdateId"] == 1
                         and st["driving"], "robot accepted detour and started moving")
            stop(s.fd, abrupt=True)
            since = s.wire.mark()
            s.dispatch()
            seen, _ = s.probe_reply(since)
            assert seen["orderId"] == OID and seen["orderUpdateId"] == 1
            wait(lambda: "result=Attach " in (tmp_path / "dispatch-2.log").read_text(),
                 "dispatch restored the changed route")
            final_update = 1

        s.wire.state(initial, lambda st: st["orderId"] == OID and st["orderUpdateId"] == final_update
                     and st["lastNodeId"] == "C" and not st["driving"] and not st["nodeStates"],
                     "robot arrived at old destination")
        final = wait(s.final, "mission completed in database")
        move = final.status.steps[0].move
        assert move.confirmed_revision == final_update and move.last_node_index == 3
        assert [n.node_id for n in final.mission.nodes[0].move.nodes] == ["A", "B", "D", "C"]
        assert s.published_orders(initial) == [
            s.saved(i).order.sent_order_json.encode() for i in range(final_update + 1)
        ]
