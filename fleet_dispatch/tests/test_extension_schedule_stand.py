"""Verify that a retry of one extension allows another ready grant to pass."""

import os
import threading
from contextlib import ExitStack

import grpc
import pytest

import fleet_database_pb2 as db
from test_control_checkpoint_stand import Proxy
from test_move_restart_stand import wait
from test_rolling_grant_stand import updates
from test_sipp_detour_stand import SippStand


pytestmark = pytest.mark.skipif(os.getenv("EXTENSION_SCHEDULE_STAND") != "1",
                                reason="isolated extension scheduler stand")
FIRST, SECOND = "extension-retry-first", "extension-ready-second"


class RetryJournal(Proxy):
    def __init__(self, stack, upstream):
        self.first_committed = threading.Event()
        self.release_first = threading.Event()
        self.first_attempts = []
        self.acknowledged = []
        super().__init__(stack, upstream)
        stack.callback(self.release_first.set)

    def service(self, details):
        handler = super().service(details)
        if not details.method.endswith("/PutControlCommand"):
            return handler

        def unary(raw, context):
            command = db.PutControlCommandRequest.FromString(raw).command
            reply = handler.unary_unary(raw, context)
            if command.kind != db.CONTROL_COMMAND_KIND_EXTEND_MISSION:
                return reply
            with self.lock:
                if command.mission_id == FIRST:
                    self.first_attempts.append(raw)
                lose_reply = command.mission_id == FIRST and len(self.first_attempts) == 1
            if lose_reply:
                # БД уже сохранила команду. Даём второй миссии дойти до очереди,
                # затем имитируем потерю первого подтверждения.
                self.first_committed.set()
                while not self.release_first.wait(.02):
                    if not context.is_active():
                        context.abort(grpc.StatusCode.CANCELLED, "first ACK hold expired")
                context.abort(grpc.StatusCode.UNAVAILABLE, "lost extension journal ACK")
            with self.lock:
                self.acknowledged.append(command.mission_id)
            return reply

        return grpc.unary_unary_rpc_method_handler(unary)


class RetryStand(SippStand):
    def control(self):
        self.journal = RetryJournal(self.stack, self.dbaddr)
        self.ctl = self.launch("control", ["stdbuf", "-oL", self.build / "fleet_control/fleet_control"],
                               database=f"127.0.0.1:{self.journal.port}",
                               dispatch=self.fdaddr, http=self.ctladdr)
        wait(lambda: self.http("GET", "/api/health")[0] == 200, "control HTTP", 25)


def test_ready_grant_continues_after_lost_journal_ack(tmp_path):
    points = {"L": (2, 4), "M": (4, 4), "N": (7, 4), "R": (9, 4)}
    edges = ["LM", "ML", "MN", "NM", "NR", "RN"]
    with ExitStack() as stack:
        stand = RetryStand(stack, tmp_path)
        stand.prepare((points, edges), lead_start="L", peer_start="R")
        stand.trip(FIRST, "A", "M")
        try:
            assert stand.journal.first_committed.wait(20), "first extension was not journaled"
            stand.trip(SECOND, "D", "N")
            wait(lambda: f"mission {SECOND}: reserved " in (tmp_path / "control.log").read_text(),
                 "second extension is ready while first ACK is held", 2)
            stand.broker_barrier()
            assert not updates(stand, FIRST)
        finally:
            stand.journal.release_first.set()

        wait(lambda: stand.sealed(FIRST) and stand.sealed(SECOND), "both missions completed", 30)
        stand.broker_barrier()
        assert updates(stand, SECOND)[0][0] < updates(stand, FIRST)[0][0]
        stand.check_grants("A", FIRST, ["L", "M"])
        stand.check_grants("D", SECOND, ["R", "N"])
        with stand.journal.lock:
            first, retry = stand.journal.first_attempts
            assert first == retry
            assert stand.journal.acknowledged == [SECOND, FIRST]
