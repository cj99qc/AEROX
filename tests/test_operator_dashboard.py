"""CPU-only operator store, credential, ChargeNet and loopback transport tests."""
from concurrent.futures import ThreadPoolExecutor
from http.client import HTTPConnection
from io import BytesIO
import json
from pathlib import Path
from types import SimpleNamespace
import tempfile
import threading
import unittest
from unittest.mock import patch

from aerox_core.chargenet import ChargeNetSite
from aerox_core.contracts import (
    BatteryState, CompartmentState, DockState, FaultFlags, Job, MaintenanceState,
    Wind, make_snapshot,
)
from aerox_core.fleet.dispatch import DroneCandidate, dispatch
from aerox_core.operator_api import (
    AuthenticationError, AuthorizationError, IdempotencyConflict, OperatorService,
    Principal, Role,
)
from aerox_core.operator_dashboard import DashboardServer, _Handler

OP = Principal("dispatch", Role.OPERATOR)
USER = Principal("viewer", Role.CUSTOMER, "acme")


def snapshot():
    return make_snapshot(
        drone_id="d1", source_id="sim", mission_id="mission", sequence_number=8,
        timestamp=10, position=(1, 2, 3), velocity=(1, 0, 0), attitude=(1, 0, 0, 0),
        flight_mode="cruise", battery_state=BatteryState(22, 3, .65, 25, .9), payload_mass=.2,
        wind=Wind(0, 0, 0, 0), fault_flags=FaultFlags(),
        compartment_state=CompartmentState("LOCKED", True, True, 21),
        job=Job("job", (0, 0, 0), (20, 0, 0), 0, 100, False),
        dock_state=DockState("FREE", 21, True),
        maintenance_state=MaintenanceState("READY", 1, 1, .97),
    )


class StoreTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.db = Path(directory.name) / "operator.sqlite"

    def test_restart_retains_scope_history_credentials_and_command_identity(self):
        with OperatorService(self.db) as service:
            token = service.issue_token(USER)
            audit = service.append_dispatch_audit(OP, "acme", dispatch((DroneCandidate("d1", 2, 3),)))
            mission = service.append_mission(OP, "acme", snapshot())
            stop = service.priority_estop(OP, command_id="stop", reason="pause")
            charge = service.append_charging(OP, ChargeNetSite())
        self.assertNotIn(token.encode(), self.db.read_bytes())
        with OperatorService(self.db) as service:
            self.assertEqual(service.authenticate(token), USER)
            self.assertEqual(service.replay(USER, limit=1), (mission,))
            self.assertEqual(service.replay(OP), (audit, mission, stop, charge))
            self.assertEqual(service.stop_status(OP), stop)
            self.assertEqual(service.charging_status(OP), charge)
            self.assertEqual(service.priority_estop(OP, command_id="stop", reason="pause"), stop)
            with self.assertRaises(IdempotencyConflict):
                service.priority_estop(OP, command_id="stop", reason="different")
            self.assertEqual(service.event_count, 4)
            self.assertEqual(service.append_mission(OP, "other", snapshot()).sequence, 5)
            self.assertEqual(service.revoke_tokens(USER.principal_id), 1)
        with OperatorService(self.db) as service, self.assertRaises(AuthenticationError):
            service.authenticate(token)

    def test_separate_connections_share_one_atomic_stop(self):
        with OperatorService(self.db) as first, OperatorService(self.db) as second:
            barrier = threading.Barrier(8)

            def send(index):
                barrier.wait(timeout=5)
                return (first, second)[index % 2].priority_estop(OP, command_id="x", reason="same")

            with ThreadPoolExecutor(max_workers=8) as pool:
                events = tuple(pool.map(send, range(8)))
            self.assertEqual({event.sequence for event in events}, {1})
            self.assertEqual(second.event_count, 1)
            admin = Principal("another", Role.ADMIN)
            self.assertEqual(first.priority_estop(admin, command_id="x", reason="new").sequence, 2)

    def test_token_expires_at_boundary_and_rejects_invalid_inputs(self):
        with OperatorService(self.db) as service:
            with patch("aerox_core.operator_api.time.time", return_value=100):
                token = service.issue_token(OP, ttl_s=10)
                self.assertEqual(service.authenticate(token), OP)
            with patch("aerox_core.operator_api.time.time", return_value=110):
                with self.assertRaises(AuthenticationError):
                    service.authenticate(token)
            for ttl in (True, 0, -1, 86401):
                with self.assertRaises(ValueError):
                    service.issue_token(OP, ttl_s=ttl)
            for credential in (None, "", "x" * 43):
                with self.assertRaises(AuthenticationError):
                    service.authenticate(credential)

    def test_charging_queue_and_occupied_fault_never_copy_tokens(self):
        site = ChargeNetSite()
        site.request("a", .5)
        site.land_and_charge("a")
        site.request("b", .2)
        site.request("c", .3)
        site.request("d", .1)
        with OperatorService() as service:
            active = service.append_charging(OP, site)
            self.assertEqual(active.payload["pads"]["PAD_A"], "CHARGING")
            self.assertEqual(active.payload["queue_order"], ["d", "c"])
            self.assertEqual(active.payload["waiting_spot"]["holder"], "d")
            self.assertNotIn("cn-", active.to_json())
            site.fault_pad("PAD_A")
            fault = service.append_charging(OP, site.snapshot())
            self.assertEqual(fault.payload["pads"]["PAD_A"], "FAULT")
            self.assertIn("FAULT_HOLD", [row["state"] for row in fault.payload["requests"]])
            with self.assertRaises(AuthorizationError):
                service.charging_status(USER)
            malformed = site.snapshot()
            malformed["requests"][0]["soc"] = float("nan")
            with self.assertRaises(ValueError):
                service.append_charging(OP, malformed)
            self.assertEqual(service.charging_status(OP), fault)


class _MemoryTransport:
    """Feed HTTPConnection bytes to the same handler on socket-restricted hosts."""

    def __init__(self, service):
        self.service = service
        self.buffer = bytearray()

    def sendall(self, data):
        self.buffer.extend(data)

    def makefile(self, mode):
        # StreamRequestHandler reads the request and writes its reply via sendall.
        request = BytesIO(self.buffer)
        self.buffer.clear()
        endpoint = SimpleNamespace(sendall=self.sendall, settimeout=lambda _: None,
                                   makefile=lambda *args: request)
        _Handler(endpoint, ("127.0.0.1", 0), SimpleNamespace(service=self.service))
        return BytesIO(self.buffer)

    def close(self):
        pass


class HttpTests(unittest.TestCase):
    def setUp(self):
        self.service = OperatorService()
        self.addCleanup(self.service.close)
        self.op = self.service.issue_token(OP)
        self.user = self.service.issue_token(USER)
        try:
            self.server = DashboardServer(self.service, 0)
        except PermissionError:
            self.server = None
            return
        self.addCleanup(self.server.server_close)
        thread = threading.Thread(target=self.server.serve_forever, args=(.01,), daemon=True)
        thread.start()
        self.addCleanup(thread.join, 2)
        self.addCleanup(self.server.shutdown)

    def request(self, path, *, token=None, body=None, status=200):
        headers = {"Content-Type": "application/json"}
        if token:
            headers["Authorization"] = "Bearer " + token
        if body is not None and not isinstance(body, str):
            body = json.dumps(body)
        address = self.server.server_address if self.server else ("127.0.0.1", 0)
        connection = HTTPConnection(*address, timeout=3)
        if self.server is None:
            connection.sock = _MemoryTransport(self.service)
        try:
            connection.request("POST" if body is not None else "GET", path, body, headers)
            response = connection.getresponse()
            raw = response.read().decode()
            self.assertEqual(response.status, status, raw)
            self.assertEqual(response.getheader("Cache-Control"), "no-store")
            if path.startswith("/api/"):
                data = json.loads(raw)
                self.assertEqual(data["label"], "SIMULATION RESULTS")
                return data
            return raw
        finally:
            connection.close()

    def test_public_shell_keeps_data_and_credentials_out(self):
        html = self.request("/")
        self.assertIn("SIMULATION RESULTS", html)
        self.assertIn("Fictional site", html)
        self.assertIn("operator.js", html)
        self.assertNotIn(self.op, html)
        self.assertIn("Authorization", self.request("/operator.js"))
        self.request("/api/me", status=401)
        self.request("/api/me", token="bad", status=401)
        self.assertEqual(self.request("/api/me", token=self.user)["role"], "customer")
        self.service.revoke_tokens(USER.principal_id)
        self.request("/api/replay", token=self.user, status=401)

    def test_scoped_replay_and_visibility_before_pagination(self):
        self.service.append_dispatch_audit(OP, "acme", dispatch((DroneCandidate("d1", 2, 3),)))
        for customer in ("elsewhere", "acme"):
            self.request("/api/missions", token=self.op,
                         body={"customer_id": customer, "mission_envelope": snapshot().to_dict()})
        page = self.request("/api/replay?limit=1", token=self.user)
        self.assertEqual(page["next_sequence"], 3)
        self.assertEqual(page["events"][0]["payload"]["mission_envelope"], snapshot().to_dict())
        self.assertEqual(self.request("/api/replay?after_sequence=3", token=self.user)["events"], [])
        self.request("/api/replay?customer_id=elsewhere", token=self.user, status=403)
        self.assertEqual(len(self.request("/api/replay", token=self.op)["events"]), 3)
        for path in ("charging", "estop", "missions"):
            self.request("/api/" + path, token=self.user, body={"role": "admin"}, status=403)
        for path in ("charging", "estop"):
            self.request("/api/" + path, token=self.user, status=403)

    def test_simulation_stop_retries_and_charging_monitor(self):
        body = {"command_id": "emergency-1", "reason": "scenario"}
        event = self.request("/api/estop", token=self.op, body=body)
        self.assertEqual(self.request("/api/estop", token=self.op, body=body), event)
        self.assertEqual(self.request("/api/estop", token=self.op), event)
        self.assertTrue(event["event"]["payload"]["simulation_only"])
        self.assertFalse(event["event"]["payload"]["flight_authority"])
        self.request("/api/estop", token=self.op, body=dict(body, reason="changed"), status=409)
        self.assertIsNone(self.request("/api/charging", token=self.op)["event"])
        site = ChargeNetSite()
        site.request("a", .6)
        result = self.request("/api/charging", token=self.op, body=site.snapshot())
        self.assertEqual(self.request("/api/charging", token=self.op), result)
        self.assertEqual(self.service.event_count, 2)

    def test_bad_requests_do_not_append(self):
        for query in ("limit=1&limit=2", "limit=1001", "after_sequence=-1", "role=admin"):
            self.request("/api/replay?" + query, token=self.user, status=400)
        for value in ('{"command_id":"a","command_id":"b","reason":"test"}', "[]",
                      '{"command_id":"x","reason":NaN}', {"actor_id": "admin"}):
            self.request("/api/estop", token=self.op, body=value, status=400)
        self.request("/api/charging", token=self.op, body={"pads": {}}, status=400)
        self.request("/api/missions", token=self.op,
                     body={"customer_id": "x", "mission_envelope": {}}, status=400)
        self.assertEqual(self.service.event_count, 0)
