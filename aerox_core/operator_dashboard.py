"""Local simulation dashboard and bearer-authenticated JSON API.

Run from the project root with a private SQLite path. The issue command prints
one short-lived token for the local user. Paste it into the dashboard.

    python3 -B -m aerox_core.operator_dashboard --db operator.sqlite issue alice operator
    python3 -B -m aerox_core.operator_dashboard --db operator.sqlite serve
    python3 -B -m aerox_core.operator_dashboard --db operator.sqlite revoke alice

POST /api/missions takes {customer_id, mission_envelope}. POST /api/charging
takes ChargeNetSite.snapshot() or the complete CPU fleet charging report.
POST /api/estop takes {command_id, reason}. Use Authorization: Bearer <token>.
The server listens only on loopback. No aircraft or hardware control path.
"""
from __future__ import annotations

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import sqlite3
from typing import Any
from urllib.parse import parse_qs, urlsplit

from aerox_core.contracts import MissionEnvelope
from aerox_core.operator_api import (
    AuthenticationError, AuthorizationError, IdempotencyConflict, OperatorService,
    Principal, Role,
)

_ASSETS = {"/": ("operator_dashboard.html", "text/html"),
           "/operator.js": ("operator_dashboard.js", "text/javascript")}
_LABEL = "SIMULATION RESULTS"
_MAX_BODY = 2 * 1024 * 1024


def _object(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
    obj = dict(pairs)
    if len(obj) != len(pairs):
        raise ValueError("duplicate key")
    return obj


def _invalid_number(_: str) -> None:
    raise ValueError("invalid JSON number")


def _integer(value: str) -> int:
    if not value.isascii() or not value.isdecimal():
        raise ValueError("expected an integer")
    return int(value)


class _Handler(BaseHTTPRequestHandler):
    server_version = "AEROX"
    timeout = 10

    def log_message(self, *args: Any) -> None:
        # Do not write credentials, query strings or customer IDs to stderr.
        pass

    def _send(self, status: int, data: bytes, mime: str) -> None:
        self.send_response(status)
        self.send_header("Content-Type", mime + "; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Referrer-Policy", "no-referrer")
        self.send_header("Content-Security-Policy",
                         "default-src 'none'; script-src 'self'; style-src 'unsafe-inline'; "
                         "connect-src 'self'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'")
        if status == 401:
            self.send_header("WWW-Authenticate", "Bearer")
        self.end_headers()
        self.wfile.write(data)

    def _json(self, status: int, **result: Any) -> None:
        raw = json.dumps({"label": _LABEL, **result}, allow_nan=False).encode()
        self._send(status, raw, "application/json")

    def _principal(self) -> Principal:
        values = self.headers.get_all("Authorization", [])
        if len(values) != 1 or not values[0].startswith("Bearer "):
            raise AuthenticationError("bearer credential required")
        return self.server.service.authenticate(values[0][7:])

    def _body(self) -> dict[str, Any]:
        sizes = self.headers.get_all("Content-Length", [])
        if (len(sizes) != 1 or "Transfer-Encoding" in self.headers
                or self.headers.get_content_type() != "application/json"):
            raise ValueError("expected a JSON body")
        size = _integer(sizes[0])
        if not 0 < size <= _MAX_BODY:
            raise ValueError("invalid request size")
        raw = self.rfile.read(size)
        if len(raw) != size:
            raise ValueError("incomplete request")
        value = json.loads(raw.decode("utf-8"), object_pairs_hook=_object,
                           parse_constant=_invalid_number)
        if not isinstance(value, dict):
            raise ValueError("expected an object")
        return value

    def _route(self) -> None:
        url = urlsplit(self.path)
        path = url.path
        if self.command == "GET" and path in _ASSETS and not url.query:
            name, mime = _ASSETS[path]
            return self._send(200, Path(__file__).with_name(name).read_bytes(), mime)
        principal = self._principal()
        service = self.server.service
        if self.command == "GET" and path == "/api/replay":
            query = (parse_qs(url.query, strict_parsing=True, keep_blank_values=True, max_num_fields=3)
                     if url.query else {})
            if set(query) - {"customer_id", "after_sequence", "limit"} or any(
                    len(values) != 1 for values in query.values()):
                raise ValueError("invalid replay filter")
            after = _integer(query.get("after_sequence", ["0"])[0])
            events = service.replay(principal, customer_id=query.get("customer_id", [None])[0],
                                    after_sequence=after, limit=_integer(query.get("limit", ["100"])[0]))
            return self._json(200, events=[event.to_dict() for event in events],
                              next_sequence=events[-1].sequence if events else after)
        if url.query:
            raise ValueError("unsupported query")
        if self.command == "GET" and path == "/api/me":
            return self._json(200, principal_id=principal.principal_id,
                              role=principal.role.value, customer_id=principal.customer_id)
        if self.command == "GET" and path in ("/api/charging", "/api/estop"):
            event = (service.charging_status(principal) if path == "/api/charging"
                     else service.stop_status(principal))
            return self._json(200, event=event.to_dict() if event else None)
        if self.command == "POST" and path in ("/api/estop", "/api/charging", "/api/missions"):
            if principal.role not in (Role.OPERATOR, Role.ADMIN):
                raise AuthorizationError("staff required")
            body = self._body()
            if path == "/api/estop":
                if set(body) != {"command_id", "reason"}:
                    raise ValueError("unexpected stop fields")
                event = service.priority_estop(principal, **body)
            elif path == "/api/missions":
                if set(body) != {"customer_id", "mission_envelope"}:
                    raise ValueError("unexpected mission fields")
                event = service.append_mission(principal, body["customer_id"],
                                               MissionEnvelope.from_dict(body["mission_envelope"]))
            else:
                event = service.append_charging(principal, body)
            return self._json(200, event=event.to_dict())
        self._json(404, error="Unknown endpoint")

    def do_GET(self) -> None:
        try:
            self._route()
        except AuthenticationError:
            self._json(401, error="Missing or invalid access token")
        except AuthorizationError:
            self._json(403, error="Access denied")
        except IdempotencyConflict:
            self._json(409, error="Command ID already used with different content")
        except (ValueError, OverflowError, RecursionError):
            self._json(400, error="Invalid request")
        except sqlite3.Error:
            self._json(503, error="Event store unavailable")

    do_POST = do_GET


class DashboardServer(ThreadingHTTPServer):
    """Caller owns the service. Port zero requests an available local port."""

    def __init__(self, service: OperatorService, port: int = 8080) -> None:
        self.service = service
        super().__init__(("127.0.0.1", port), _Handler)


def main() -> None:
    parser = argparse.ArgumentParser(description="AEROX • local simulation dashboard")
    parser.add_argument("--db", type=Path, required=True)
    actions = parser.add_subparsers(dest="command", required=True)
    issue = actions.add_parser("issue")
    issue.add_argument("principal_id")
    issue.add_argument("role", choices=[r.value for r in Role])
    issue.add_argument("--customer-id")
    issue.add_argument("--ttl-s", type=int, default=28800)
    actions.add_parser("revoke").add_argument("principal_id")
    actions.add_parser("serve").add_argument("--port", type=int, default=8080)
    args = parser.parse_args()
    with OperatorService(args.db) as service:
        if args.command == "issue":
            try:
                principal = Principal(args.principal_id, Role(args.role), args.customer_id)
                print(service.issue_token(principal, ttl_s=args.ttl_s))
            except ValueError as exc:
                parser.error(str(exc))
        elif args.command == "revoke":
            print(f"Revoked {service.revoke_tokens(args.principal_id)} token(s)")
        else:
            with DashboardServer(service, args.port) as server:
                print(f"SIMULATION RESULTS • http://127.0.0.1:{server.server_port}/", flush=True)
                try:
                    server.serve_forever()
                except KeyboardInterrupt:
                    pass


if __name__ == "__main__":
    main()
