"""Execute the six PDF p. 24 cases against fresh in-memory handovers."""

from dataclasses import asdict, dataclass

from .state_machine import HandoverMachine


@dataclass(frozen=True)
class _Step:
    action: str
    now: float
    readings: dict
    phase: str
    compartment: str
    denial: str | None = None
    alert: bool = False


def _run_case(name: str, steps: list[_Step]) -> dict:
    # These values belong to the simulation fixture only. Export the allowlisted
    # audit, never the arguments passed to the machine or the machine itself.
    token = "dummy-customer-token"
    gate = HandoverMachine.create(token, expires_at=60.0, payload_mass_kg=0.35)
    passed = True
    consumed = False
    mistakes = 0
    for step in steps:
        code = None
        if step.action == "VERIFY_CODE":
            code = token
            if step.denial in ("WRONG_CODE", "COOLDOWN_STARTED"):
                mistakes += 1
                code = f"dummy-guess-{mistakes}"
            elif step.denial is None:
                consumed = True
        accepted = True
        try:
            gate.transition(step.action, step.now, code, **step.readings)
        except (PermissionError, RuntimeError):
            accepted = False
        event = gate.audit_events[-1]
        passed &= (
            accepted == (step.denial is None)
            and event.action == step.action and event.timestamp == step.now
            and event.outcome == ("ACCEPTED" if accepted else "DENIED")
            and (accepted or event.reason == step.denial)
            and event.operator_alert == step.alert
            and gate.state.value == event.state == step.phase
            and gate.compartment_state.value == event.compartment_state == step.compartment
            and gate.used == consumed
            and gate.failed_attempts == event.failed_attempts == mistakes
        )
    audit = [asdict(event) for event in gate.audit_events]
    return {"name": name, "passed": passed and len(audit) == len(steps),
            "used": gate.used, "cooldown_until": gate.cooldown_until, "audit": audit}


def run_handover_cases() -> dict:
    """Return a JSON-serializable Stage A criterion 6 software report."""
    loaded = dict(armed=False, motor_rpm=0, pad_clear=True, power_available=True,
                  network_available=True, lid_closed=True, latch_confirmed=True,
                  measured_payload_mass_kg=0.35)
    opened = loaded | {"lid_closed": False}
    empty = opened | {"measured_payload_mass_kg": 0.0}
    closed = empty | {"lid_closed": True}
    disarm = _Step("DISARM", 1, loaded, "DISARMED", "LOCKED")
    verify = _Step("VERIFY_CODE", 2, loaded, "UNLOCKED", "UNLOCKED")
    lift = _Step("OPEN", 3, opened, "UNLOCKED", "OPEN")
    remove = _Step("PARCEL_REMOVED", 4, empty, "PARCEL_REMOVED", "OPEN")
    relock = _Step("RELOCK", 6, closed, "RELOCKED", "LOCKED")
    rearm = _Step("REARM", 7, closed, "RELOCKED", "LOCKED")
    cases = [
        _run_case("Valid customer code", [disarm, verify, lift]),
        _run_case("Code while armed", [
            disarm, _Step("VERIFY_CODE", 2, loaded | {"armed": True},
                          "DISARMED", "LOCKED", "MOTORS_UNSAFE", True)]),
        _run_case("Replayed old code", [
            disarm, verify, lift, remove, relock,
            _Step("VERIFY_CODE", 7, closed, "RELOCKED", "LOCKED", "REPLAY")]),
        _run_case("Expired code", [
            disarm, _Step("VERIFY_CODE", 61, loaded, "DISARMED", "LOCKED", "EXPIRED", True)]),
        _run_case("Brute-force guesses", [
            disarm,
            *[_Step("VERIFY_CODE", t, loaded, "DISARMED", "LOCKED", "WRONG_CODE")
              for t in range(2, 6)],
            _Step("VERIFY_CODE", 6, loaded, "COOLDOWN", "LOCKED", "COOLDOWN_STARTED", True),
            _Step("VERIFY_CODE", 7, loaded, "COOLDOWN", "LOCKED", "COOLDOWN_ACTIVE")]),
        _run_case("Lid left open after pickup", [
            disarm, verify, lift, remove,
            _Step("REARM", 5, empty, "PARCEL_REMOVED", "OPEN", "REARM_BLOCKED"),
            relock, rearm]),
    ]
    passed = sum(case["passed"] for case in cases)
    return {"label": "SIMULATION RESULTS", "criterion": "A-6", "cases": cases,
            "passed": passed, "total": len(cases), "all_passed": passed == len(cases) == 6}
