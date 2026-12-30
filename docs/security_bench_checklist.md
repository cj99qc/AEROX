# AEROX SEC-01 prop-off security bench checklist

**Purpose:** collect reviewable evidence for the PDF Part 15 bench checkpoint before any propellers are installed. This document is a test record template. It is not an authorization to fly or proof of aircraft safety.

**Rule:** all motor/flight-command checks are performed with propellers removed, aircraft restrained where appropriate, and a clearly identified emergency power disconnect available. Follow the exact flight-controller, battery, charger and latch manufacturer precautions. Stop on unexpected actuator motion, heat, smell, smoke, swelling, exposed conductors, or uncertain state. Do not perform any test that requires a live propeller.

## Run metadata

| Field | Record |
|---|---|
| Date/time and timezone |  |
| Test location |  |
| Test lead / independent spotter |  |
| Pi model, serial, OS/image hash |  |
| PX4 board, firmware tag/commit, build hash |  |
| ROS 2 distribution, RMW, security plugin/version |  |
| MAVLink library/version and link IDs |  |
| Radio/VPN/mTLS topology |  |
| Model version/hash (or “no model installed”) |  |
| Test configuration hash |  |
| Evidence directory and manifest hash |  |
| Deviations / stop conditions |  |

For each row, mark **PASS / FAIL / NOT RUN / N/A**, attach evidence, and record operator initials. `N/A` requires a reason. A failed security-critical row blocks SEC-01 closure.

## A. Physical and initial safe state

- [ ] Confirm every propeller is physically removed; photograph all four motor hubs and the work area. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Verify battery condition and polarity; use current-limited bench supply where supported; document power source and emergency disconnect. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Restrain frame; keep hands clear of motors and latch linkage; confirm no parcel or loose item can become a projectile. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Identify and label all USB, UART, Ethernet, Wi-Fi, radio, SD-card and debug connections; disconnect unused interfaces. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Confirm PX4 reports disarmed and motor outputs remain inhibited before, during, and after the test. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Record exact baseline configuration and firmware/model hashes before testing. `PASS/FAIL/NOT RUN` — evidence: ______

## B. Key and confidentiality controls

- [ ] Confirm PX4 MAVLink 2 signing is enabled on each intended control link; record the non-secret key identifier/fingerprint only. Never record key bytes. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Confirm key provisioning was performed over the approved trusted wired path while disarmed; record custodian, date, vehicle identity and approved procedure. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] From a separate test peer, send an unsigned command and a command with an invalid signature; verify both are rejected and cannot change parameters, mode, arm state, mission or latch state. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Replay a previously accepted signed frame within the test setup; verify replay rejection according to the pinned PX4 implementation. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Inventory and test documented unsigned-message exceptions for this PX4 version/configuration; ensure no exception is mistaken for authenticated control. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Verify signing key is absent from source tree, shell history, service arguments, ROS parameters/topics, PX4 parameters, ordinary logs, crash output and evidence bundle. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Inspect key file/device and parent-directory access controls; verify only the intended account/service can read it. Note removable-media/debug-port residual risk. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Capture traffic on every claimed encrypted hop and verify application payload is not readable outside the tunnel. Separately document any plaintext serial/local segment. Do not use signing status as proof of confidentiality. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Validate mTLS/VPN peer identity failure: wrong CA, expired certificate, wrong hostname/identity and revoked credential must fail closed. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Exercise key rotation/revocation/recovery on the bench while disarmed; verify old peer no longer controls the link and recovery does not require publishing a key. `PASS/FAIL/NOT RUN` — evidence: ______

## C. ROS 2 trust boundary and authorization

- [ ] Confirm ROS domain and network interfaces match the approved vehicle profile; confirm no DDS discovery/control port is exposed to an untrusted network. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Verify SROS2/DDS Security identity and permission artifacts correspond to the pinned RMW and exact deployed node names/namespaces. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Attempt to join as an unknown ROS participant; verify authentication/access denial and record middleware logs. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Attempt unauthorized publish to flight-control/mission topics and unauthorized service/action invocation; verify denial. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Verify read-only telemetry identity can read only approved telemetry and cannot publish control commands or access secrets. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Verify customer-facing identity cannot access ROS or MAVLink control surfaces. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Verify MAVLink signing secrets and API credentials do not appear in ROS graph, parameters, diagnostics or logs. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Verify encrypted DDS traffic on the chosen RMW where claimed; retain capture/config evidence and record local plaintext exceptions. `PASS/FAIL/NOT RUN` — evidence: ______

## D. Replay, freshness, clock and restart

- [ ] Submit duplicate operation ID/sequence for a mission command; confirm exactly one side effect and deterministic duplicate response. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Submit an older sequence, out-of-order timestamp, future timestamp, expired command, wrong mission ID and wrong clock domain; verify rejection. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Delay a valid command beyond the freshness window; verify rejection and no delayed execution after the link recovers. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Reboot Pi/service after accepting an operation and resend it; verify persisted idempotency/replay state prevents duplicate effect. If persistence is absent, verify all outstanding sessions/authorizations are invalidated on restart and record the gap. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Simulate clock rollback/RTC loss/large time jump; verify authorization and commands fail closed until time/session state is re-established. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Verify ROS telemetry gate and application command gate are both exercised; MAVLink signing replay checks do not replace application idempotency. `PASS/FAIL/NOT RUN` — evidence: ______

## E. Watchdog and offline failure behavior

- [ ] Identify Pi hardware/software watchdog, timeout, service dependency and reset behavior. Induce a controlled process hang and verify watchdog event/restart is recorded; outputs remain safe and motor state remains disarmed in this prop-off setup. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Disconnect fleet/API link; verify no new mission or handover authorization is accepted and stale queued commands are not executed on reconnect. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Disconnect ROS/DDS link; verify stale or unauthenticated telemetry is rejected and companion does not emit new control commands based on stale state. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Disconnect Pi↔PX4 MAVLink link in each applicable bench state; verify PX4 reports the configured failsafe action. Record mode, parameters, status/log and why this does **not** prove safe flight response. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Restore links; verify the system does not automatically replay a prior arm/mission/unlock request and requires fresh authenticated state. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Remove or corrupt required model/config/hash manifest; verify inference is disabled and deterministic fallback/interlocks remain in force. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Fill/disable local audit spool within a controlled test; verify overflow is visible and no secret-bearing fallback log is created. `PASS/FAIL/NOT RUN` — evidence: ______

## F. Disarm-first parcel latch

- [ ] With status armed (simulation/input-injected if required, no propellers), request unlock; verify denied, latch remains locked, and denial is audited without authorization code. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] With disarmed state but nonzero/unknown motor RPM, request unlock; verify denied. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] With missing/stale aircraft, lid, latch, power or pad-clear reading, request unlock; verify fail-secure denial. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] With valid disarmed/zero-RPM/fresh readings, execute one authorized unlock on the physical latch with propellers removed; verify position feedback. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Remove power during each relevant transition; verify physical latch returns to or remains locked and aircraft cannot arm with lid unsecured. Document latch electrical/mechanical state. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Attempt expired, wrong, duplicate/replayed and already-consumed authorization; verify no second unlock and no raw code in logs. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Verify parcel-removal sensor and relock feedback; simulate latch feedback disagreement and verify abort/alert/arm inhibit. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Verify audit records actor/operation ID, time/sequence, decision/reason and state transition, while redacting code, key and bearer token. `PASS/FAIL/NOT RUN` — evidence: ______

## G. Model, SBOM, licenses and release integrity

- [ ] Record ONNX graph, external tensor data, scaler/preprocessing, clamp wrapper, runtime and config hashes; all match signed release manifest. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Verify manifest signature and hash at startup; change one byte in each artifact in a controlled copy and confirm load refusal. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Attach ONNX checker and target-runtime load results; separately attach parity results for 100 saved states, tolerances, boundary/adversarial vectors and output-clamp checks. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Verify the deterministic conventional fallback and hard interlocks remain active when model load/inference fails or outputs NaN/Inf/out-of-range. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Attach generated SPDX or CycloneDX SBOM for the exact image/workspace, including transitive dependencies, version, supplier and hashes. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Attach vulnerability scan with tool/database timestamp, triage owner and disposition for each finding. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Attach license/notice review for runtime, ROS packages, PX4, model, data and assets; identify permissive, copyleft, proprietary, unknown and unresolved entries with an accountable reviewer. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Verify reproducible build inputs and final image/model hashes; retain signing-key custody evidence without private key material. `PASS/FAIL/NOT RUN` — evidence: ______

## H. RBAC, audit and recovery

- [ ] Execute role matrix: customer, operator, maintainer, security admin, auditor and machine identities. Verify default deny and separation of duties. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Attempt privilege escalation, cross-customer job access, unauthorized command class and revoked account access. Verify denial. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Verify privileged credential expiration, revocation, replacement and recovery procedure. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Verify security audit is append-only/tamper-evident, correlates actor/vehicle/job/operation/config version, and survives restart. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Attempt audit deletion/modification and check alerting; verify local spool overflow is surfaced. `PASS/FAIL/NOT RUN` — evidence: ______
- [ ] Confirm retention/access policy and secret/PII redaction; review sample logs manually. `PASS/FAIL/NOT RUN` — evidence: ______

## Evidence bundle and sign-off

Save only evidence required for review; redact secrets, customer personal data and private certificate/key material. Include:

- Test metadata, exact hardware/software/configuration versions, hashes and deviations.
- Photos proving props removed and test configuration; never include exposed credentials.
- PX4 status/config excerpts and relevant logs; MAVLink unsigned/bad-signature/replay rejection evidence.
- Network diagram, interface/port inventory, approved packet captures or capture summaries proving the stated confidentiality boundary.
- ROS enclave/permission files with private keys removed, participant denial logs and authorized-role test results.
- Freshness/replay/restart/clock test vectors and state-transition logs.
- Watchdog, link-loss, reconnect and latch power-loss records.
- ONNX package manifest, checker/runtime output, 100-state parity report, hash/signature verification and fallback tests.
- SBOM, vulnerability scan, license decision register, and build provenance.
- Audit/RBAC tests, issue list, residual risks, reviewer disposition and SHA-256 evidence manifest.

| Sign-off | Name | Decision/date | Open findings / reference |
|---|---|---|---|
| Test lead |  |  |  |
| Independent spotter |  |  |  |
| Security reviewer |  |  |  |
| Flight/safety reviewer |  |  |  |
| Project owner |  |  |  |

**SEC-01 disposition:** `OPEN / BLOCKED / READY FOR REVIEW / CLOSED` (choose one; never mark closed while critical rows are `FAIL` or `NOT RUN`). A completed prop-off bench remains a bench result only. It does not validate prop-on flight, real-world safety, regulatory compliance, or cryptographic implementation beyond the tested configuration.

## References

- [AEROX source specification, Part 15](../AEROX%20%E2%80%93%20Autonomous%20Drone%20Delivery%20Fleet.pdf), pp. 42–43.
- [PX4 v1.16 MAVLink security hardening](https://docs.px4.io/v1.16/en/mavlink/security_hardening), [PX4 v1.16 signing](https://docs.px4.io/v1.16/en/mavlink/message_signing), and [MAVLink signing specification](https://mavlink.io/en/guide/message_signing.html).
- [ROS 2 security design](https://design.ros2.org/articles/ros2_security.html) and [Humble security tutorials](https://docs.ros.org/en/humble/Tutorials/Advanced/Security/).
- [ONNX checker](https://onnx.ai/onnx/api/checker.html), [SPDX specifications](https://spdx.dev/use/specifications/), and [CycloneDX specifications](https://cyclonedx.org/specification/).
