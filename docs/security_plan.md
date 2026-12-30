# AEROX SEC-01 security plan

**Scope:** CPU-feasible security engineering for the proposed Raspberry Pi 5 companion computer, PX4 flight controller, ROS 2 graph, fleet service, parcel handover, and frozen ONNX policy. This is a project plan and evidence template, not a security certification, compliance claim, or authorization for flight.

**Source requirements:** AEROX PDF Part 15 (pp. 42–43), `AEROX.md` §§10, 19, 20, 21, 26, and SEC-01 in `REQUIREMENTS.md`. The PDF specifically asks for MAVLink 2 signing plus a confidentiality control, frozen ONNX parity and SHA-256 evidence, SBOM/license review, a stolen-SD/replay/jammed-link threat model, and prop-off checks for watchdog, disarm-first latch, and link-loss RTL.

## Current implementation boundary

The following is verified repository behavior and must not be overstated:

| Area | Implemented software behavior | Not implemented or validated |
|---|---|---|
| Mission/ROS contract | `MissionEnvelope` validation and ROS adapter validation/republish; `TelemetryGate` can reject invalid, stale, future, duplicate, out-of-order, mismatched-frame, and unavailable acquisition-time transform data. | This is not sender authentication, cryptographic integrity, encryption, an authorization system, or production DDS security. Replay state is in-process and is not persistent across restart. |
| Handover | Simulation-only state machine has salted code digest, one-time/expiry checks, disarm and motor-zero checks, fail-closed transition behavior, and redacted in-memory audit events. | No deployed latch, durable tamper-resistant audit, access-control service, secure element, or physical fail-secure verification. Its code digest is not a substitute for a password KDF or transport security. |
| PX4/ROS | PX4 v1.16 SITL/SIH and ROS 2 Humble adapter/topic paths were exercised in simulation. | No production Pi/PX4 bridge, MAVLink signing setup, mTLS/VPN, SROS2 enclave provisioning, signing-key lifecycle, or hardware attack test. SITL success is not cryptographic evidence. |
| Policy/model | A research-only CPU Q-learning comparison exists. | No ONNX policy artifact, frozen preprocessing/scaler package, PyTorch-to-ONNX parity report, artifact signature, SBOM, or model/license audit exists. |
| Backend/RBAC | `aerox_core/operator_api.py` provides framework-independent trusted-principal role checks, customer-scoped event replay, dispatch-audit reads, and simulation-only priority E-stop events. | It does not authenticate credentials or provide FastAPI/PostgreSQL, durable audit, credential lifecycle, encrypted transport, production command broker, or UI. |

## Security objectives and boundaries

### Assets

- Flight authority: arm/disarm, mode, setpoints, mission upload, parameter changes, termination and failsafe configuration.
- Vehicle and customer data: position, routes, job identity, telemetry, parcel state, customer identity and authorization material.
- Trust material: MAVLink symmetric key, TLS private keys/certificates, ROS 2 enclave private keys, update-signing keys and recovery credentials.
- Integrity-critical artifacts: PX4 firmware/configuration, Pi OS and services, ROS packages, ONNX model, observation normalization/scaler, clamp wrapper and configuration.
- Physical safety state: motor arming, latch state, lid state, payload confirmation and emergency/failsafe behavior.
- Evidence: audit trail, model parity vectors/results, SBOM, license decisions, test logs, version/hash manifest and bench records.

### Trust zones and allowed crossings

1. **Fleet/service zone:** operator/customer clients reach an authenticated API. Customer-facing services may create/query jobs but must have no direct flight-control authority.
2. **Vehicle network zone:** Pi companion and approved fleet gateway communicate over a mutually authenticated encrypted channel (mTLS or an explicitly documented authenticated VPN). No plain HTTP or publicly reachable MAVLink ports.
3. **ROS 2 zone on the vehicle:** nodes communicate only within a configured ROS domain and approved DDS security enclaves. ROS discovery/domain separation is not authentication. Production policy must authenticate participants and encrypt/protect traffic where the selected RMW supports the required DDS Security features. Do not pass the MAVLink signing key into ROS topics or parameters.
4. **MAVLink zone:** Pi/GCS ↔ PX4 messages use MAVLink 2 signing for authentication/integrity. MAVLink signing does **not** encrypt telemetry or commands. Confidentiality is supplied separately by link-layer authenticated encryption, VPN/IPsec, or a mutually authenticated TLS tunnel on the transport that actually carries the MAVLink stream. Document exactly where encryption terminates and what remains plaintext (including serial links and logs).
5. **PX4 safety boundary:** PX4 remains the flight-control and configured failsafe authority. Pi/ROS/ML recommendations cannot override PX4 hard safety checks. The exact PX4 failsafe action on loss of each link must be configured and bench verified; do not assume “RTL” is safe without valid navigation, battery, geofence, and configuration conditions.
6. **Physical boundary:** SD card, debug connectors, USB, UART, maintenance access, companion storage, and latch wiring are physical attack paths. MAVLink signing does not protect an extracted key, a replaced SD card, compromised Pi, malicious firmware, or an exposed debug port.

### Threat model

Assume an attacker or failure may be able to observe/inject on an exposed radio/network, compromise a fleet account, replay delayed traffic, jam or partition a link, steal a vehicle/SD card, access an exposed maintenance connector, replace a model/dependency, or cause power loss/reboot. Also consider accidental operator error, stale clocks, duplicate delivery, partial rollout, and compromised software dependencies. A compromised trusted endpoint or stolen shared symmetric key can impersonate every holder of that key; signing does not distinguish individual holders.

| Threat | Impact | Planned controls | Evidence needed |
|---|---|---|---|
| Spoofed/modified MAVLink command | Unauthorized control, mode/parameter changes, unsafe action | PX4 MAVLink 2 signing enabled; reject unsigned/invalid signatures except explicitly documented PX4 exceptions; network allowlist/segmentation; verify source/system IDs and command policy at Pi | Negative unsigned/bad-signature tests on the exact PX4 build and links; configuration and packet/log evidence |
| Eavesdropping | Exposes routes, commands and telemetry | Authenticated encryption below MAVLink (VPN/IPsec or authenticated encrypted radio); mTLS for fleet/server; restrict radio coverage and local access | Capture-based check proving no readable application payload on each claimed encrypted hop; certificate validation tests |
| Replay, delay, duplicate or reordered command | Repeated unlock, stale mission/control, rollback | MAVLink signing timestamp/replay enforcement; app envelope sequence and timestamp high-water marks; mission/job nonce/idempotency; receiver monotonic clock; bounded age and clock-health checks; persist critical replay state or invalidate sessions on restart | Replayed, duplicate, delayed, reordered, reboot and clock rollback tests; logs show rejection and no side effect |
| Stolen Pi/SD card or extracted signing key | Attacker impersonates a trusted endpoint | Per-vehicle key boundary where supported; encrypted storage/secure boot/physical controls where hardware supports them; least privilege; revoke/reprovision procedure; protect SD/debug access; keep key material outside source, images, logs and backups | Theft/recovery tabletop; permissions/storage inspection; rotation/reprovision record; explicit residual risk if secrets are extractable |
| Compromised ROS node or unauthorized graph participant | Publish false telemetry or command topics | Separate ROS domain/network; SROS2/DDS Security enclave identities and permissions; least-privilege topic/service allowlists; no control authority in customer UI; independent PX4 interlocks | Unauthorized participant denied; authorized role matrix tested; inspect enclave policies and effective ROS graph |
| Fleet account/API abuse | Unauthorized job or operator action | mTLS/service identity, user authentication, role-based authorization, short-lived sessions, MFA for privileged operator actions, rate limits, explicit command allowlist and two-person/re-auth step for key provisioning where practical | Role matrix tests, denied-action records, account recovery/revocation exercise |
| Secret leakage | Vehicle takeover, customer data exposure | Secret manager or owner-only protected files/systemd credentials; unique per environment; no `.env` committed, no command-line secret, redaction in logs/crash reports; rotation and revocation runbook | Repository/history secret scan, file-mode review, redaction test, rotation drill |
| Malicious/altered ONNX or preprocessing | Unsafe or unexpected policy output | Pinned artifact hash and provenance; freeze model, input scaler, output transform and clamp together; validate model structure/runtime; parity on saved vectors; maintain conventional fallback and deterministic clamps; no runtime model download | Hash manifest, model card, parity report (100 saved states per PDF), runtime acceptance/rejection test, fallback behavior trace |
| Dependency/license/supply-chain issue | Vulnerable or undistributable software | Lock dependencies; produce SPDX or CycloneDX SBOM for Pi image and ROS workspace; scan transitive dependencies; review actual license texts/terms and assets; record exceptions and owner | SBOM, scanner output, license decision register, source/version hashes, reproducible build record |
| Jamming, packet loss, server outage, clock failure, power loss | Loss of command/control; unsafe stale action | Explicit offline state machine: reject new remote missions and handover authorizations, do not reuse stale commands, stop policy-dependent action, retain PX4 configured failsafe authority; bounded local behavior only when prevalidated; fail-secure latch; watchdog reset behavior defined | Link pull/jam simulation and bench test; recovery/reconnect test; log proves stale commands were not applied; configured PX4 failsafe evidence |
| Audit deletion/tampering | Inability to investigate command/parcel events | Append-only event schema; monotonic sequence and UTC/monotonic pairing; remote protected log sink when online; local bounded spool with integrity chain and explicit overflow alert; never log raw codes/keys | Tamper/overflow/restart tests; event chain verification; access and retention policy |

## Security controls and implementation plan

The order below is CPU-feasible until the prop-off hardware bench. Tasks do not require Isaac Sim or RTX. “Planned” does not mean implemented.

### 1. Define and version the deployment profile

- Record exact Pi OS, PX4 release/commit and board, MAVLink dialect, ROS distribution/RMW, network interfaces, service ports, boot/update method, and each communication hop.
- Draw a data-flow diagram showing endpoints, trust zone, protocol, authentication, encryption, key owner, and plaintext exposure. Include USB/serial, radio, VPN, DDS, API and logging paths.
- Declare an explicit security owner and a release approver separate from model author for each vehicle image.
- Keep simulation configuration separate from any future bench profile. No simulator defaults, test signing key, or debug endpoint may silently enter a hardware profile.

**Exit evidence:** reviewed deployment profile and data-flow diagram; port/interface inventory; explicit unresolved-risk register.

### 2. MAVLink signing, encryption and key lifecycle

- Use MAVLink 2 only on the secured control link. Provision a cryptographically random 32-byte signing key by a trusted local wired path while disarmed; do not send provisioning material over the radio or fleet API.
- Enable signing on PX4 and every authorized MAVLink peer. Test unsigned and invalidly signed input rejection, including all actual serial/network links. Document PX4’s unsigned-message exceptions for the pinned version.
- MAVLink signing supplies authenticity/integrity and replay checks; it is **not encryption**. Place the MAVLink stream inside a separately authenticated encrypted transport whenever confidentiality is required. Verify the actual tunnel/radio path; signing alone leaves command/telemetry content readable.
- Do not expose MAVLink UDP/TCP ports to public, guest, or business networks. Bind narrowly; firewall and segment; inventory every interface. Disable unused MAVLink instances and shell/FTP capabilities unless required and reviewed.
- Keys are symmetric. Limit holders, avoid one fleet-wide key, and use a per-vehicle or small blast-radius group if the exact PX4/peer design supports it. Record key ID/owner/location, not key bytes. Store with least-privilege file/device access; protect removable media and debug access.
- Define rotation: planned rotation while disarmed, signed provisioning/rotation, peer coordination, post-rotation validation, revocation, lost-key recovery, and incident response. PX4 key changes are disallowed while armed; keep spares/recovery material offline and access-controlled.
- Never place keys in git, ROS params/topics, MAVLink params, shell history, crash dumps, telemetry, ordinary logs, tickets, or unencrypted backups. Use a secret manager or protected credential file; audit permissions at startup and fail closed if required key material is absent/invalid.

**Exit evidence:** signed/unsigned acceptance matrix, exact PX4 config/build, encrypted-hop diagram and packet evidence, key custody/rotation/recovery record, and negative tests. A successful SITL topic echo is not evidence of any of these controls.

### 3. ROS 2 and companion-computer trust boundary

- Treat ROS 2 nodes as untrusted until authenticated; namespace and `ROS_DOMAIN_ID` are organizational isolation only.
- Configure SROS2/DDS Security identities, permissions and governance for the selected ROS distribution and RMW. Grant the Pi mission node only required topics/services; separate telemetry read, mission write, maintenance, and security provisioning identities. Protect private enclave files.
- Confirm DDS Security actually provides the needed participant authentication, access control and encryption in the chosen middleware/configuration. Test two unauthorized participants and a participant with read-only credentials. If a selected RMW or bridge cannot enforce the policy, isolate that link with a compensating authenticated encrypted tunnel and document the residual boundary.
- Do not equate the existing ROS JSON validator with an authenticated ROS graph. Keep MAVLink key and API credentials out of ROS messages.
- Disable ROS CLI/debug access on a deployed image or restrict it to maintenance mode with physical authorization. Keep discovery and DDS ports inside the vehicle network.

**Exit evidence:** enclave policy and permissions, identity inventory, tests showing unauthorized publish/subscribe/service calls fail, encrypted traffic evidence for the selected RMW, and a network-port inventory.

### 4. Replay, freshness, sequence and clock discipline

- At each command receiver, validate schema/version, sender identity, mission/job identity, monotonic sequence, creation time, expiry, and expected state before side effects. Reject duplicate, older, future, expired, wrong-clock-domain, malformed, and mismatched mission messages.
- Make non-idempotent requests (unlock, arm/mode change, reservation, parcel removal) idempotent by unique operation ID and durable consumed-state. Persist replay/consumed-state atomically before acknowledging success. On restart without trustworthy state, invalidate outstanding authorization and require a fresh session.
- Use MAVLink signing timestamps for link replay protection; do not assume this replaces application-level request IDs or mission expiry. Ensure clock synchronization/monotonic clock behavior and define behavior after clock reset, RTC loss, or large time discontinuity.
- Existing `TelemetryGate` rejects duplicate/out-of-order/freshness cases in its process. `OperatorService` adds in-memory, ordered, customer-scoped event replay and idempotent simulated E-stop records. Add persistent sequence/idempotency state and authenticated source binding before relying on either across process restarts or hostile networks.

**Exit evidence:** unit/property tests and integration traces for replay, delayed packets, sequence wrap/restart, duplicate authorization, clock rollback, future timestamps, stale data and application retries. Show rejected inputs caused no state transition.

### 5. Secrets, roles and audit

- Define roles: `customer` (own job/read-only status), `operator` (dispatch/hold/cancel within policy), `maintainer` (diagnostics/config while physically authorized), `security_admin` (identity/key/cert provisioning and revocation), and `auditor` (read-only evidence). Separate machine identities from people; default deny; no shared operator accounts.
- Make customer API unable to publish flight-control ROS topics or MAVLink messages. Put a narrow command broker between fleet API and vehicle; broker validates role, command allowlist, state/interlocks, idempotency and audit before forwarding.
- Protect credentials with least privilege, MFA on privileged service accounts where available, short-lived credentials, revocation and rotation. No secrets in source, image layers, ROS params, CI logs or common telemetry.
- Audit actor/service identity, vehicle/job, operation ID, command class, authorization decision, reason, sequence/time, previous/new state, result and artifact/config version. Do not log unlock code, key, bearer token, raw private data, or complete sensitive payload. Use tamper-evident remote storage and alert on local spool overflow. Document retention and access.

**Exit evidence:** role/permission matrix, API and command-broker negative tests, audit schema and redaction tests, credential revocation exercise, and tamper/overflow tests. The current service core has unit-tested in-memory RBAC and event records; production authentication, persistence, transport, revocation and tamper resistance remain unimplemented.

### 6. Frozen ONNX artifact and software supply chain

- Do not claim model security until a deployable policy exists. The current CPU Q-learning experiment is not an ONNX release artifact.
- Package the ONNX graph, external tensor data, exact observation order/units, scaler means/stds, normalization code, output transform, clamp bounds, model version, exporter/runtime versions, opset, and source training commit as one immutable release unit.
- Compute SHA-256 for every artifact and a manifest; sign the manifest with a release key kept separate from the MAVLink key. At startup, verify signature/hash before loading; refuse the model on mismatch, missing file, unsupported opset, shape/type mismatch or external-data path escape. Keep the deterministic conventional controller/fallback and safety clamps active; no model can directly override hard interlocks.
- Run `onnx.checker`, verify external data paths, load with the exact target ONNX Runtime version, then compare source framework and ONNX Runtime on at least the PDF’s 100 saved flight states plus boundary/adversarial inputs. Define numeric tolerance before measurement; include max/mean absolute and relative error, differing decisions, NaN/Inf/out-of-range cases, latency and model hash. Checker success alone proves neither parity nor safe behavior.
- Generate an SPDX or CycloneDX SBOM for source/runtime/image and ROS dependencies, including transitive components, versions, hashes, supplier, license expression and vulnerability scan timestamp. Keep separate inventories for model weights, training data, third-party assets and simulator-only assets.
- Review actual license texts and redistribution obligations. Record permissive/copyleft/proprietary/unknown decisions, notices/source-offer obligations where applicable, model/data provenance, owner and disposition. Do not infer legal permission solely from a package name or scanner label; send unresolved terms for legal review.
- Pin dependencies and build from a clean lockfile/container/image recipe. Record artifact hashes and compiler/build inputs. Scan for known vulnerabilities, review findings and document accepted exceptions with owner/expiry. Sign release manifests and verify signature in deployment.

**Exit evidence:** immutable model package + hashes, 100-vector parity report, runtime compatibility report, SBOM, license decision table, vulnerability report, release signature verification and fallback/clamp tests.

### 7. Offline, link-loss and degraded-mode behavior

- Loss of fleet/API: reject new missions and customer handover authorizations; preserve the last accepted job only if its local expiry/state checks remain valid; do not execute queued stale commands on reconnect. Require deduplication and reauthorization before resuming.
- Loss of Pi↔PX4 MAVLink: PX4’s configured failsafe owns vehicle response. Configure/test the exact action per link and state. RTL is conditional on navigation, energy and geofence health; otherwise use the specifically configured safe action. Pi must not claim authority if link is absent.
- Loss of ROS/DDS: stop consuming untrusted/stale data and suppress new command outputs; the flight controller’s independent behavior remains. Rejoin requires fresh participant authentication and new sequence/session state.
- Loss of clock trust, required sensor freshness, model integrity, storage integrity, or watchdog health: inhibit new arming/mission/handover actions and enter documented degraded state. Never unlock on ambiguous power, network, latch, motor or aircraft state. Parcel latch defaults locked, but the physical latch design must make this true under power loss and be tested.
- Link jamming cannot be prevented by signing or encryption. Detect loss, avoid repeated unsafe retries, select configured failsafe, and alert/store a bounded local event record when possible. Reconnection does not automatically replay commands.

**Exit evidence:** transition table by link/state, configuration review, injected-loss logs, watchdog reset behavior, restart/reconnect replay test, and prop-off checks. Do not assert flight-safe behavior from this plan alone.

## CPU-feasible work sequence and exit gate

1. **Inventory and data flow:** create deployment-specific inventory/diagram and classify assets/links.
2. **Software tests:** extend existing contract/replay tests for persistent/idempotent command handling, clock reset, restart and unauthenticated source; `tests/test_operator_api.py` already covers service-level roles, customer scope, event replay and E-stop idempotency.
3. **Artifact pipeline:** create frozen model package only after policy choice; add parity/hashes, SBOM/license/vulnerability outputs and reproducible build metadata.
4. **ROS/MAVLink configuration work:** define exact pinned versions and configuration, generate identity/permission artifacts offline, and test cryptographic behavior in SITL before hardware.
5. **Threat-driven integration:** exercise unauthorized peers, stale/replayed commands, secret-redaction, service outage, network partition, model tamper and recovery. Save raw logs and hashes.
6. **Prop-off bench:** execute `security_bench_checklist.md` with physical operator, independent spotter, and recorded configuration. No propeller installation during these checks.
7. **Review:** security owner reviews residual risks; flight/safety owner verifies any control-path/failsafe impact; project owner accepts or rejects each residual item. Any failed or untested critical control keeps SEC-01 open.

SEC-01 may be marked complete only after all applicable software, cryptographic, artifact, license, and prop-off acceptance evidence is attached and reviewed. Completion of this checklist is not a compliance claim and does not establish real-world safety or permission to fly.

## Authoritative references

- [AEROX source specification, Part 15](../AEROX%20%E2%80%93%20Autonomous%20Drone%20Delivery%20Fleet.pdf) (local project source, pp. 42–43).
- [PX4 MAVLink security hardening](https://docs.px4.io/v1.16/en/mavlink/security_hardening) and [PX4 MAVLink message signing](https://docs.px4.io/v1.16/en/mavlink/message_signing). Confirm the chosen release docs against the deployed PX4 tag; signing defaults and accepted-message exceptions are version-specific.
- [MAVLink 2 message signing specification](https://mavlink.io/en/guide/message_signing.html).
- [ROS 2 security design](https://design.ros2.org/articles/ros2_security.html) and [ROS 2 security tutorials](https://docs.ros.org/en/humble/Tutorials/Advanced/Security/).
- [ONNX model checking quick start](https://onnx.ai/get-started.html) and [ONNX checker API](https://onnx.ai/onnx/api/checker.html).
- [SPDX specifications](https://spdx.dev/use/specifications/) and [CycloneDX specifications](https://cyclonedx.org/specification/).
- [NIST SP 800-218 Secure Software Development Framework](https://csrc.nist.gov/pubs/sp/800/218/final) as a planning reference, not a claim of conformance.
