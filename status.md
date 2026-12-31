# AEROX implementation status

Last updated: 2026-12-30

Status values: `NOT_STARTED`, `IN_PROGRESS`, `BLOCKED`, `IMPLEMENTED`, `TESTED`, `PASSED`, `FAILED`.

## Milestone 0 – foundation

- [x] Read the complete 48-page PDF baseline specification — `PASSED`
- [x] Read the complete `AEROX.md` extension specification — `PASSED`
- [x] Inspect local operating system, Python, ROS, GPU, RAM, and storage — `PASSED`
- [x] Record local compatibility limitations — `IMPLEMENTED`
- [x] Establish simulator-independent repository structure — `IMPLEMENTED`
- [x] Create dependency isolation metadata — `IMPLEMENTED`
- [x] Create configuration system — `IMPLEMENTED`
- [x] Create project architecture and command documentation — `IMPLEMENTED`
- [x] Establish automated tests — `TESTED`
- [x] Add PDF-to-code requirements traceability matrix covering Parts 0–16 and Stage A/B criteria — `IMPLEMENTED`

## Milestone 1 – core models

- [x] Versioned 14-field mission contract — `TESTED`
- [x] Typed metadata envelope and validation — `TESTED`
- [x] SI units and ENU/NED transformations — `TESTED`
- [x] Simulation and monotonic clock abstraction — `TESTED`
- [x] Configuration validation — `TESTED`
- [x] Lightweight quadcopter physics — `TESTED`
- [x] Analytical energy model — `TESTED`
- [x] Payload acceptance/refusal rules — `TESTED`
- [x] Sensor noise, bias, latency, and dropout model — `TESTED`
- [x] Deterministic safety interlocks — `TESTED`
- [x] Seven-category fault injection monitor — `TESTED`
- [x] Secure parcel handover state machine — `TESTED`
- [x] Atomic ChargeNet reservation model — `TESTED`
- [x] Explainable dispatch eligibility and selection — `TESTED`
- [x] Dispatch input validation, unique identities, route/reserve hard gates, and JSON audit snapshots — `TESTED`; full mission contract/event persistence remains open
- [x] Thread-safe ChargeNet token/lease/occupancy checks, including expiry before activation — `TESTED`; in-memory only
- [x] Fictional PAD_A/PAD_B/WAIT_1 ChargeNet site, low-SoC queue, pad-fault reassignment, and logical-tick watchdog scenarios — `TESTED` (no database persistence)
- [x] A*, Dijkstra, and full-replan CPU occupancy-grid baselines with measured path metrics — `TESTED`; not D* Lite/RRT*/MPC
- [x] Deterministic ENU separation guard with synchronized timestamps, closest-approach prediction, and stale/missing-track hold — `TESTED`; no PX4 command integration
- [x] Framework-independent operator service core for trusted-principal RBAC, scoped replay, dispatch audit and simulation-only E-stop — `TESTED` (no credential authentication, HTTP app or database)
- [x] Atomic in-process drone/job claims, validated lifecycle updates, and idempotent retries — `TESTED` (not durable or cross-process)
- [x] Configurable economics model for caller-provided monetary assumptions — `TESTED` (no market-price claims)
- [x] Telemetry freshness, duplicate, ordering, frame, and image-time transform gate — `TESTED`
- [x] Mission lifecycle transition validation — `TESTED`
- [x] Deterministic maintenance READY/WATCH/GROUNDED assessment — `TESTED`
- [x] Seeded discrete-event delivery arrival simulation — `TESTED`
- [x] Diagonal covariance prediction and measurement fusion — `TESTED`
- [x] Multi-sensor timestamp skew rejection — `TESTED`
- [x] Lightweight delivery, handover, return, and charging round trip — `TESTED`
- [x] Conventional takeoff, hover, waypoint, landing, and cancellation baseline — `TESTED`
- [x] 3D rigid-body plant with motor lag, CoM offset, wind-relative drag, and bounded attitude — `TESTED`
- [x] Cascaded waypoint controller integrated with 3D plant across payload, CoM, wind, and yaw — `TESTED`
- [x] Synthetic belly-camera precision landing and blocked-pad controlled return — `TESTED`
- [x] 0.35 kg loaded crosswind delivery, synthetic camera landing, parcel handover/relock, empty return, blocked-pad abort, and injected gust-threshold safe return — `TESTED` (CPU plant; gust impulse, hardware latch/parcel and PX4/Isaac remain untested)
- [x] Fourteen-sensor manifest, seeded streams, sensor health, fusion, and no-RF Remote ID stub — `TESTED`
- [x] Six-case handover red-team software tests — `TESTED`
- [x] Handover interruption, latch, payload, armed-state checks and redacted audit — `TESTED`
- [x] Seven-category signal injection, streaming detection, recovery routes, confusion metrics, latency, and false alarms — `TESTED` (synthetic signals and simulation only)
- [x] Fleet/charger discrete-event twin and seeded Monte Carlo report — `TESTED`
- [x] Spatial demand assignment, route-relative wind, and optional hub-local drone/charger pools — `TESTED` (no inter-hub repositioning)
- [x] Reproducible partial Stage A evidence bundle with checksummed manifest — `TESTED`; not a seven-criterion gate pass
- [x] Stage B CPU scenarios for separation, give-way, five reservation conflicts, dispatch, return item, NFZ, wind, and maintenance — `TESTED`; ROS isolation criterion remains incomplete
- [x] ROS/PX4/Isaac version and host compatibility notes — `IMPLEMENTED`
- [x] PDF and AEROX.md traceability matrix covering Stage A/B criteria — `IMPLEMENTED`
- [x] ROS 2 Humble mission-envelope transport/validation bridge — `TESTED` (JSON `std_msgs/String`, no frame transform or flight authority)
- [x] PX4 1.16 ROS message package — `TESTED` (commit `392e831`, builds and imports on Humble)
- [ ] Isaac Sim adapter — `NOT_STARTED` (target system: Ubuntu 24.04 + RTX)
- [x] PX4 v1.16.0 POSIX SITL firmware build — `TESTED` (binary built and run with built-in SIH)
- [x] PX4 v1.16 SITL ↔ Micro XRCE-DDS Agent v2.4.3 ↔ ROS 2 Humble smoke integration — `TESTED` (built-in SIH and headless Gazebo Iris; live PX4 status topics received)
- [x] Two concurrent PX4 SIH instances with isolated ROS namespaces and live status samples — `TESTED` (namespace plumbing only; no separation or give-way scenario)
- [x] Two concurrent PX4 Gazebo Iris instances with isolated `/px4_1` and `/px4_2` status and local-position topics — `TESTED` (no shared-frame trajectory or separation/give-way proof)
- [x] U.S. regulatory overview from FAA/OIRA primary sources — `IMPLEMENTED` (dated planning matrix, not legal/compliance advice)
- [x] Security plan and prop-off bench checklist — `IMPLEMENTED` (no security or hardware validation)
- [x] Deterministic Stage B scenario JSON and SHA-256 manifest — `TESTED`; six of seven software checks pass, runtime B1 remains open
- [x] PX4 Gazebo Classic plugin build and headless Iris SITL/uXRCE smoke check — `TESTED` (PX4 connected on TCP 4560; ROS received `vehicle_status_v1` with pre-flight checks passing)
- [ ] Runtime-integrated Stage B separation, intruder give-way, NFZ, return-item, and charging scenarios — `IN_PROGRESS` (CPU software scenarios and topic smokes exist; common-frame separation trace is absent)
- [x] Held-out tabular RL versus conventional hover-tracking comparison — `TESTED` (research-only lightweight plant with noisy/delayed feedback; conventional completed 12/12, RL 1/12 and had higher tracking error)

## Evidence

- Command: `python3 -B -m unittest discover -s tests -v`
- Result: 206 core tests passed in 9.589 seconds. Six ROS adapter tests passed; `colcon build --packages-select px4_msgs aerox_ros2` finished.
- Environment: Ubuntu 22.04.5, Python 3.10.12, ROS 2 Humble present; NVIDIA driver unavailable in current workspace.
- ROS adapter: six contract tests pass; `colcon build --packages-select aerox_ros2` finishes, and a live valid-envelope forward / invalid-envelope drop check passed. That in-process contract check emitted UDP sandbox warnings; separate PX4 uXRCE runtime checks established live DDS transport.
- PX4: `make px4_sitl_default -j2` built `build/px4_sitl_default/bin/px4` from the pinned v1.16.0 checkout using `.venv-sitl`; incremental build and `px4 -h` smoke check succeeded. `px4_msgs` commit `392e831` and `aerox_ros2` build together. Micro XRCE Agent v2.4.3 built from tag commit `7362281`. With PX4's built-in SIH and `ROS_DOMAIN_ID=74`, the agent established a client session, ROS discovered `/fmu/in/*` and `/fmu/out/*`, and `ros2 topic echo /fmu/out/vehicle_status_v1 --once` returned a live sample. This is PX4 SITL/uXRCE transport evidence, not Gazebo, Isaac, flight, or safety-gate evidence.
- Saved smoke summary: [`docs/evidence/px4_uxrce_smoke.md`](docs/evidence/px4_uxrce_smoke.md).
- Saved two-instance summary: [`docs/evidence/px4_multi_instance_smoke.md`](docs/evidence/px4_multi_instance_smoke.md).
- Gazebo Classic: all 143 PX4 plugin targets compiled and linked using GStreamer development packages extracted to ignored `.local-deps/gstreamer-dev`; no system packages were installed. Headless Iris SITL connected to Gazebo on TCP port 4560, started the uXRCE client, and returned a ROS `vehicle_status_v1` sample with `pre_flight_checks_pass: true`. See [`docs/evidence/px4_gazebo_smoke.md`](docs/evidence/px4_gazebo_smoke.md).
- Two-Iris Gazebo Classic smoke check: both PX4 processes returned status (`system_id` 2 and 3; preflight true; failsafe false) and valid local-position estimates in distinct ROS namespaces. The launch script requested world Y positions 3 m and 6 m; local estimator positions are not a common world frame. See [`docs/evidence/px4_multi_gazebo_smoke.md`](docs/evidence/px4_multi_gazebo_smoke.md).
- Dispatch registry, economics model, regulatory overview, and security planning docs were added. The registry remains in-memory; economics uses caller-supplied assumptions; regulatory/security documents are not operational approvals or validation.
- Evidence command: `python3 -m aerox_core.evidence.stage_a --output artifacts/stage_a --seed 42`
- Refreshed Stage A JSON contains the loaded crosswind round-trip, blocked-pad safe return, and injected gust-threshold safe-return scenario traces. Its SHA-256 manifest verified after generation.
- Stage B software evidence: `python3 -B -m aerox_core.evidence.stage_b_report --output artifacts/stage_b`; generated manifest was verified. It reports 6/7 CPU checks and keeps the gate `IN_PROGRESS`.
- Full core suite: `python3 -B -m unittest discover -s tests -v` — 206 passed after dispatch, ChargeNet, planner, separation guard, evidence, assignment, economics, integrated mission, and operator service additions.
- Evidence records sensor suite, seven-category fault trials, six handover cases, precision landing, lightweight round trip, research-only held-out RL comparison, Stage B scenarios, and per-hub resource capacity. It is labeled `SIMULATION RESULTS`, documents limitations, and writes a SHA-256 manifest.
- Stage A and Stage B gates remain `IN_PROGRESS`; the evidence bundle does not claim either passed.

## Next executable tasks

1. Capture common-world Gazebo trajectories and verify fleet conflict/give-way decisions against concurrent instances; the CPU coordinator has focused tests, but live common-frame traces are absent.
2. On Ubuntu 24.04 + RTX, implement and verify Isaac Sim/Pegasus adapters; this CPU host cannot run them.
3. Improve the offline RL study before moving it to Isaac Lab/PX4/PID: noisy/delayed-feedback RL completed only 1/12 held-out hover trials versus 12/12 for conventional control.
4. Extend Stage B to end-to-end aircraft/charger execution, then write remaining Stage A/B gate artifacts.

## CPU workstream update (2026-12-30)

- [x] Added CPU fleet coordinator for common-frame pairwise separation assessment and deterministic give-way decisions. Focused tests: 4 passed. Output is decision data and does not command aircraft.
- [x] Added sequential dispatch-to-delivery-to-return-to-ChargeNet scenario and Stage B evidence record. Focused tests: 3 passed. Charging duration and battery state changes are not modeled.
- [x] Tightened operator mission replay and dispatch audit authorization, including filtering before pagination. Focused operator tests: 12 passed. Credential authentication and durable persistence remain outstanding.
- [ ] Validate pair coordination with concurrent Gazebo/PX4 common-world trajectories and record runtime minimum separation.
- [ ] Add charging duration and battery-state transitions to the fleet charging scenario.
- [ ] Add durable operator event persistence and transport authentication.


## 2026-12-30 single drone

LOW_RESOURCE single launcher and live USD scene implemented. Four integrated
mission tests passed. CPU delivery completed, blocked pad returned and aborted,
and 0.65 kg was refused before launch. After merging same-tick motor stop
observations, Isaac 5.1 headless run d34dab2e50274f79aa7c2c9eb0db3fb8
completed with 1557 decoded envelopes and strictly increasing timestamps.
Kit logged GPU creation failure in the sandbox. Only CPU dynamics and
headless scene updates confirmed. Desktop rendering and PX4/Pegasus
integration remain open. See docs/commands.md.

## Native single drone follow-up, 2026-12-30

Isaac 5.1 CPU PhysX completed the 0.20 kg round trip (4f58b6c0993b4f8dbd799c2b493cbfcb,
1550 samples). With 0.50 kg and a blocked destination the controller returned
and aborted delivery (85cdb8c632b6438f890018f9f335404f). The controller uses
ideal state feedback, software touchdown and synthetic guidance. The live
CPU telemetry pipe reached the Jazzy publisher. DDS sockets were denied.
RTX capture and rendering remain unverified without GPU access. PX4,
Pegasus and XRCE are missing locally. The separate Pegasus launcher and
PX4 observer remain unverified. Stage A is open.

## Five-pad circuit

Single mode now defaults to two pickups, two deliveries and an empty return.
CPU and headless PhysX completed the route. PhysX evidence is in
artifacts/single/8316f18cb6ae4f339718d9e3c87d6c73. A custom four-pad CPU
route completed. Blocking the first delivery returned the drone to its pickup
pad and aborted. Tray motion is scripted. Desktop framing remains unverified.

## Dispatch launch fix
Reproduced duplicate home rejection before Isaac startup. Removed the
redundant return coordinate and retained browser launch logs. The corrected
A to D route with 250 g completed headless PhysX including automatic return
(e2777bae8386412584966e671bfa2a22). The native --console panel and idle
scene constructed headlessly. Desktop rendering and click interaction
remain unverified.

## Pickup weight checks

CPU runs accepted B, C, D, G and H and refused E and F. Headless PhysX
run d5c5a3c5cb9f4b9a9d7d935ab1ec2363 landed at E, recorded 520 g, and
returned to A with zero payload throughout. Native desktop notice and
audible speech remain unverified. The scale is a simulated inventory reading.

## Urban investor-demo foundation (2026-12-31)

- [x] Added a seeded low-resource Ottawa-inspired block sketch with capped pedestrian, car and tree paths and route loop.
- [x] Added matched conventional/reactive-hybrid 2D navigation scoring and deterministic JSON plus SHA-256 evidence command.
- [x] Added tabular local-heading residual training with seeded Gaussian range/bearing/speed noise, two-step observation delay, 4% dropout, and held-out seed scoring; focused urban tests passed (3 tests).
- [x] Added a bounded 0.25 m/s learned XY residual hook to waypoint phases of the CPU 6-DOF flight loop; invalid residuals fail closed. Urban evidence includes three held-out 6-DOF runs and GT-only clearance/contact scoring.
- [x] Switched policy observation generation to a 64x48 synthetic front-camera RGB renderer and color-blob detector; 17 focused camera/navigation/urban tests passed.
- [x] Added matched conventional 6-DOF CPU flight records beside trained-policy runs for held-out seeds 17/29/43; trained policy lowers contacts on two seeds and raises them on one, so outcome is mixed.
- [x] Camera detector now separates 8-connected same-class obstacle blobs; focused camera tests (8) pass and evidence report regenerated.
- [x] Added an aligned sparse synthetic depth image for camera-based range; nine camera tests pass. On current three seeds the trained policy has better minimum clearance but more contact incidents than conventional, so it does not yet improve overall avoidance.
- [x] Corrected camera-bearing frame conversion and increased training penalties for contact/close clearance; 13 focused camera/urban tests pass. Updated 6-DOF results remain mixed (6/6/9 trained contacts vs 6/5/4 conventional on seeds 17/29/43).
- [x] Corrected the learned residual adapter to offset the nominal controller reference, then evaluated eight held-out seeds. All runs completed; trained policy averaged 6.25 contact incidents vs 5.38 conventional, while mean minimum clearance improved from -0.67 m to -0.52 m. This is not an overall avoidance improvement.
- [x] Added `--live-training` episode progress output (24 flushed updates per run) including seed, contact steps, route completion, path length and Q-state count; urban tests passed and live mode completed.
- [x] Added separate 6-DOF curriculum-gate evaluation on seeds 301/307/313. Current policy fails all three (5/6/3 contacts and negative clearance), so report decision is `hold_stage`; urban tests passed.
- [x] Increased 6-DOF training to two episodes per stage and ten gate seeds per stage with a 90% threshold. Stage 1 passed 10/10, stage 2 passed 9/10, stage 3 passed 0/10 and correctly held; separate full-traffic gate remains 0/10.
- [x] Documented deterministic synchronous actor–learner process-pool design, curriculum gates, resource limits and acceptance criteria in `docs/learning/parallel_urban_rl_design.md`; process-pool implementation remains pending.
- [x] Added focused unit cases for deterministic scene generation, bounded paths and report reproducibility.
- [ ] Improve collision avoidance: the 6-DOF trained-policy runs completed but reported contact incidents and negative clearance on all three held-out seeds.
- [ ] Replace synthetic color-blob detections with timestamped, richer camera/depth perception and compare on matched seeds; current 6-DOF run still reports contact incidents.
- [ ] Connect scenario assets and overlays to Isaac single-drone runtime; no visual or phone-order workflow changes yet.
- [ ] Profile the target host and tune visual/entity limits; this CPU scorer is not a rendering benchmark.

## Planned urban route experiment

The revised pad, climb and mapped tree bypasses changed the task. All three stage gates and the separate traffic gate passed 10/10 on this profile. Eight paired CPU scenarios completed without contacts for both planned controllers. Conventional averaged 64.68 s versus 65.34 s with RL. Original low-route contacts totaled 43 conventional and 41 with the revised residual. No independent RL advantage established. The camera now runs at 10 Hz with class priors and goal-relative bearings. Q updates use 3D clearance and the previous leg target. Evidence generated in artifacts/urban_planned in 22.98 s. Updated the previous fixed hold expectation for this profile. Unit suite not rerun.

## Isaac urban loop

Added --urban with seed selection, optional hybrid training, scripted traffic,
trees, streets, houses, camera switching and telemetry. Seed 17 completed
on CPU and headless Isaac (a13a9f522b264bd7acfb504672f7ea1c), zero analytic
contacts and 0.80 m minimum clearance. Kit reported unavailable graphics
and a read-only material cache. Desktop views and hybrid launch are unverified.
This loop carries no parcel.

## Interactive pilot

Added --pilot browser controls, voice transcription and optional speech
feedback, a local Ollama suggestion endpoint, and a live waypoint callback
for the urban loop. No local model weights or Ollama executable found.
Interactive controls, voice, model and flight behavior have not been tested.

## Pilot local mapping

Pilot mode now starts without tree coordinates or precomputed bypasses.
Simulated range scans feed an occupancy grid, buffered A* replanning and
a clickable browser map. Street echoes are display only. Exact pose is
assumed. CPU and Isaac interactive behavior have not been verified.

## Experimental depth and planar SLAM

Added --slam to the pilot with four Isaac depth render products, a CPU
ray option, velocity prediction and bounded scan-to-map XY registration.
Map and live guidance use the pose estimate. Status and result records
include tracking diagnostics. Heading and altitude are assumed known.
Inspected the installed Isaac 5.1 Replicator interfaces. No NVIDIA device
is visible here. Neither launch path has been runtime verified.

## First RTX capture fix

Run 5b47391ff5c7426fab6fecf7d76d634b ended at 4.44 s on the first eligible
capture tick. Repaired cloud initialization, optical-axis projection, ENU
orientation, estimated-pose fusion and pilot overlay scale. Count one
panorama per update. Python exceptions now write error.log in the run folder.
Three mock panoramas integrated, 17 navigation and camera tests passed,
and an in-process CPU seed 17 SLAM circuit completed in 61.38 simulated
seconds with zero contacts. Browser sockets and real RTX were unavailable.
Full core suite rerun before push: `python3 -B -m unittest discover -s tests -v`
— 252 tests passed in 57.704 seconds.

## Pilot map height selection

Added browser-specific RTX voxel layer selection and Follow drone.
Each capture publishes a detached height index. The panel requests
one layer per poll. Browser and GPU operation remain unverified.
