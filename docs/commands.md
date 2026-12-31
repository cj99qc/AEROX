# Commands

```bash
python3 -B -m unittest discover -s tests -v
python3 -B -m aerox_core.demo
python3 -B -m aerox_core.evidence.stage_a --output artifacts/stage_a --seed 42
python3 -B -m aerox_core.evidence.stage_b_report --output artifacts/stage_b
```

The Stage A and Stage B evidence commands each write JSON and a SHA-256 manifest. Reports label generated measurements `SIMULATION RESULTS` and identify runtime criteria they do not demonstrate. Stage A now includes a 0.35 kg crosswind loaded delivery/empty return plus blocked-pad and injected gust-monitor safe-return traces. Stage B records six passing CPU software checks; its concurrent runtime separation criterion remains incomplete.

### Urban single-drone navigation prototype

```bash
python3 -B -m aerox_core.evidence.urban_demo --output artifacts/urban_demo --seeds 17 29 43
python3 -B -m aerox_core.evidence.urban_demo --output artifacts/urban_demo --seeds 17 29 43 --live-training
```

This emits deterministic compact-block scenario descriptions and matched conventional 6-DOF, trained 6-DOF, exact-position reactive-oracle and trained tabular 2D results. Policy observations come from a 64x48 synthetic RGB obstacle renderer and 8-connected color-blob detector that keeps separate same-class objects, plus an aligned sparse synthetic depth image for range; noisy/delayed range and bearing and estimated class speed feed the policy. This is a lightweight perception prototype, not a trained vision model. The conventional controller clamps and flight interlocks remain active. The map is Ottawa-inspired illustrative geometry, not surveyed data. 6-DOF clearance uses synthetic obstacle volumes and ground-truth scoring; it is not flight validation. The 2D `collisions` field counts penetrating simulation steps; the 6-DOF field counts contact incidents.

Add `--live-training` to print one flushed status line after each episode (episode count, training seed, contact incidents, route completion, minimum clearance and Q-table size). Evidence files are written after all training and held-out evaluation finishes.

Reproduce the planned-route comparison with the following command.

```bash
python3 -B -m aerox_core.evidence.urban_demo --output artifacts/urban_planned --seeds 17 29 43 59 71 83 97 109 --live-training
```

The 6-DOF gates now assess a revised route. Both controllers use a simulated median pad (-12, -5), climb to 4.6 m before moving horizontally, and insert lateral bypasses around known trees within radius + 1.5 m of a direct leg. This heuristic assumes a static tree map and the default traffic lanes. It does not certify arbitrary routes. Each flight record includes the actual route and altitude. The legacy records retain the old origin (0, 0), destination (-12, -4) and 1.5 m cruise for comparison. The revised residual is trained on the planned route only. The 2D scores remain separate diagnostics.

The 6-DOF policy samples at 10 Hz with two samples of delay and holds commands between updates. The camera looks along the goal direction and uses class speed priors. Its horizontal projection ignores altitude. Scoring uses a point aircraft and synthetic obstacle volumes. The full gate decision requires all three stage gates too.

The shared Q policy now updates online during 6-DOF CPU flight episodes (two training episodes per stage by default). The staged curriculum runs one static obstacle, one moving person, then full traffic, with ten dedicated gate seeds after each stage. A gate passes when at least 90% of flights complete with zero contact incidents and at least 0.5 m minimum clearance; a failed stage gate stops progression. The report also runs a separate ten-seed full-traffic 6-DOF gate. Gate seeds are distinct from training and headline held-out seeds.

The planner baselines are importable from `aerox_core.navigation_baselines`: `OccupancyGrid`, `astar`, `dijkstra`, and `FullReplanBaseline`. They benchmark synthetic 2D occupancy grids only. They do not implement D* Lite, RRT*, MPC, perception, or flight control.

PX4 v1.16.0 source and build tools are isolated under `.local-deps/PX4-Autopilot` and `.venv-sitl`:

```bash
source .venv-sitl/bin/activate
make -C .local-deps/PX4-Autopilot px4_sitl_default -j2
```

This command builds the POSIX SITL binary. The pinned Micro XRCE-DDS Agent v2.4.3 is built locally under `.local-deps/Micro-XRCE-DDS-Agent/build/MicroXRCEAgent`. Built-in SIH, two isolated SIH instances, one headless Gazebo Classic Iris, and two Gazebo Iris instances each returned PX4-to-ROS topic samples. Detailed run records are in `docs/evidence/`; the two-Iris result does not prove separation or give-way.

Terminal 1:

```bash
.local-deps/Micro-XRCE-DDS-Agent/build/MicroXRCEAgent udp4 -p 8888
```

Terminal 2:

```bash
cd .local-deps/PX4-Autopilot/build/px4_sitl_default
source /opt/ros/humble/setup.bash
ROS_DOMAIN_ID=74 PX4_SIM_MODEL=none ./bin/px4 -i 0 -w "$PWD"
```

Terminal 3:

```bash
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
ROS_DOMAIN_ID=74 ros2 topic list
ROS_DOMAIN_ID=74 ros2 topic echo /fmu/out/vehicle_status_v1 --once
```

The status topic should return a PX4 `VehicleStatus` sample. `PX4_SIM_MODEL=none` runs PX4's built-in SIH, not Gazebo Classic. The ROS contract bridge in `ros2_ws/src/aerox_ros2` remains a separate JSON envelope validator; the PX4 topic smoke check does not give it flight authority.

On this CPU host, GStreamer development packages were downloaded and extracted to the ignored `.local-deps/gstreamer-dev` directory because system package installation is unavailable. With the repository root as the current directory, build the Gazebo Classic plugins and run headless Iris with:

```bash
source /opt/ros/humble/setup.bash
export PKG_CONFIG_PATH="$PWD/.local-deps/gstreamer-dev/root/usr/lib/x86_64-linux-gnu/pkgconfig${PKG_CONFIG_PATH:+:$PKG_CONFIG_PATH}"
.venv-sitl/bin/ninja -C .local-deps/PX4-Autopilot/build/px4_sitl_default sitl_gazebo-classic
```

In a separate terminal, start the agent and then run:

```bash
source /opt/ros/humble/setup.bash
HEADLESS=1 .venv-sitl/bin/ninja -C .local-deps/PX4-Autopilot/build/px4_sitl_default gazebo-classic_iris
```

Read `/fmu/out/vehicle_status_v1` from ROS 2. The full reproduction and observed fields are in [`evidence/px4_gazebo_smoke.md`](evidence/px4_gazebo_smoke.md). A fresh checkout needs PX4's pinned submodules, `px4_msgs`, the XRCE agent, and GStreamer development packages prepared again; `.local-deps` is machine-local and ignored.

For the RTX host, create a separate environment for Isaac Sim and keep its Python packages isolated from the core environment. Do not uninstall or replace an existing ROS installation.


## Single drone on the low resource profile

From AEROX-master run one of these commands.

```bash
bash scripts/isaac.sh single
bash scripts/isaac.sh single --headless
bash scripts/isaac.sh single --cpu --payload 0.50
bash scripts/isaac.sh single --cpu --blocked
```

The first two use standalone Isaac 5.1.0 at ~/isaacsim or ISAACSIM_PATH.
The first opens a following camera and closes after landing. The second
updates USD without a window. CPU mode omits Kit. The single mode skips
the migration inventory gate. On this host the RTX 4060 has 8188 MiB,
driver 580.196.07 and about 16 GB system RAM. The full profile still
checks for 16000 MiB VRAM and 32 GB RAM. Headless success cannot establish
desktop rendering support.

The AEROX CPU controller and six degree of freedom plant advance at 50 Hz.
Isaac displays the live ENU pose and rotor speeds at 25 Hz. The default circuit starts empty at the blue hub and makes two deliveries.
Orange pads hold a parcel each. Teal pads receive them. The drone lands
and stops its motors before each animated tray transfer. Payload is 0.20 kg
per loaded flight. The final flight returns empty to the hub.

For three deliveries use seven locations including home.

```bash
bash scripts/isaac.sh single --physx --route '0,0;4,0;7,3;5,6;1,7;-3,5;-4,1'
```

Use east,north metres starting at 0,0. Keep pads at least 1.6 m apart and
within ±20 m on both axes. The runner adds the return automatically.
With an even number of pads the first pickup happens at home. Use
--payload 0 for an empty flight. Transfers are animated during a pause
in flight time. See legs and events in result.json.
The blocked pad scenario should abort after returning home. Payload outside
0 through 0.50 kg exits before startup.

Each run writes artifacts/single/<id>/result.json and telemetry.jsonl.
Expect COMPLETED, two disarms, and increasing simulation timestamps.
Telemetry uses model state, nominal 22.2 V, fixed temperature and health,
estimated power, and synthetic locked compartment and free dock during flight.
The default mode provides no PhysX flight dynamics, RTX sensor feedback, Pegasus,
ROS or PX4 connection and does not establish Stage A acceptance.

To replay a completed run into ROS 2 Jazzy, use a separate shell and source
Jazzy. The replay emits canonical mission JSON on `/aerox/mission_contract`
and sets `/clock` from each envelope simulation timestamp. Playback defaults
to real-time and `--rate 2` doubles playback speed.

```bash
source /opt/ros/jazzy/setup.bash
python3 scripts/publish_single_ros.py artifacts/single/<id>/telemetry.jsonl
```

This is recorded telemetry replay, not a live control link. Consumers using
ROS simulation time should set `use_sim_time` to true. The package bridge can
then validate and republish contracts when built in the Jazzy workspace.

### Read-only PX4 single-drone telemetry

On the PX4/Gazebo host, build the pinned PX4 message package using the
existing `build-px4` command, then launch the one Iris SITL instance and
Micro XRCE-DDS Agent as described above. In another ROS 2 shell run

```bash
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
ros2 run aerox_ros2 px4_observer --output artifacts/px4-single/telemetry.jsonl
```

The observer subscribes to `VehicleStatus` and `VehicleLocalPosition`, writes
JSON Lines until Ctrl-C, and exits with an error if neither topic produces a
sample within 30 seconds. Position is explicitly labeled NED and validity bits
are retained. It publishes no PX4 commands. This confirms telemetry transport,
not AEROX controller authority or a PX4-guided delivery flight. The default Isaac
single mode still uses the AEROX CPU flight plant, so this observer does not
connect PX4 control to that mode.

### Optional downward RTX pad camera

`simulation.isaac.rtx.PadCamera(folder)` attaches a 160 by 120 RGB camera to
`/Drone/DownCamera`. After each `app.update()`, call `camera.update(record)`
to get a color-mask observation for the orange origin pad or teal delivery
pad. Every tenth call saves a PNG and appends timestamped detections to
`pad-detections.jsonl`. The detector uses color thresholds tailored to the
demo stage, and returns no detection below 12 matching pixels. It is not a
trained detector and does not convert image coordinates to world coordinates.
The single runner does not enable this module by default.

### Native PhysX and live Jazzy output

Run from AEROX-master. Use one command at a time.

```bash
bash scripts/isaac.sh single --physx
bash scripts/isaac.sh single --physx --headless
bash scripts/isaac.sh single --physx --camera
bash scripts/single_ros.sh --physx
```

The PhysX option replaces the default CPU integrator during flight. A dynamic
box represents the airframe and collides with a ground plane. The controller
uses simulated state directly. Motor lag, X geometry, aerodynamic drag and
body damping determine the forces and moments at each 20 ms step. Isaac
renders a visual shell every second step. Touchdown, motor shutdown and
handover use the existing AEROX software logic. This is an ideal state
feedback experiment. The camera records observations for evaluation only.
Synthetic guidance still handles landing. Use the separate [Pegasus session](pegasus.md)
to prepare PX4 SITL.

The live launcher forwards telemetry to a system Python Jazzy process over
a pipe. Subscribe on ROS_DOMAIN_ID 74 to /clock and /aerox/mission_contract.
Use --cpu for an Isaac-free source or --headless with --physx for no window.

## Browser mission console

Run `python3 scripts/mission_gui.py` from AEROX-master and open
http://127.0.0.1:8765. Enter pad letters in mission order, for example
"pick up package at A, deliver to D, return home". Choose payload and PhysX,
then launch. Pad coordinates are displayed in the GUI. Browser speech recognition
is optional. The console runs one mission at a time and writes to artifacts/single.

## Dispatch inside Isaac

Run `bash scripts/isaac.sh single --physx --console` to open Isaac with
the drone docked at A and a typed dispatch panel. Enter one pickup pad
(A through H) and one different delivery pad (B through H), for example
“Pick up at B, deliver to D”. Set dimensions in cm. Estimated payload
uses 250 kg/m³. Launch runs one mission and returns to A automatically.
The browser console remains available for voice input. Its launcher logs
are saved at artifacts/single/launch-*.log.

### Weighing a parcel at pickup

Start `bash scripts/isaac.sh single --physx --console` and type
“Pick up at E, deliver to D”. The simulated scale reads the local package
after landing. Pads B through H hold 200, 350, 500, 520, 650, 150 and 450 g
respectively. The console dimension fields apply to custom parcels at A.
A direct CLI --payload or --package-cm selects a custom load instead of
pad inventory. The scale readings are simulated, using a 20 × 10 cm footprint
and 250 kg/m³ density. At E and F the drone leaves the parcel on the tray,
displays a refusal, requests speech via Ubuntu spd-say in desktop mode,
and flies directly back to A. RETURNED_EMPTY means successful recovery
with delivery_refused true. A failed recovery is ABORTED.

### Isaac urban navigation

Run `bash scripts/isaac.sh single --urban --seed 17` for the desktop loop.
Use the AEROX checkbox to switch between chase and forward views. Add
`--headless` for USD updates without a window or place `--cpu` immediately
after `single` to omit Isaac. Add `--hybrid` to train before launch and
apply the bounded research residual if the stage gates pass. Its synthetic
RGB/depth input is independent of the viewport. The default controller
uses the planned route directly.

This empty navigation loop flies over the orange markers and lands at home.
The road, homes and paths are scenery. The analytic traffic and tree volumes
drive clearance scoring. Motion follows simulation time. See route_xy_m in
result.json for the actual bypasses and telemetry.jsonl for flight records.
Success requires completion, no contact and at least 0.5 m clearance.

### Interactive urban flight

Run `bash scripts/isaac.sh single --pilot` and open the printed
http://127.0.0.1 port in a browser on the same computer. For CPU only,
run `bash scripts/isaac.sh single --cpu --pilot`. The server exits after
landing. Keep the terminal open. The live map starts empty and fills after takeoff. Click a point inside the border and press Send, or type `go to 6,2` for east 6 m and north 2 m at 4.6 m altitude. The command history is saved in result.json.

Use Start route for a complete circuit and landing, or Take off to hold
at 4.6 m. After the climb, try Hover, Move north 2 metres, Go to marker 2,
Resume, or Return home. Resume restores a paused route. Relative movement
uses the fixed east-facing heading. Forward is east and left is north.
Commands are limited to 10 m per move, altitude 4.3–10.5 m, east ±14 m,
north −9 to 12 m. The pilot replans around observed obstructions at cruise height.
The demo returns automatically at 240 simulation seconds. Land means
return to the home pad. Interactive navigation is an empty aircraft
simulation. The earlier fixed-route gate results do not cover manual paths.

Speak fills the field using browser speech recognition, which may use
an external speech service. Review the words and press Send. Enable
spoken acknowledgements for browser speech output. To interpret free text
with an existing Ollama model, set AEROX_OLLAMA_MODEL to its installed tag
before launching, e.g. `AEROX_OLLAMA_MODEL=qwen2.5:0.5b bash scripts/isaac.sh single --pilot`.
Interpret contacts the loopback Ollama server on port 11434 and fills
one supported command for review. Direct commands work without Ollama.


### Pilot local map

The pilot receives home and three destination coordinates. Start route visits
those goals in order. Individual moves, marker commands and return home
also use the live map. The noninteractive benchmark uses its original planner.

A simulated 360 degree scanner samples the analytic scenario every 0.2 s,
with 180 rays and an 8 m limit. It assumes exact ENU localization and
horizontal obstacle footprints at street and cruise levels. Decorative USD
geometry and objects inserted manually in Isaac are invisible to this sensor.
The upper layer retains static returns for the session. Gold street echoes
refresh on each scan and do not block cruise. This is simulated mapping
with known pose. It does not estimate pose from camera images.

The map uses 0.5 m cells. The planner buffers upper returns by 1.5 m and
uses A* when a direct segment is blocked. Future path segments may cross
unknown areas. Each commanded segment is limited to 5 m of observed free
space. If scans age past 0.35 s, the goal is blocked or no corridor is
visible, the controller targets a hold. Choose another point if blocked.
The map and replan count are saved in result.json. Previous benchmark
clearance results apply only to the scripted route.

### Pilot with depth scan matching

From AEROX-master, choose one mode.

- `bash scripts/isaac.sh single --slam` opens Isaac and the interactive pilot with RTX depth.
- `bash scripts/isaac.sh single --cpu --slam` runs the same estimator with analytical CPU rays.
- `bash scripts/isaac.sh single --pilot` uses the original simulator pose and CPU rays.

Open the printed local address and select Take off. Scanning starts at 4.1 m.
After the climb, the panel shows the source, scan count, matches and tracking
state. Select a goal or Start route. The first scan initializes the map.
Velocity only means there were fewer than four nearby reference points.
No fresh depth pauses waypoint guidance until scans resume. The CPU flight
still has a 360 s timeout. RTX mode requires working GPU rendering and
does not switch to CPU rays if rendering fails. Hybrid RL is unavailable
in this mode.

Four stabilized 96 x 64 USD cameras face the cardinal directions. Replicator
captures optical depth at 5 Hz of simulation time. The central four rows
supply horizontal obstacle measurements up to 8 m. Lower rows supply street
echoes for display. USD objects must intersect the visible slice to affect
planning. Synchronous rendering may slow the simulation. A missing depth
product or invalid frame skips the entire scan.

The planar estimator starts at the known hub, integrates simulated ENU
velocity with 0.035 m/s Gaussian noise per axis and uses scan-to-map
translation corrections capped at 3 cm per axis per scan. It assumes
known heading and height. Static hits persist across the session, so moving
objects at cruise height can leave obsolete obstacles. There is no loop
closure, full 3D reconstruction or independent attitude estimation.
The low-level controller, touchdown checks, rendering and telemetry still
use simulator state. The estimated XY drives the pilot map and waypoint
errors. Inspect localization_trace and final_xy_error_m in result.json
for tracking and drift relative to simulator truth.

### Inspect depth by height

In Isaac --slam mode, move Map height to select a 0.5 m layer between
ground level and 12 m. Manual inspection hides the planar route and
obstacle overlays. Empty layers are unknown. Follow drone restores the
current altitude view. Each browser has its own selection. The slider
does not send flight commands. CPU rays do not supply 3D depth.
