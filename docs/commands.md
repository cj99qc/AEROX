# Commands

```bash
python3 -B -m unittest discover -s tests -v
python3 -B -m aerox_core.demo
python3 -B -m aerox_core.evidence.stage_a --output artifacts/stage_a --seed 42
python3 -B -m aerox_core.evidence.stage_b_report --output artifacts/stage_b
```

The Stage A and Stage B evidence commands each write JSON and a SHA-256 manifest. Reports label generated measurements `SIMULATION RESULTS` and identify runtime criteria they do not demonstrate. Stage A now includes a 0.35 kg crosswind loaded delivery/empty return plus blocked-pad and injected gust-monitor safe-return traces. Stage B records six passing CPU software checks; its concurrent runtime separation criterion remains incomplete.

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
