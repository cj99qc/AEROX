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

