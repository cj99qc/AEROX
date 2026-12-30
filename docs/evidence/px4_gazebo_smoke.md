# PX4 Gazebo Classic Iris smoke evidence

**Result:** `PASS` for headless PX4 SITL + Gazebo Classic + uXRCE-DDS topic transport. This is a runtime smoke check, not a flight mission or Stage A/B gate pass.

- Date: 2026-12-29
- PX4: v1.16.0, POSIX SITL, `gazebo-classic_iris`
- Simulator: Gazebo Classic 11.14, Iris model, headless
- ROS 2: Humble, domain 0
- Agent: Micro XRCE-DDS Agent v2.4.3, UDP port 8888
- Observed in PX4 log: `Simulator connected on TCP port 4560`; PX4 started its uXRCE client at `127.0.0.1:8888`.
- Observed in ROS: `/fmu/out/vehicle_status_v1` returned a live sample with `system_type: 2`, `system_id: 1`, `failsafe: false`, and `pre_flight_checks_pass: true`.
- The simulator and agent were stopped after the sample.

## Reproduction

The current CPU host has no root access. Its missing GStreamer development packages were extracted into the ignored local `.local-deps/gstreamer-dev` tree. On a normal Ubuntu 22.04 PX4 development host, install `libgstreamer1.0-dev` and `libgstreamer-plugins-base1.0-dev` through the system package manager before building.

Build plugins from the repository root:

```bash
source /opt/ros/humble/setup.bash
export PKG_CONFIG_PATH="$PWD/.local-deps/gstreamer-dev/root/usr/lib/x86_64-linux-gnu/pkgconfig${PKG_CONFIG_PATH:+:$PKG_CONFIG_PATH}"
.venv-sitl/bin/ninja -C .local-deps/PX4-Autopilot/build/px4_sitl_default sitl_gazebo-classic
```

Start the agent:

```bash
.local-deps/Micro-XRCE-DDS-Agent/build/MicroXRCEAgent udp4 -p 8888
```

Start headless Gazebo Iris in another terminal:

```bash
source /opt/ros/humble/setup.bash
HEADLESS=1 .venv-sitl/bin/ninja -C .local-deps/PX4-Autopilot/build/px4_sitl_default gazebo-classic_iris
```

Read PX4 status in a third terminal:

```bash
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
ros2 topic echo /fmu/out/vehicle_status_v1 --once
```

The `.local-deps` tree is ignored and machine-local. A clean checkout must build PX4, obtain the matching `px4_msgs` and agent, and prepare the GStreamer development packages first.
