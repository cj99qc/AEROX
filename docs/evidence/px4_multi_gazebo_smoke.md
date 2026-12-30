# Two PX4 Iris instances in Gazebo Classic

**Result:** `PASS` for concurrent Gazebo/PX4 startup and separate ROS 2 status and local-position topic streams. This does not prove globally measured separation, trajectory tracking, collision avoidance, deterministic give-way, or a Stage B pass.

- Date: 2026-12-29
- PX4: v1.16.0 POSIX SITL, `gazebo-classic_iris`
- Simulator: Gazebo Classic 11.14, two Iris models in the `empty` world
- Launch positions requested by PX4's `sitl_multiple_run.sh`: `(0, 3, 0.83)` and `(0, 6, 0.83)` metres
- ROS 2: Humble, domain 74; project `ros2_ws/install` message overlay sourced
- Agent: Micro XRCE-DDS Agent v2.4.3, UDP port 8888
- Concurrent namespaces: `/px4_1` (PX4 system ID 2) and `/px4_2` (system ID 3)
- Both status samples reported `pre_flight_checks_pass: true` and `failsafe: false`.
- Both `vehicle_local_position` samples reported valid XY and Z estimates. These are each vehicle's local estimator frames; they are not a shared world-frame trajectory.
- Processes were stopped after collection.

## Reproduction

From the repository root, in separate terminals:

```bash
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=74
.local-deps/Micro-XRCE-DDS-Agent/build/MicroXRCEAgent udp4 -p 8888
```

```bash
source /opt/ros/humble/setup.bash
HEADLESS=1 .local-deps/PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_multiple_run.sh -n 2 -m iris -w empty
```

```bash
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=74
ros2 topic echo /px4_1/fmu/out/vehicle_status_v1 --once
ros2 topic echo /px4_2/fmu/out/vehicle_status_v1 --once
ros2 topic echo /px4_1/fmu/out/vehicle_local_position --once
ros2 topic echo /px4_2/fmu/out/vehicle_local_position --once
```

The launch script defaults to starting Gazebo's client. On a headless machine, use the project environment's headless setup or stop the graphical client while keeping `gzserver` and both PX4 processes alive for the telemetry capture. No control commands or flight mission were issued in this smoke check.
