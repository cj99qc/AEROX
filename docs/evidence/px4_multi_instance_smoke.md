# Two-instance PX4 ROS namespace smoke evidence

**Result:** `PASS` for concurrent process, namespace, and status-topic isolation plumbing. This does not demonstrate collision avoidance, separation, or a Stage B pass.

- Date: 2026-12-29
- Firmware: PX4 v1.16.0 POSIX SITL with built-in SIH
- Transport: Micro XRCE-DDS Agent v2.4.3, UDP 8888
- ROS 2: Humble, domain 74
- Instance 0: ROS namespace `/`; PX4 `system_id: 1`
- Instance 1: ROS namespace `/px4_1`; PX4 `system_id: 2`
- Observed concurrently: ROS discovered `/fmu/*` and `/px4_1/fmu/*`; `VehicleStatus` samples were received from both `/fmu/out/vehicle_status_v1` and `/px4_1/fmu/out/vehicle_status_v1`.
- Both samples were disarmed and reported `pre_flight_checks_pass: false`, as expected for the no-airframe SIH smoke setup.

## Reproduction

Start one agent:

```bash
.local-deps/Micro-XRCE-DDS-Agent/build/MicroXRCEAgent udp4 -p 8888
```

Start each PX4 instance in its own terminal:

```bash
cd .local-deps/PX4-Autopilot/build/px4_sitl_default/instance_0
ROS_DOMAIN_ID=74 PX4_SIM_MODEL=none ../bin/px4 -i 0 -d ../etc
```

```bash
cd .local-deps/PX4-Autopilot/build/px4_sitl_default/instance_1
ROS_DOMAIN_ID=74 PX4_SIM_MODEL=none ../bin/px4 -i 1 -d ../etc
```

Start the ROS check from the repository root:

```bash
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
ROS_DOMAIN_ID=74 ros2 topic list
ROS_DOMAIN_ID=74 ros2 topic echo /fmu/out/vehicle_status_v1 --once
ROS_DOMAIN_ID=74 ros2 topic echo /px4_1/fmu/out/vehicle_status_v1 --once
```

This used PX4's built-in SIH. The two vehicles were not given spatially separated missions and no separation monitor was evaluated. Gazebo Classic and Isaac Sim were not used.
