# PX4 uXRCE-DDS smoke evidence

**Result:** `PASS` for local PX4 SITL transport only. This is not Stage A or Stage B acceptance evidence.

- Date: 2026-12-29
- PX4: v1.16.0, project-local POSIX SITL binary, built-in SIH (`PX4_SIM_MODEL=none`)
- ROS 2: Humble, domain 74
- `px4_msgs`: pinned commit `392e831c1f659429ca83902e66820d7094591410`
- Micro XRCE-DDS Agent: v2.4.3, commit `73622810d984349b80bbac0ef55fc0b694d62222`, UDP port 8888
- Observed: agent established a client session; ROS discovered PX4 `/fmu/in/*` and `/fmu/out/*` topics; one `VehicleStatus` sample was received from `/fmu/out/vehicle_status_v1`.
- The sample reported `arming_state: 1`, `failsafe: false`, and `pre_flight_checks_pass: false`. The last field is expected to be false in this no-airframe smoke setup and is not an acceptance result.

Reproduce with the three-terminal commands in [`commands.md`](../commands.md). Gazebo Classic was not used: its plugin configure requires GStreamer app development libraries and Qt5 CMake macros missing on this host. No Isaac, physical vehicle, safety gate, or AEROX flight authority was exercised.
