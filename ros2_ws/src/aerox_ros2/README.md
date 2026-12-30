# AEROX ROS 2 Humble adapter

This package transports the existing `aerox_core.contracts.MissionEnvelope`
without changing the core contract. It uses `std_msgs/msg/String` containing
the core's canonical JSON. The payload retains the complete 14-field mission
contract and its versioned metadata envelope. Parsing is delegated to the
core's strict decoder, which validates the schema and SI-valued numeric domains,
ENU/NED frame, clock domain, and nonnegative finite timestamps.

## Build

From the repository root on a host with ROS 2 Humble and `colcon`:

```bash
source /opt/ros/humble/setup.bash
export PYTHONPATH="$PWD${PYTHONPATH:+:$PYTHONPATH}"
cd ros2_ws
colcon build --packages-select aerox_ros2
source install/setup.bash
```

The core is deliberately not copied into this package. Set `PYTHONPATH` to the
repository root (or install the root `aerox` Python project in the same
environment) so the ROS process can import `aerox_core`.

## Run

```bash
ros2 run aerox_ros2 mission_contract_bridge
```

Default topics are `/aerox/mission_contract` and
`/aerox/validated_mission_contract`. Both can be changed with ROS parameters:

```bash
ros2 run aerox_ros2 mission_contract_bridge --ros-args \
  -p input_topic:=/fleet/drone1/mission -p output_topic:=/fleet/drone1/mission_validated
```

Invalid payloads are logged and dropped. Valid payloads are decoded and
re-encoded canonically before publication. This bridge does not authorize
flight, transform frames, synchronize clocks, or provide QoS guarantees beyond
the ROS depth-10 default.

## Tests

```bash
source /opt/ros/humble/setup.bash
export PYTHONPATH="$PWD:$PWD/ros2_ws/src/aerox_ros2${PYTHONPATH:+:$PYTHONPATH}"
python3 -m unittest discover -s ros2_ws/src/aerox_ros2/test -v
```

The adapter does not depend on Isaac Sim, PX4, custom message generation, or
ROS interfaces in the simulator-independent core.
