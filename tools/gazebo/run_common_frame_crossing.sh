#!/usr/bin/env bash
set -eo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
px4_root="$repo_root/.local-deps/PX4-Autopilot"
worlds="$px4_root/Tools/simulation/gazebo-classic/sitl_gazebo-classic/worlds"
world_name="aerox_common_frame_crossing"
world_file="$worlds/$world_name.world"
trap 'rm -f "$world_file"' EXIT

python3 - "$worlds/empty.world" "$world_file" <<'PY'
from pathlib import Path
import sys
source, target = map(Path, sys.argv[1:])
world = source.read_text()
plugin = '''  <plugin name="aerox_world_state" filename="libgazebo_ros_state.so">
    <ros><namespace>/gazebo</namespace></ros>
    <update_rate>30.0</update_rate>
  </plugin>
'''
if "</world>" not in world:
    raise SystemExit("unexpected Gazebo world format")
target.write_text(world.replace("</world>", plugin + "</world>"))
PY

source /opt/ros/humble/setup.bash
source "$repo_root/ros2_ws/install/setup.bash"
export ROS_DOMAIN_ID=86
export ROS_VERSION=2
export PYTHONPATH="$repo_root${PYTHONPATH:+:$PYTHONPATH}"
export GAZEBO_MASTER_URI="http://127.0.0.1:12345"
export GAZEBO_LOG_PATH="/tmp/aerox_gazebo_logs"
mkdir -p "$GAZEBO_LOG_PATH"

source "$px4_root/Tools/simulation/gazebo-classic/setup_gazebo.bash" \
  "$px4_root" "$px4_root/build/px4_sitl_default"
gzserver "$world_file" --verbose -s libgazebo_ros_init.so \
  -s libgazebo_ros_factory.so > /tmp/aerox_gazebo_crossing.log 2>&1 &
gzserver_pid=$!
px4_pids=()
agent_pid=""
cleanup() {
  for process_id in "${px4_pids[@]}" "$agent_pid" "$gzserver_pid"; do
    kill "$process_id" 2>/dev/null || true
  done
  for process_id in "${px4_pids[@]}" "$agent_pid" "$gzserver_pid"; do
    wait "$process_id" 2>/dev/null || true
  done
}
trap cleanup EXIT

"$repo_root/.local-deps/Micro-XRCE-DDS-Agent/build/MicroXRCEAgent" udp4 -p 8888 \
  > /tmp/aerox_uxrce_crossing.log 2>&1 &
agent_pid=$!

for instance in 1 2; do
  work_dir="$px4_root/build/px4_sitl_default/rootfs/$instance"
  mkdir -p "$work_dir"
  (cd "$work_dir" && PX4_SIM_MODEL=gazebo-classic_iris \
    "$px4_root/build/px4_sitl_default/bin/px4" -i "$instance" \
    -d "$px4_root/build/px4_sitl_default/etc") \
    >"/tmp/aerox_px4_$instance.log" 2>&1 &
  px4_pids+=("$!")
  model="iris_$instance"
  model_sdf="/tmp/aerox_${model}.sdf"
  python3 "$px4_root/Tools/simulation/gazebo-classic/sitl_gazebo-classic/scripts/jinja_gen.py" \
    "$px4_root/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/iris/iris.sdf.jinja" \
    "$px4_root/Tools/simulation/gazebo-classic/sitl_gazebo-classic" \
    --mavlink_tcp_port "$((4560 + instance))" --mavlink_udp_port "$((14560 + instance))" \
    --mavlink_id "$((1 + instance))" --gst_udp_port "$((5600 + instance))" \
    --video_uri "$((5600 + instance))" --mavlink_cam_udp_port "$((14530 + instance))" \
    --output-file "$model_sdf"
  x=-6
  y=0
  if [[ "$instance" == 2 ]]; then x=0; y=-6; fi
  gz model --spawn-file="$model_sdf" --model-name="$model" -x "$x" -y "$y" -z 0.83
done

for _ in $(seq 1 60); do
  if ros2 topic list 2>/dev/null | rg -q '^/gazebo/model_states$'; then break; fi
  sleep 1
done
ros2 topic list | rg '^/gazebo/model_states$' >/dev/null || {
  cat /tmp/aerox_gazebo_crossing.log
  echo "Gazebo model-state topic did not become available" >&2
  exit 1
}
python3 "$repo_root/tools/gazebo/run_common_frame_crossing.py" \
  "$repo_root/docs/evidence/gazebo_common_frame_crossing.csv"
