#!/usr/bin/env bash
# Run as a child process. Never source a second ROS distribution into the caller.
set -eo pipefail
root="$(cd -- "$(dirname -- "$0")/.." && pwd -P)"
mode="${1:-check}"
case "$mode" in
    check|build|build-px4|bridge|clock) ;;
    *) echo "usage: bash scripts/jazzy.sh [check|build|build-px4|bridge|clock]" >&2; exit 2 ;;
esac
exec /usr/bin/env -i HOME="$HOME" PATH=/usr/bin:/bin LANG=C.UTF-8 PYTHONNOUSERSITE=1 \
    PYTHONDONTWRITEBYTECODE=1 ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-74}" \
    /bin/bash --noprofile --norc -s -- "$root" "$mode" <<'JAZZY'
set -eo pipefail
root="$1"
mode="$2"
cd "$root"
if [[ ! -r /opt/ros/jazzy/setup.bash ]]; then
    echo "Missing /opt/ros/jazzy/setup.bash. Run on the Ubuntu 24.04 Jazzy host." >&2
    exit 1
fi
source /opt/ros/jazzy/setup.bash
[[ "$ROS_DISTRO" == jazzy ]] || { echo "Expected ROS_DISTRO=jazzy" >&2; exit 1; }
export PYTHONPATH="$root${PYTHONPATH:+:$PYTHONPATH}"
python3 -B -c 'import sys
if sys.version_info[:2] != (3, 12):
    raise SystemExit("Expected Jazzy system Python 3.12")
import rclpy, std_msgs.msg, rosgraph_msgs.msg, aerox_core
print("Jazzy system Python", sys.version.split()[0], rclpy.__file__)'
ws="$root/ros2_ws"
out="$ws/build/jazzy"
case "$mode" in
    check)
        command -v colcon
        PYTHONPATH="$ws/src/aerox_ros2:$PYTHONPATH" python3 -B -m unittest discover \
            -s "$ws/src/aerox_ros2/test" -v
        ;;
    build|build-px4)
        packages=(aerox_ros2)
        if [[ "$mode" == build-px4 ]]; then
            msgs="$ws/src/px4_msgs"
            if [[ ! -d "$msgs/.git" || "$(git -C "$msgs" rev-parse HEAD)" != 392e831c1f659429ca83902e66820d7094591410 || -n "$(git -C "$msgs" status --porcelain)" ]]; then
                echo "Expected a clean pinned PX4 v1.16 message checkout. See docs/migration.md." >&2
                exit 1
            fi
            packages+=(px4_msgs)
        fi
        bases=()
        for package in "${packages[@]}"; do bases+=("$ws/src/$package"); done
        colcon --log-base "$out/log" build --base-paths "${bases[@]}" \
            --build-base "$out/build" --install-base "$out/install" \
            --packages-select "${packages[@]}" --executor sequential
        source "$out/install/local_setup.bash"
        python3 -B -c 'from aerox_ros2.node import MissionContractBridge'
        if [[ "$mode" == build-px4 ]]; then
            python3 -B -c 'from px4_msgs.msg import VehicleStatus, VehicleLocalPosition'
        fi
        python3 -B -m unittest discover -s "$ws/src/aerox_ros2/test" -v
        ;;
    bridge)
        source "$out/install/local_setup.bash"
        exec ros2 run aerox_ros2 mission_contract_bridge
        ;;
    clock)
        exec timeout 30s ros2 topic echo /clock rosgraph_msgs/msg/Clock --once --qos-reliability best_effort
        ;;
esac
JAZZY
