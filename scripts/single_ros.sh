#!/usr/bin/env bash
# stdout from Kit stays on the console. Only contract records use fd 3.
set -eo pipefail
cd "$(dirname "$0")/.."
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-74}"
export ROS_LOG_DIR="${ROS_LOG_DIR:-$PWD/artifacts/ros_logs}"
mkdir -p "$ROS_LOG_DIR"
AEROX_ROS_PIPE=1 bash scripts/isaac.sh single "$@" 3>&1 1>&2 |
    (source /opt/ros/jazzy/setup.bash && exec /usr/bin/python3 -B scripts/publish_single_ros.py -)
