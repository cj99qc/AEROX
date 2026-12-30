#!/usr/bin/env bash
# Only this process uses Isaac's internal Jazzy libraries and Python 3.11.
set -eo pipefail
root="$(cd -- "$(dirname -- "$0")/.." && pwd -P)"
mode="${1:-check}"
case "$mode" in
    check|probe|launch|single) ;;
    *) echo "usage: bash scripts/isaac.sh [check|probe|launch|single]" >&2; exit 2 ;;
esac
sim="${ISAACSIM_PATH:-$HOME/isaacsim}"
export ISAACSIM_PATH="$sim"
if [[ "$mode" == single ]]; then
    shift
    cd "$root"
    if [[ "${1:-}" == --cpu ]]; then
        exec /usr/bin/python3 -B -m simulation.isaac.single "$@"
    fi
    [[ -x "$sim/python.sh" && "$(head -c 6 "$sim/VERSION")" == 5.1.0* ]] || {
        echo "Set ISAACSIM_PATH to the standalone Isaac Sim 5.1.0 directory" >&2
        exit 1
    }
    unset PYTHONPATH PYTHONHOME LD_LIBRARY_PATH ROS_DISTRO AMENT_PREFIX_PATH CONDA_PREFIX VIRTUAL_ENV
    export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
    exec "$sim/python.sh" -m simulation.isaac.single "$@"
fi
/usr/bin/python3 -I -B "$root/scripts/target_check.py"
if [[ "$mode" == check ]]; then exit 0; fi
clean=(/usr/bin/env -i HOME="$HOME" PATH=/usr/bin:/bin LANG=C.UTF-8
    USER="${USER:-}" DISPLAY="${DISPLAY:-}" XAUTHORITY="${XAUTHORITY:-$HOME/.Xauthority}"
    XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-}" ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-74}"
    PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 ROS_DISTRO=jazzy
    RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    LD_LIBRARY_PATH="$sim/exts/isaacsim.ros2.bridge/jazzy/lib")
cd "$root"
"${clean[@]}" "$sim/python.sh" -c 'import sys
if sys.version_info[:2] != (3, 11):
    raise SystemExit("Expected Isaac Python 3.11")
from simulation.isaac.adapter import IsaacAdapter
print("Isaac Python", sys.version.split()[0], IsaacAdapter.__name__)'
if [[ "$mode" == launch ]]; then
    exec "${clean[@]}" "$sim/isaac-sim.sh" --/isaac/startup/ros_bridge_extension=isaacsim.ros2.bridge
fi
