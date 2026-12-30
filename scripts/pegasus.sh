#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
sim=${ISAACSIM_PATH:-$HOME/isaacsim}
export PEGASUS_ROOT=${PEGASUS_ROOT:-$HOME/PegasusSimulator}
export PX4_ROOT=${PX4_ROOT:-$HOME/PX4-Autopilot}
missing=0
for file in "$sim/python.sh" "$PX4_ROOT/build/px4_sitl_default/bin/px4"; do
    if [[ ! -x "$file" ]]; then echo "Missing executable $file" >&2; missing=1; fi
done
if [[ ! -d "$PEGASUS_ROOT/extensions/pegasus.simulator" ]]; then
    echo "Missing Pegasus extension in $PEGASUS_ROOT" >&2
    missing=1
fi
if (( missing )); then exit 1; fi
unset PYTHONHOME PYTHONPATH LD_LIBRARY_PATH AMENT_PREFIX_PATH ROS_DISTRO VIRTUAL_ENV
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="$PEGASUS_ROOT/extensions/pegasus.simulator"
exec "$sim/python.sh" -m simulation.isaac.pegasus_sitl "$@"
