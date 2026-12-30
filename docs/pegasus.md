# Pegasus single vehicle session

This experimental launcher creates a local pad, Pegasus Iris and one PX4 SITL
MAVLink backend. The Iris uses Pegasus defaults. This session has no automatic
arming or delivery commands. It is independent of the AEROX mission runner.
A running simulator alone cannot demonstrate a PX4 heartbeat or flight.

From a networked Ubuntu terminal with build dependencies installed, prepare
the project pins. Follow the [Pegasus installation guide](https://pegasussimulator.github.io/PegasusSimulator/source/setup/installation.html)
for additional prerequisites. Its upstream development PX4 version differs
from the AEROX v1.16.0 pin, so transport compatibility needs verification.

```bash
export ISAACSIM_PATH="$HOME/isaacsim"
export PEGASUS_ROOT="$HOME/PegasusSimulator"
export PX4_ROOT="$HOME/PX4-Autopilot"
git clone --branch v5.1.0 --recursive https://github.com/PegasusSimulator/PegasusSimulator.git "$PEGASUS_ROOT"
"$ISAACSIM_PATH/python.sh" -m pip install --editable "$PEGASUS_ROOT/extensions/pegasus.simulator"
git clone --branch v1.16.0 --recursive https://github.com/PX4/PX4-Autopilot.git "$PX4_ROOT"
make -C "$PX4_ROOT" px4_sitl_default
cd ~/AEROX/AEROX-master
bash scripts/pegasus.sh --seconds 60
```

Use `--headless` to omit the window. Stop existing SITL instance 0 first.
The [PX4 MAVLink backend](https://pegasussimulator.github.io/PegasusSimulator/source/api/backends.px4_mavlink_backend.html)
starts SITL. Verify the PX4 console reports simulator connection and inspect
the heartbeat in a local ground station. With XRCE and matching messages
available, capture status and valid local position with the ROS observer
described in commands.md. Save logs with the exact checkout revisions.
