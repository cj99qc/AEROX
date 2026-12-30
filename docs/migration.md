# Moving the simulation to the RTX host

This procedure targets one Ubuntu 24.04 x86-64 host. Use the system Python 3.12
for ROS 2 Jazzy and the standalone Isaac Sim 5.1.0 Python 3.11 for simulation.
The CPU baseline uses Ubuntu 22.04 and ROS 2 Humble. **A Jazzy run cannot close
the PDF's Humble Stage A criterion.** Keep the baseline and its evidence intact.
All flight observations are **SIMULATION RESULTS**.

## Copy the source

Run at the project root. Choose a new ZIP name for each handoff.

```bash
python3 -B scripts/migration.py bundle aerox-source.zip
python3 -B scripts/migration.py verify aerox-source.zip
sha256sum aerox-source.zip
```

The ZIP includes working-tree source even before a Git commit, configuration,
the specification PDF, documentation, tests, the local ROS transport package,
its empty ament resource marker and both executable common-frame crossing
scripts under `tools/gazebo/`. The script checks every included file
against its embedded SHA-256 manifest and refuses to replace an existing ZIP.
Review the file list with `unzip -Z1 aerox-source.zip` before transferring it.
The allowlist excludes virtual environments, local ROS builds, third-party
checkouts, hidden environment files, caches, logs, databases, symlinks and
stage artifacts. Preserve historical evidence separately. Source files can
still contain private information.

On the destination, compare the ZIP digest with the trusted source digest
**before extracting or running code**. The internal manifest detects accidental
changes and provides no authentication. Use a fresh directory.

```bash
sha256sum aerox-source.zip
mkdir AEROX-rtx && unzip -q aerox-source.zip -d AEROX-rtx
cd AEROX-rtx
python3 -B scripts/migration.py verify ../aerox-source.zip
python3 -B -m unittest discover -s tests -p 'test_migration.py' -v
python3 -B -m unittest discover -s tests -v
```

The simulator adapter is imported from the source tree. The core wheel covers
`aerox_core` and its configuration. Keep the source root as the working directory.

## Prepare Jazzy

Provision Jazzy, colcon, Fast DDS, rclpy, std_msgs and rosgraph_msgs for the
target OS independently. No migration command installs packages or sources
ROS into your interactive shell. The child process starts from a clean
environment, sources only `/opt/ros/jazzy/setup.bash`, checks Python and imports,
and uses `ros2_ws/build/jazzy/{build,install,log}` for new colcon outputs.

```bash
export ROS_DOMAIN_ID=74
bash scripts/jazzy.sh check
bash scripts/jazzy.sh build
bash scripts/jazzy.sh bridge
```

The bridge validates canonical 14-field JSON on `/aerox/mission_contract`
and publishes to `/aerox/validated_mission_contract`. It grants no flight
authority. The optional `bash scripts/jazzy.sh build-px4` builds both packages
and checks message imports. First restore a clean Git checkout of
[`px4_msgs`](https://github.com/PX4/px4_msgs) at `ros2_ws/src/px4_msgs`.
The migration source pins were read from the local checkout.

| Source | Revision to reproduce |
| --- | --- |
| PX4-Autopilot v1.16.0 | `6ea3539157ca358c70a515878b77077af7d4611d` |
| px4_msgs | `392e831c1f659429ca83902e66820d7094591410` |
| Micro XRCE-DDS Agent v2.4.3 | `73622810d984349b80bbac0ef55fc0b694d62222` |

Rebuild SITL and the agent from compatible sources on the destination if
needed. The script checks the message commit only. Keep PX4 and its submodules
separate from the ROS workspace. Use best-effort subscriptions on `/fmu/out/*`.

## Check and start Isaac Sim separately

Use a second terminal. Set optional Git paths only when those checkouts exist.
The script follows [NVIDIA's Isaac Sim 5.1 ROS bridge instructions](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/install_ros.html)
for internal Jazzy libraries. It discards inherited Python, ROS and loader
paths. Changing the domain requires setting it consistently in every terminal.

```bash
export ISAACSIM_PATH="$HOME/isaacsim" ROS_DOMAIN_ID=74
# Optional pin checks for Pegasus v5.1.0 and Isaac Lab v2.3.2
# export PEGASUS_ROOT="$HOME/PegasusSimulator" ISAACLAB_ROOT="$HOME/IsaacLab"
bash scripts/isaac.sh check
bash scripts/isaac.sh probe
bash scripts/isaac.sh launch
```

`check` prints JSON and returns 1 for unmet profile checks. It checks the
standalone VERSION file, launchers, internal Jazzy library directory and
the requested host profile. The project screen uses 32 GB RAM, 50 GB free
space, and an RTX name, at least 16,000 MiB and driver 580.65.06 or later
on the same reported adapter. These are screening thresholds from the
[project profile](versions.txt). Verify actual RT support, storage and GPU
selection with the [NVIDIA compatibility checker](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/requirements.html).
Supplying either optional path also checks its HEAD against its local pinned
tag. An omitted path gives no evidence about that component. `probe` adds
an isolated Python version and adapter import check. `launch` additionally
opens the simulator with the ROS bridge enabled.

In a scene with a ROS 2 clock publisher, start playback. In a separate terminal
run `ROS_DOMAIN_ID=74 bash scripts/jazzy.sh clock`. The command waits at most
30 seconds for one sample. If it times out, check playback, clock publisher,
bridge extension, middleware and domain. Save the version output and actual
topic sample alongside a scene identifier. Opening an empty stage alone
does not publish a clock or exercise Pegasus.

## Read a simulated body

Bind one `simulation.isaac.IsaacAdapter` per body and mission. Configure a
metre-scale ENU stage with FLU body axes. The wrapper accepts a single prim
with `get_world_pose()` returning metres and a scalar-first **wxyz** quaternion,
and `get_linear_velocity()` returning world m/s. Supply the other eleven
contract fields and their age in `MissionInputs` from the same physics tick.

```python
from simulation.isaac import IsaacAdapter

reader = IsaacAdapter(body, drone_id="d1", mission_id="m1",
                      frame="ENU", meters_per_unit=1.0, max_age_s=0.1)
# Within the post-physics callback, before stepping the world again
observation = reader.observe(inputs, simulation_time_s=world.current_time)
record = observation.to_json()
```

The core validates fields, freshness, timestamp and ordering. Overweight
readings retain their value and fault flag. Duplicate, stale, mismatched
or malformed data raise `ValueError`. Start a new stream for a reset with a
new mission ID. Use `isaac_ground_truth` records for evaluation only. The
adapter neither drives motors nor supplies missing sensor readings. The
launcher does not instantiate a drone, construct a Pegasus scene, create a
clock graph or wire these observations into ROS automatically.

On the CPU host, the migration tests use a body double and temporary ZIPs.
The host lacks Jazzy and Isaac. Actual target package builds, GPU startup,
bridge clock, Pegasus/PX4 flight and full Stage A/B evidence remain pending.
