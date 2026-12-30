# AEROX architecture

The repository is organized around a simulator-independent core. Contracts, coordinate transforms, clocks, physics, and energy estimation are pure Python so they can be tested without Isaac Sim.

```text
ROS 2 contract bridge (Humble, CPU host) / PX4 uXRCE-DDS / Isaac Sim (future RTX host)
                    │
                    ▼
             versioned mission envelope
                    │
       ┌────────────┼────────────┐
       ▼            ▼            ▼
  lightweight    physics       energy
  scenarios      baseline      feasibility
```

The core does not import ROS, Isaac, or PX4. `ros2_ws/src/aerox_ros2` validates and canonicalizes serialized `MissionEnvelope` JSON in a `std_msgs/String` bridge. It preserves timestamps and frame metadata but does not transform frames or grant flight authority. PX4 v1.16 has passed built-in SIH and headless Gazebo Classic Iris/uXRCE-DDS smoke checks on Humble, including live `VehicleStatus` samples. Isaac transport and Stage B trajectory integration remain pending.

CPU mission/evidence components include the `ChargeNetSite` logical-tick queue and pad-fault model, `AssignmentRegistry`, audited `dispatch`, and the closed-loop `run_integrated_delivery` scenario. `OperatorService` is a framework-independent in-memory core for trusted-principal RBAC, customer-scoped event replay, dispatch audit and simulation-only E-stop records. A FastAPI transport, credential authentication, PostgreSQL persistence and customer/operator UI have not been added.

`aerox_core.navigation_baselines` benchmarks A* and Dijkstra over synthetic 2D occupancy grids and includes a full-replan baseline. Stage B uses it to replan around a newly inserted circular NFZ and scores the resulting path against the synthetic boundary. `aerox_core.fleet.separation_guard` aligns timestamps, predicts pairwise closest approach, and returns a deterministic yield or conservative hold on uncertain tracks. These are CPU software scenarios, not a D* Lite/RRT*/MPC stack, perception system, or ROS/PX4 enforcement path.

## Compatibility decision

The current host has Ubuntu 22.04, Python 3.10, and ROS 2 Humble, but the NVIDIA driver is unavailable and memory is 11 GiB. Isaac Sim testing is therefore intentionally assigned to the separate Ubuntu 24.04 + RTX host. The interface boundary allows the same contract and tests to run on both systems.

