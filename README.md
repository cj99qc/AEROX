# AEROX – Autonomous Drone Delivery Fleet

Simulation-first autonomous drone delivery platform. The initial vertical slice is a conventional quadcopter with a typed mission contract, deterministic safety boundaries, lightweight physics, and an analytical energy model.

## Current scope

The simulator-independent core includes a closed-loop 3D quadrotor baseline, typed 14-field mission contract, seeded 14-sensor suite, signal fault evaluation, audited dispatch, atomic in-memory assignments and ChargeNet, configurable economics, classical 2D planner baselines, an operator service core, and Stage A/B evidence. Stage A records a loaded crosswind delivery/return and blocked-pad/gust-monitor safe-return scenarios. PX4 v1.16 has passed single- and two-Iris Gazebo Classic/uXRCE topic smoke checks on this CPU host. Isaac Sim and full gate runtime validation remain incomplete.

All performance values produced by this repository are **SIMULATION RESULTS**. Hardware values are **DESIGN ASSUMPTIONS** until measured.
Stage A and Stage B remain `IN_PROGRESS`; the evidence bundle does not imply gate acceptance.

## Quick start

```bash
python3 -B -m unittest discover -s tests -v
python3 -m aerox_core.demo
python3 -B -m aerox_core.evidence.stage_a --output artifacts/stage_a --seed 42
python3 -B -m aerox_core.evidence.stage_b_report --output artifacts/stage_b
```

The core suite currently has 206 passing tests. See `docs/commands.md` for CPU tests, evidence generation, and the isolated PX4 SITL build. Isaac Sim runtime integration is targeted at the separate Ubuntu 24.04 + RTX system.

## Repository map

- `aerox_core/`: simulator-independent contracts, geometry, time, physics, and energy models.
- `config/`: validated YAML-like project configuration (currently JSON-compatible YAML).
- `aerox_core/simulation/`: CPU mission and precision-landing scenarios.
- `aerox_core/reinforcement_learning/`: research-only held-out tabular Q-learning comparison; conventional control currently has lower tracking error.
- `ros2_ws/src/aerox_ros2/`: isolated Humble transport adapter.
- `tests/`: executable unit and contract tests.
- `docs/`: architecture, assumptions, and commands.
- `status.md`: implementation checklist, current blockers, and verified status.
- `aerox_core/evidence/`: reproducible simulation-only Stage A evidence bundle.

