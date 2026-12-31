# Parallel Urban RL Training Design

## Goal

Train one shared tabular navigation policy from several independent drone environments while keeping runs reproducible and bounded on the project host. The first version uses CPU worker processes and the existing synthetic RGB/depth observation path. Isaac/Gazebo workers are out of scope until this CPU design has measured benefit.

## Update model: synchronous actor–learner batches

Use a central learner and a small process pool. At the start of batch `b`, the learner freezes policy snapshot `Q_b`. Every worker receives that same immutable snapshot plus a distinct `(stage, seed, episode)` assignment. Workers run episodes using epsilon-greedy actions from `Q_b`, but never mutate Q.

Workers return compact transition records:

```text
(stage, seed, episode, tick, state_key, action, reward, next_state_key, terminal)
```

After all workers in the batch finish, the learner sorts records by `(stage, seed, episode, tick)` and applies standard tabular Q updates in that order to produce `Q_(b+1)`. This keeps a shared policy across batches, avoids races, and makes worker completion order irrelevant. Do not average independent worker Q tables; that loses visit/update ordering and makes results depend on local training lengths.

## Environment assignment and curriculum

Each batch contains independent single-drone environments. They share the policy, not physical state. Assign seeds before launching workers and do not let workers draw from global random state.

1. **Stage 1:** one stationary obstacle; short routes and no sensor delay.
2. **Stage 2:** one moving pedestrian or car; configured camera noise, dropout and delay.
3. **Stage 3:** full capped urban traffic; randomized paths and the target observation delay.

At each stage, run a fixed, separate gate set never used for gradient/Q updates. Advance only when at least 90% of gate episodes finish with zero contact incidents and minimum clearance at least 0.5 m. Keep a maximum batch/episode budget; if a stage does not pass, remain at that stage and record the gate failure. Held-out final evaluation seeds remain disjoint from both training and curriculum gates.

## Worker count and batching

- Default to 2 worker processes; allow 1–4, rejecting values outside that range.
- Use `spawn` context so simulator state and random generators are not inherited accidentally.
- Keep one active episode per worker. Batch size is at most the worker count; workers return before the learner updates the snapshot.
- Limit each episode to the existing step cap and each batch to a wall-clock timeout. On timeout or worker exception, discard the incomplete batch, preserve the last committed Q snapshot, and report the failed seed/worker. Never silently train on partial transition logs.
- Measure elapsed time, CPU utilization, peak resident memory, episodes per second, transitions per second and worker idle time. Keep a sequential mode as the reference. Enable parallel mode by default only if repeated runs show a meaningful throughput gain without memory instability.

## Determinism and evidence

- Derive independent scenario, exploration, sensor-noise and dropout seeds from `(base_seed, stage, seed, episode, worker-independent stream id)`.
- Results must be byte-identical for fixed inputs across worker counts only if the batch composition and learner ordering are identical. Otherwise promise repeatability for a fixed worker count/configuration and record it in the manifest.
- Record worker count, process start method, stage gates, seeds, policy snapshot/batch ids, transition counts, training wall time and resource measurements.
- Compare sequential and parallel execution on the same fixed batch schedule and validate transition ordering and resulting Q tables.
- Evaluate conventional and learned 6-DOF policies on the exact same held-out scenario seeds. Report route completion, contact incidents, contact steps, minimum clearance, elapsed time and energy proxy. Keep ground truth evaluation separate from camera/depth observations.

## Data and update safeguards

- Validate state/action indices, finite rewards and transition ordering in the learner before applying updates.
- Apply terminal transitions without bootstrapping from a next-state value.
- Keep camera observations noisy and delayed in worker rollouts; obstacle truth is restricted to reward and evaluation.
- Bound the learned heading residual through the existing 0.25 m/s flight hook. Keep deterministic controller clamps and interlocks active.
- Store only transitions needed for Q-learning. If a batch exceeds a configured memory cap, stop the batch and report failure instead of growing an unbounded replay buffer.

## Acceptance criteria

- Fixed configuration produces identical per-worker transition logs and final Q values across repeated runs with the same worker count.
- A batch with one worker matches the existing sequential update semantics on a fixed seed fixture.
- 2-worker and 4-worker runs preserve deterministic learner ordering, stay within configured memory/timeout limits, and report throughput accurately.
- Curriculum does not advance when its gate fails and advances only after the stated clearance/completion target passes.
- Held-out evaluation remains seed-disjoint and includes conventional 6-DOF paired results.
- Parallel mode is recommended for routine training only after median episodes/second improves by at least 20% over sequential mode across three measured runs on the target host.

## Implementation sequence

1. Extract a pure episode rollout returning transition records and episode metrics; retain the sequential learner as oracle.
2. Add deterministic central batch update and tests for ordering, terminal updates and seed isolation.
3. Add process-pool execution with 1–4 workers, timeout handling and resource telemetry.
4. Add curriculum gate evaluation and live batch/stage progress output.
5. Benchmark worker counts on the target host; select the fastest stable setting and regenerate held-out evidence.
