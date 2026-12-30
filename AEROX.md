You are the principal robotics engineer, aerospace simulation
engineer, machine learning researcher, distributed systems
architect and technical lead responsible for building AEROX.

PROJECT NAME
AEROX – Autonomous Drone Delivery Fleet

PROJECT VISION

Build a modular, simulation-first autonomous aerial logistics
platform capable of performing autonomous parcel delivery,
intelligent fleet coordination, energy-aware dispatch,
autonomous docking, charging infrastructure management,
predictive maintenance and logistics optimization.

The long-term objective is to develop an intelligent logistics
infrastructure platform capable of supporting different
aircraft architectures and transportation systems.

The initial implementation must use conventional quadcopters.

Read the attached document:

"AEROX – Autonomous Drone Delivery Fleet.pdf"

Read all 48 pages before making architectural decisions.

Treat the document as the baseline project specification.

Preserve its mandatory requirements, acceptance criteria,
14-field mission contract, Stage A and Stage B gates,
safety requirements and simulation disclosure requirements.

Extend the specification with the requirements below.

If requirements conflict, document the conflict, explain the
engineering implications and select the safest compatible
implementation.

Do not silently remove requirements.

===========================================================
1. ENGINEERING PRINCIPLES
===========================================================

Follow these principles throughout development:

- Simulation first.
- Physics-informed engineering.
- Modular architecture.
- Hardware-independent interfaces.
- Deterministic safety enforcement.
- Reproducible experiments.
- Explainable decision-making.
- Measurable performance.
- Test-driven development.
- Explicit uncertainty.
- Resource-efficient implementation.
- Separation of research and operational components.
- No fabricated results.
- No unnecessary dependencies.
- No premature optimization.
- No unnecessary microservices.

Every implemented feature must have:

1. A clearly defined purpose.
2. Input and output specifications.
3. Mathematical or logical explanation.
4. Unit tests.
5. Integration tests where applicable.
6. Failure handling.
7. Documentation.
8. Measurable acceptance criteria.
9. Reproducible execution commands.

Do not introduce AI where conventional algorithms provide
a simpler and more reliable solution.

Machine learning must demonstrate measurable improvements
against an established baseline.

===========================================================
2. DEVELOPMENT ENVIRONMENT
===========================================================

Target environment from the original specification:

- Ubuntu 22.04
- ROS 2 Humble
- Isaac Sim 5.1
- Isaac Lab 2.3.x
- Pegasus Simulator 5.1
- PX4 SITL
- Python 3.10 and 3.11 in isolated environments
- FastAPI
- PostgreSQL
- PyTorch
- ONNX Runtime
- pytest
- Docker Compose

Potential available development hardware:

- NVIDIA RTX 4060
- 8 GB VRAM
- 16 GB system RAM

An alternative existing environment may contain:

- Ubuntu 24.04
- ROS 2 Jazzy
- Isaac Sim
- Python 3.12

Before installing or modifying anything:

1. Inspect the actual machine.
2. Detect operating system and installed packages.
3. Detect GPU, VRAM, RAM and available storage.
4. Detect NVIDIA driver and CUDA versions.
5. Detect existing ROS installations.
6. Detect Isaac Sim and Python environments.
7. Check current official compatibility documentation.
8. Produce a compatibility matrix.
9. Identify dependency conflicts.
10. Recommend a compatible development configuration.

Do not uninstall existing ROS distributions, NVIDIA drivers,
Isaac Sim installations or working environments.

Do not mix incompatible ROS and Isaac Python packages.

Provide separate launch scripts for each environment.

Create resource profiles:

LOW_RESOURCE
- Headless execution where supported.
- Minimal rendering.
- Reduced sensor resolution.
- Single-drone simulation.
- Lightweight physics environments.
- CPU-compatible backend testing.

STANDARD
- Full single-drone simulation.
- Limited multi-drone simulation.
- Configurable sensor workloads.

HIGH_PERFORMANCE
- Parallel reinforcement learning environments.
- Large-scale experiments.
- High-fidelity rendering.
- Multi-drone physics simulation.

Automatically report resource usage and identify bottlenecks.

===========================================================
3. PROJECT ARCHITECTURE
===========================================================

Create a modular monorepo with an initial structure similar
to the following:

AEROX/
├── AGENTS.md
├── README.md
├── Makefile
├── pyproject.toml
├── docker-compose.yml
├── .env.example
├── config/
│   ├── aerox.yaml
│   ├── aircraft.yaml
│   ├── sensors.yaml
│   ├── energy.yaml
│   ├── safety.yaml
│   ├── dispatch.yaml
│   ├── charging.yaml
│   ├── weather.yaml
│   └── simulation.yaml
├── aerox_core/
│   ├── contracts/
│   ├── models/
│   ├── events/
│   ├── geometry/
│   ├── time/
│   └── utilities/
├── simulation/
│   ├── isaac/
│   ├── isaac_lab/
│   ├── pegasus/
│   ├── px4/
│   ├── lightweight/
│   ├── environments/
│   ├── assets/
│   └── scenarios/
├── ros2_ws/
│   └── src/
├── flight/
│   ├── controllers/
│   ├── estimation/
│   ├── navigation/
│   ├── planning/
│   ├── perception/
│   └── missions/
├── intelligence/
│   ├── reinforcement_learning/
│   ├── energy_prediction/
│   ├── fault_detection/
│   ├── predictive_maintenance/
│   └── optimization/
├── safety/
│   ├── interlocks/
│   ├── monitoring/
│   ├── recovery/
│   ├── geofencing/
│   └── handover/
├── fleet/
│   ├── registry/
│   ├── dispatch/
│   ├── coordination/
│   ├── scheduling/
│   └── maintenance/
├── chargenet/
│   ├── stations/
│   ├── reservations/
│   ├── energy_storage/
│   ├── forecasting/
│   └── placement/
├── digital_twin/
│   ├── demand/
│   ├── logistics/
│   ├── economics/
│   ├── weather/
│   └── experiments/
├── backend/
│   ├── api/
│   ├── database/
│   ├── services/
│   └── telemetry/
├── apps/
│   ├── operator/
│   └── customer/
├── experiments/
├── benchmarks/
├── scripts/
├── tests/
├── reports/
└── docs/

Improve this structure if necessary, documenting the reasons.

Avoid empty placeholder implementations that create the
appearance of completed functionality.

Keep core logic executable without Isaac Sim wherever possible.

===========================================================
4. SHARED MISSION CONTRACT
===========================================================

Preserve the original 14 contract fields exactly:

1. position
2. velocity
3. attitude
4. flight_mode
5. battery_state
6. payload_mass
7. wind
8. fault_flags
9. compartment_state
10. job
11. charger_reservation
12. dock_state
13. intruder_track
14. maintenance_state

Wrap the existing contract in a versioned metadata envelope.

Include:

- schema_version
- drone_id
- source_id
- mission_id
- sequence_number
- timestamp
- clock_domain
- coordinate_frame
- data_validity
- measurement_uncertainty
- data_freshness
- covariance where applicable

Explicitly define:

- SI units.
- ENU and NED transformations.
- Quaternion conventions.
- Simulation time and monotonic time.
- Missing data behavior.
- Stale-message rejection.
- Sensor synchronization.
- Backward compatibility.

Implement typed Python models and ROS 2 message adapters.

Add serialization and round-trip tests.

Include tests for delayed TF transforms, mismatched coordinate
frames, duplicated messages and out-of-order telemetry.

Never silently substitute the latest transform for an
unavailable image-time transform.

===========================================================
5. PHASE 1 – QUADCOPTER SIMULATION
===========================================================

Develop a physically meaningful conventional quadcopter
simulation based on the source document.

Initial target parameters:

- Empty mass with battery: 1.796 kg.
- Maximum configurable payload: 0.50 kg.
- Maximum modeled takeoff mass: 2.296 kg.
- Four motors.
- X configuration.
- Underbody parcel compartment.
- PX4 flight controller.
- Raspberry Pi 5 companion-computer simulation.

Treat all hardware parameters as design assumptions until
validated against measurements.

Implement and document:

- Rigid-body dynamics.
- Translational motion.
- Rotational motion.
- Gravity.
- Rotor thrust.
- Aerodynamic drag.
- Motor response.
- Inertia tensor.
- Center-of-mass displacement.
- Payload variation.
- External disturbances.
- Battery energy consumption.

Explain the governing equations, including:

F = ma

I * omega_dot + omega cross (I * omega) = torque

T_total = sum(T_i)

T_hover = mg

T_i = k_f * omega_i^2

Implement a lightweight physics model for testing and an
adapter for the Isaac Sim environment.

Establish a conventional PX4-controlled baseline before
introducing reinforcement learning.

Demonstrate in simulation:

- Stable hover.
- Takeoff.
- Waypoint navigation.
- Landing.
- Payload variation.
- Empty return.
- Controlled mission cancellation.

Implement the original payload acceptance and refusal tests
for 0.00, 0.20, 0.50, 0.52 and 0.65 kg.

===========================================================
6. PHASE 2 – SENSOR SYSTEM AND STATE ESTIMATION
===========================================================

Implement the complete sensor manifest from Part 2 of the PDF,
including the 14 simulated sensors and Remote ID software stub.

Where applicable, model:

- IMU.
- GNSS.
- Barometer.
- Magnetometer.
- RGB camera.
- Depth camera.
- Downward-facing camera.
- Rangefinder.
- Motor telemetry.
- Battery telemetry.
- Payload measurement.
- Compartment sensors.
- Environmental measurements.

Model realistic imperfections:

- Gaussian noise.
- Bias.
- Drift.
- Latency.
- Packet loss.
- Reduced visibility.
- Sensor dropout.
- Timestamp jitter.

Implement and explain:

- Kalman filtering.
- Extended Kalman filtering.
- Sensor fusion.
- Covariance propagation.
- TF2 transformations.
- Temporal synchronization.
- Observation uncertainty.

Use simulator ground truth only for evaluation unless an
experiment explicitly requires otherwise.

Prevent ground-truth leakage into learned policies.

===========================================================
7. PHASE 3 – PERCEPTION AND NAVIGATION
===========================================================

Build modular perception and navigation components.

Reuse relevant engineering lessons from AERIS without
assuming that its existing code is compatible.

Implement:

- RGB-based object recognition.
- Configurable lightweight object detection.
- Depth-assisted localization.
- Landing marker detection.
- Occupancy mapping.
- Obstacle representation.
- Dynamic obstacle tracking.
- Landing-zone occupancy detection.
- Uncertainty-aware observations.

Evaluate complementary use of long-distance RGB recognition
and close-range depth measurements.

Implement classical planning baselines:

- A* for global path planning.
- Dijkstra for graph-based comparisons.
- D* Lite for dynamic replanning.
- RRT* for experimental continuous-space planning.
- Model Predictive Control for experimental trajectory tracking.

Introduce algorithms incrementally.

Benchmark each against simpler alternatives.

Measure:

- Planning latency.
- Path length.
- Energy consumption.
- Tracking error.
- Clearance.
- Completion rate.
- CPU and memory usage.

===========================================================
8. PHASE 4 – PHYSICS-INFORMED ENERGY INTELLIGENCE
===========================================================

Build an independent energy prediction subsystem.

This subsystem must support flight planning, fleet dispatch,
charging decisions and economic analysis.

Start with an analytical model using actuator disk theory.

Ideal induced hover power:

P_induced = (m*g)^(3/2) / sqrt(2*rho*A)

Where:

m = total mass
g = gravitational acceleration
rho = air density
A = total rotor disk area

Extend the model to represent:

- Induced power.
- Profile power.
- Parasitic drag.
- Motor and ESC efficiency.
- Avionics power.
- Payload mass.
- Wind vector.
- Vertical motion.
- Temperature.
- Battery internal resistance.
- Battery state of health.
- Takeoff and landing energy.
- Waiting and repositioning energy.

Calculate:

E_mission = integral(P_total(t) dt)

Implement explicit energy budgets for:

- Outbound flight.
- Delivery handling.
- Return flight.
- Diversion.
- Uncertainty allowance.
- Required reserve.

Energy feasibility must be evaluated before dispatch.

Do not rely solely on battery percentage.

Create three competing prediction approaches:

MODEL A
Analytical physics model.

MODEL B
Pure machine-learning regression model.

MODEL C
Hybrid physics-informed residual model.

E_predicted = E_physics + ML_residual(features)

Candidate ML models:

- Linear regression.
- Random forest.
- Gradient boosting.
- Small neural network.

Start with simple models.

Generate structured simulation datasets using reproducible
random seeds.

Evaluate using:

- MAE.
- RMSE.
- Relative error where meaningful.
- Prediction interval coverage.
- Underprediction frequency.
- Generalization to unseen environmental conditions.

Avoid random train/test splits that leak information between
closely related missions.

Separate evaluation by route, weather, payload and scenario.

Create energy-versus-payload and energy-versus-distance plots.

Clearly distinguish model predictions from measured results.

===========================================================
9. PHASE 5 – SAFETY AND FAULT MANAGEMENT
===========================================================

Preserve all original safety requirements.

Implement independent deterministic interlocks.

Ordinary AI recommendations and operator commands must
respect critical safety constraints.

Separate emergency authority from routine commands.

Implement all seven fault categories specified in the PDF:

- Battery voltage sag.
- Motor abnormality.
- GNSS degradation.
- Sensor failure.
- Wind disturbance.
- Communication loss.
- Compartment or lid fault.

Build a simulation fault-injection framework.

Support individual and combined faults.

Evaluate:

- True positives.
- True negatives.
- False positives.
- False negatives.
- Detection latency.
- Recovery outcome.
- Confusion matrices.

Compare:

- Deterministic threshold detection.
- Statistical residual detection.
- Experimental learned anomaly detection.

Preserve the original hard-interlock acceptance requirements.

Passing a finite simulation test suite must never be
described as proof of real-world safety.

Keep all emergency behavior simulation-only.

===========================================================
10. PHASE 6 – SECURE PARCEL HANDOVER
===========================================================

Implement the complete Part 6 state machine.

Required sequence:

LANDED
→ DISARMED
→ VERIFY_CODE
→ UNLOCKED
→ PARCEL_REMOVED
→ RELOCKED

Maintain compatibility with the original state definitions.

Enforce:

- No unlock while armed.
- No takeoff while compartment is unsecured.
- Single-use authorization.
- Expiration.
- Replay prevention.
- Parcel removal confirmation.
- Failed-attempt handling.
- Audit logging.
- Fail-secure behavior.

Implement all six original handover tests.

Additional simulations:

- Power interruption.
- Network interruption.
- Customer absence.
- Incorrect parcel weight.
- Failed latch.
- Duplicate authorization requests.

Do not store plaintext authorization codes in logs.

===========================================================
11. PHASE 7 – REINFORCEMENT LEARNING
===========================================================

Only begin this phase after establishing a reliable
conventional controller baseline.

Use Isaac Lab where compatible.

Start with PPO.

Investigate reinforcement learning for:

- Adaptive hover.
- Payload compensation.
- Disturbance rejection.
- Energy-efficient trajectory tracking.
- Precision landing.

Keep learned actions bounded by deterministic simulation
constraints.

Compare against conventional control under identical
test scenarios.

Define rewards using interpretable terms:

reward =
    tracking_reward
    + completion_reward
    - energy_penalty
    - oscillation_penalty
    - control_effort_penalty
    - constraint_violation_penalty

Document every reward term and coefficient.

Implement domain randomization for:

- Mass.
- Center of mass.
- Motor characteristics.
- Sensor noise.
- Wind.
- Battery characteristics.
- Observation latency.

Separate training, validation and test scenarios.

Track:

- Training curves.
- Sample efficiency.
- Policy stability.
- Energy consumption.
- Tracking error.
- Landing accuracy.
- Unseen-condition performance.

Use Adam where appropriate.

Evaluate Bayesian optimization for hyperparameter tuning.

Preserve the original Stage A RL comparison requirement.

If reinforcement learning performs worse, retain the
conventional baseline and report the failed experiment
honestly.

Do not fabricate a passing Stage A result.

===========================================================
12. PHASE 8 – AUTONOMOUS DOCKING AND CHARGENET
===========================================================

Implement the original fictional charging infrastructure.

Initial MVP:

- PAD_A.
- PAD_B.
- WAIT_1.

Model:

- Pad occupancy.
- Reservation state.
- Alignment.
- Contact confirmation.
- Charging state.
- Temperature.
- Charging duration.
- Fault conditions.
- Station availability.

Implement atomic reservation transitions:

HELD
→ ACTIVE
→ RELEASED

HELD
→ EXPIRED

Preserve the original reservation contract.

Implement:

- Transactional database reservations.
- Unique active reservation constraints.
- Idempotency.
- Lease expiry.
- Monotonic time handling.
- Versioned ownership tokens.
- Physical occupancy reconciliation.
- Recovery after service restart.
- Network partition simulation.

A reservation expiry must never automatically imply that
a physical pad is vacant.

Implement all five original ChargeNet conflict tests.

Add stress tests for:

- Simultaneous reservations.
- Delayed arrival.
- Duplicate requests.
- Lost acknowledgments.
- Occupied but expired reservations.
- Charging failure.
- Offline charging station.
- Unexpected fleet demand.

===========================================================
13. PHASE 9 – ADVANCED CHARGENET ENERGY INFRASTRUCTURE
===========================================================

Extend ChargeNet into a simulated distributed energy network.

Model configurable charging stations containing:

- Solar generation.
- Grid connection.
- Battery energy storage.
- Charging interfaces.
- Energy management controller.
- Weather-dependent generation.
- Maintenance status.

Implement an energy balance:

E_storage_next =
    E_storage_current
    + E_solar
    + E_grid
    - E_drone_charging
    - E_station_operations
    - E_losses

Include:

- Charging efficiency.
- Storage capacity.
- Power limits.
- Electricity pricing.
- Battery degradation.
- Seasonal sunlight variation.
- Temperature-dependent capacity assumptions.
- Winter operating scenarios.
- Station downtime.

Investigate:

- Charging demand forecasting.
- Grid versus solar utilization.
- Optimal charging schedules.
- Emergency capacity reservation.
- Charging station placement.
- Infrastructure operating costs.

Implement facility-location experiments using:

- P-median.
- Set covering.
- Capacitated facility location.
- Mixed-integer optimization.

Answer experimentally:

How many charging stations are required to support a given
delivery demand, service radius and reliability target?

Treat solar autonomy as a hypothesis requiring quantitative
validation.

===========================================================
14. PHASE 10 – MULTI-DRONE FLEET
===========================================================

Implement:

- Unique drone identifiers.
- Independent ROS 2 namespaces.
- Independent telemetry streams.
- Fleet registration.
- Heartbeats.
- Availability monitoring.
- Mission ownership.
- Maintenance status.
- Coordinated mission scheduling.
- Conflict detection.
- Deterministic give-way behavior in simulation.

Preserve all original Part 8 requirements.

Test two drones before increasing fleet size.

Scale progressively:

- 1 drone.
- 2 drones.
- 5 drones.
- 10 drones.

Use lightweight simulations for larger fleets.

Implement mission lifecycle states:

CREATED
VALIDATING
QUEUED
ASSIGNED
PREPARING
IN_PROGRESS
ARRIVED
HANDOVER
RETURNING
CHARGING
COMPLETED
ABORTED
FAILED

Ensure all state transitions are validated and logged.

Guarantee that duplicate requests cannot create duplicate
active mission assignments.

===========================================================
15. PHASE 11 – INTELLIGENT DISPATCH
===========================================================

Develop an explainable optimization engine.

Start with hard eligibility gates:

- Maintenance eligibility.
- Payload feasibility.
- Energy feasibility.
- Weather eligibility.
- Aircraft availability.
- Charging availability.
- Route feasibility.
- Required reserves.
- Valid telemetry.
- No blocking faults.

Only eligible aircraft enter the optimization stage.

Implement baseline strategies:

1. First available drone.
2. Nearest available drone.
3. Highest battery drone.
4. Lowest predicted mission energy.
5. Weighted multi-objective dispatch.
6. Fleet-wide optimization.

Define an objective function:

minimize J =
    w1 * normalized_energy
    + w2 * normalized_delivery_time
    + w3 * normalized_operating_cost
    + w4 * normalized_battery_degradation
    + w5 * normalized_repositioning
    + w6 * normalized_lateness

Keep safety constraints outside the weighted objective.

Investigate:

- Hungarian algorithm.
- Minimum-cost flow.
- Vehicle routing problems.
- Vehicle routing with time windows.
- Mixed-integer linear programming.
- Rolling-horizon optimization.
- OR-Tools.
- Pareto optimization.

Benchmark each algorithm against simpler baselines.

Support two-way jobs and return-item collection.

Implement a no-eligible-drone fallback that queues the job
and explains why dispatch was deferred.

Every dispatch decision must generate:

- Selected drone.
- Eligible drones.
- Rejected drones.
- Rejection reasons.
- Predicted energy.
- Expected arrival time.
- Estimated operating cost.
- Optimization score.
- Model version.
- Input data snapshot.

Provide both JSON and human-readable explanations.

===========================================================
16. PHASE 12 – PREDICTIVE MAINTENANCE
===========================================================

Develop a simulated aircraft health monitoring subsystem.

Track:

- Flight hours.
- Flight cycles.
- Battery cycles.
- Battery state of health.
- Motor current.
- Motor RPM.
- Temperature.
- Vibration.
- Energy efficiency.
- Fault history.
- Maintenance history.

Implement synthetic degradation models.

Investigate:

- Moving averages.
- Exponentially weighted moving averages.
- Statistical control charts.
- Isolation Forest.
- Regression-based remaining useful life estimates.
- Survival analysis where appropriate.

Compare predictive maintenance against fixed-interval
maintenance.

Evaluate:

- Unplanned downtime.
- False maintenance alerts.
- Maintenance costs.
- Fleet availability.
- Estimated remaining useful life error.

Maintain the original states:

READY
WATCH
GROUNDED

Learned predictions must never override mandatory grounding.

===========================================================
17. PHASE 13 – LOGISTICS DIGITAL TWIN
===========================================================

Build a separate discrete-event simulation engine.

Prefer SimPy or an equivalent lightweight framework.

This system must execute independently of Isaac Sim.

Calibrate simplified aircraft models using validated
simulation experiments.

Support configurable scenarios containing:

- 10 to 1,000 simulated drones.
- Multiple distribution hubs.
- Multiple charging stations.
- Thousands of delivery requests.
- Different payload distributions.
- Time-dependent demand.
- Variable weather.
- Charging queues.
- Maintenance events.
- Infrastructure outages.
- Delayed customers.
- Cancelled deliveries.
- Return-item requests.

Implement demand models:

- Poisson arrivals.
- Time-varying arrival rates.
- Clustered geographical demand.
- Peak-hour demand.
- Synthetic emergency demand.
- Seasonal variation.

Run Monte Carlo experiments using reproducible seeds.

Investigate:

- Minimum fleet size.
- Maximum deliveries per hour.
- Charging network utilization.
- Infrastructure bottlenecks.
- Demand saturation.
- Delivery reliability.
- Fleet resilience.
- Impact of battery improvements.
- Impact of additional charging stations.
- Cost of infrastructure failures.

Separate simulated measurements from assumptions.

Report confidence intervals and sensitivity analysis.

===========================================================
18. PHASE 14 – ECONOMIC INTELLIGENCE
===========================================================

Build a configurable logistics economics engine.

Include:

CAPITAL EXPENDITURE
- Aircraft acquisition assumptions.
- Batteries.
- Charging infrastructure.
- Energy storage.
- Solar infrastructure.
- Computing infrastructure.
- Installation.
- Spare equipment.

OPERATING EXPENDITURE
- Electricity.
- Maintenance.
- Labor.
- Insurance assumptions.
- Battery replacement.
- Infrastructure maintenance.
- Communications.
- Computing.
- Failed delivery handling.
- Regulatory and administrative assumptions.

Calculate:

cost_per_successful_delivery =
    total_allocated_cost /
    successful_deliveries

Implement:

- Cost per kilometer.
- Cost per delivery.
- Cost per kilogram-kilometer.
- Revenue per delivery.
- Contribution margin.
- Break-even volume.
- Fleet utilization.
- Battery replacement cost.
- Return on investment scenarios.
- Net present value scenarios.

Compare hypothetical transportation alternatives:

- Drone.
- Walking courier.
- Bicycle.
- Electric bicycle.
- Car.
- Delivery van.
- Hybrid ground and aerial logistics.

Use transparent, configurable assumptions.

Never invent real market prices, customer demand,
certification costs or business partnerships.

Identify the operating conditions under which aerial
delivery becomes economically competitive.

===========================================================
19. PHASE 15 – BACKEND AND APPLICATIONS
===========================================================

Develop a modular backend using:

- FastAPI.
- PostgreSQL.
- SQLAlchemy.
- Alembic.
- Pydantic.
- WebSockets.
- Docker Compose.

Use additional services only when justified.

Develop an operator dashboard containing:

- Live simulated fleet map.
- Drone telemetry.
- Battery and energy predictions.
- Charging station status.
- Mission management.
- Dispatch explanations.
- Weather visualization.
- Maintenance alerts.
- Simulated emergency controls.
- Mission replay.
- Historical analytics.
- Cost analytics.
- Experiment comparisons.

Develop a customer application containing:

- Delivery request creation.
- Pickup and destination selection.
- Parcel weight.
- Delivery window.
- Tracking.
- Secure handover.
- Return-item requests.
- Notifications.
- Delivery history.

Use a modern React and TypeScript frontend.

Preserve compatibility with the Google AI Studio workflow
requested in the source document.

Keep business logic in the backend.

Implement role-based access, authentication, request
validation and auditable authorization.

Prevent customer applications from directly controlling
flight systems.

Clearly label simulated aircraft, locations and results.

===========================================================
20. PHASE 16 – OBSERVABILITY AND REPLAY
===========================================================

Implement structured logging and experiment tracking.

Record:

- Configuration snapshots.
- Git commit.
- Random seed.
- Simulation version.
- Scenario ID.
- Drone ID.
- Mission ID.
- Sensor measurements.
- Controller outputs.
- Energy estimates.
- Actual simulated consumption.
- Fault events.
- Dispatch decisions.
- Charging events.
- Mission outcomes.

Support:

- ROS 2 bag recording.
- PX4 simulation log analysis.
- JSON event logs.
- Parquet datasets.
- CSV exports.
- Reproducible experiment reports.
- Mission replay.
- Automated chart generation.

Provide a command capable of regenerating experiment reports
from stored logs.

Never overwrite historical experiments without explicit
intent.

===========================================================
21. PHASE 17 – TESTING AND VALIDATION
===========================================================

Implement:

- Unit tests.
- Integration tests.
- Contract tests.
- Property-based tests.
- Regression tests.
- Fault-injection tests.
- Concurrency tests.
- Resource benchmarks.
- Simulation scenario tests.
- End-to-end tests.

Preserve every Stage A and Stage B acceptance gate from
the original PDF.

Create a requirements traceability matrix mapping:

PDF requirement
→ Implementation module
→ Test case
→ Acceptance criterion
→ Evidence file
→ Current status

Use only these status values:

NOT_STARTED
IN_PROGRESS
BLOCKED
IMPLEMENTED
TESTED
PASSED
FAILED

Never mark a test as passed unless it was executed
successfully.

Never classify an untested implementation as verified.

Run repeated randomized experiments before making
performance claims.

Report trial counts and confidence intervals.

===========================================================
22. PHASE 18 – FUTURE RESEARCH
===========================================================

After completing the core MVP, provide extension interfaces
for future research involving:

- Wing-assisted VTOL aircraft.
- Alternative aircraft configurations.
- Battery swapping infrastructure.
- Shared charging infrastructure.
- Multi-agent reinforcement learning.
- Physics-informed neural networks.
- Probabilistic state estimation.
- Robust optimization.
- Digital twin calibration.
- Weather-aware logistics.
- Hybrid ground and aerial delivery.
- Integration with external logistics marketplaces.
- Potential future InC integration.

Do not introduce these dependencies into the initial MVP
unless required by an earlier acceptance criterion.

Keep VTOL aircraft development in optional Stage D as
specified by the source document.

===========================================================
23. EDUCATIONAL REQUIREMENTS
===========================================================

This is simultaneously a research project and an advanced
engineering learning program.

The developer is learning robotics, physics, AI, optimization
and distributed systems.

For every major subsystem, create educational documentation
covering:

1. What problem are we solving?
2. Why does this problem exist?
3. What physical principles govern it?
4. What mathematical equations describe it?
5. What assumptions are being made?
6. Which algorithm was selected?
7. Why was it selected?
8. Where is it implemented in the code?
9. What is its computational complexity?
10. What are its limitations?
11. What alternatives exist?
12. How do we experimentally validate it?
13. What could fail?
14. How could we improve it?

Create:

docs/learning/
├── flight_physics.md
├── rigid_body_dynamics.md
├── pid_control.md
├── coordinate_transformations.md
├── sensor_fusion.md
├── kalman_filters.md
├── path_planning.md
├── model_predictive_control.md
├── reinforcement_learning.md
├── energy_modeling.md
├── battery_physics.md
├── optimization.md
├── graph_theory.md
├── distributed_systems.md
├── queuing_theory.md
├── monte_carlo.md
└── logistics_economics.md

Include worked numerical examples.

Include conceptual questions and practical exercises.

Maintain an algorithm registry documenting where each
algorithm is used, why it was selected and how it performed.

Explain important errors and debugging decisions.

Do not hide engineering complexity behind generated code.

===========================================================
24. PROJECT MANAGEMENT AND PERSISTENT MEMORY
===========================================================

Create and maintain:

AGENTS.md
PROJECT_STATE.md
ROADMAP.md
REQUIREMENTS.md
CHANGELOG.md
DECISIONS.md
KNOWN_ISSUES.md
TEST_RESULTS.md
EXPERIMENT_REGISTRY.md
ALGORITHM_REGISTRY.md
NEXT_STEPS.md
docs/PROMPTS.md
docs/versions.txt
docs/architecture.md
docs/commands.md
docs/troubleshooting.md
docs/assumptions.md

At the beginning of every development session:

1. Read AGENTS.md.
2. Read PROJECT_STATE.md.
3. Read NEXT_STEPS.md.
4. Inspect Git status.
5. Inspect existing implementation.
6. Review outstanding failures.
7. Continue from the last verified milestone.

At the end of every session:

1. Update completed tasks.
2. Record files created and modified.
3. Record commands executed.
4. Record test outcomes.
5. Record unresolved problems.
6. Update architectural decisions.
7. Update the learning documentation.
8. Identify the next executable task.

Do not restart development unnecessarily.

Do not overwrite working components to simplify generation.

Preserve user modifications.

===========================================================
25. DEVELOPMENT EXECUTION STRATEGY
===========================================================

Do not attempt to generate the entire system in one
unverified implementation.

Develop incrementally.

Prioritize a working vertical slice.

MILESTONE 0

- Read and extract the complete PDF.
- Inspect development environment.
- Create repository architecture.
- Create requirements traceability matrix.
- Establish dependency isolation.
- Create configuration system.
- Create project documentation.
- Establish automated testing.
- Establish resource monitoring.

MILESTONE 1

- Implement shared mission contract.
- Implement typed data models.
- Implement coordinate transformations.
- Implement simulation clock abstraction.
- Implement configuration validation.
- Implement basic aircraft physics.
- Implement analytical energy model.
- Run unit tests.

MILESTONE 2

- Integrate a compatible single-drone simulator.
- Establish PX4 SITL communication.
- Validate ROS 2 communication.
- Demonstrate stable hover.
- Execute takeoff and landing.
- Record telemetry.

MILESTONE 3

- Implement payload adaptation.
- Implement waypoint missions.
- Implement initial sensor models.
- Implement energy telemetry.
- Establish repeatable delivery simulations.

MILESTONE 4

- Implement locked parcel handover.
- Implement docking.
- Implement fault injection.
- Implement deterministic recovery.
- Demonstrate a complete simulated round trip.

MILESTONE 5

- Implement reinforcement learning experiments.
- Compare against conventional control.
- Complete remaining Stage A requirements.
- Generate Stage A evidence.

MILESTONE 6

- Implement multi-drone coordination.
- Implement ChargeNet reservations.
- Implement explainable dispatch.
- Implement maintenance grounding.
- Complete Stage B requirements.

MILESTONE 7

- Implement advanced energy intelligence.
- Implement fleet optimization.
- Implement predictive maintenance.
- Implement the logistics digital twin.

MILESTONE 8

- Implement economic analysis.
- Implement customer and operator applications.
- Implement dashboards and replay.
- Generate reproducible research reports.

MILESTONE 9

- Complete Stage C documentation.
- Prepare the original project's investor demonstration.
- Review current jurisdiction-specific requirements using
  authoritative sources.
- Document hardware transition requirements.
- Complete security and dependency license review.
- Create final technical portfolio documentation.

===========================================================
26. NON-NEGOTIABLE RULES
===========================================================

- All initial flight development remains simulated.
- Use dummy parcels.
- No real aircraft deployment.
- No fabricated benchmarks.
- No fabricated successful executions.
- No fabricated telemetry.
- No unsupported hardware compatibility claims.
- No hardcoded successful test outputs.
- No fake customer interviews.
- No fictional partnerships presented as real.
- No unverified regulatory claims.
- No automatic modification of system-critical packages.
- No learned model may bypass deterministic safety rules.
- No API secrets committed to Git.
- No assumption that simulation proves real-world safety.

Label all simulated performance results:

SIMULATION RESULTS

Label all unverified commercial assumptions:

HYPOTHESIS

Label all unvalidated hardware values:

DESIGN ASSUMPTION

===========================================================
27. BEGIN DEVELOPMENT NOW
===========================================================

Start immediately with Milestone 0 and Milestone 1.

Do not stop after producing a development plan.

Inspect the environment, create the repository structure,
implement working core modules, write tests and execute them.

Continue developing independently through subsequent
milestones wherever dependencies and permissions allow.

If Isaac Sim or another heavyweight dependency is unavailable,
continue developing and testing independent components using
the lightweight simulation architecture.

Do not allow a missing simulator dependency to block the
entire project.

When a genuine blocker is encountered, report:

- Exact error.
- Root cause or leading hypothesis.
- Attempted solutions.
- Remaining alternatives.
- Independent work completed.
- Specific action required to unblock progress.

At each milestone, provide:

- Implementation summary.
- Architecture diagram.
- Mathematical explanation.
- Files created.
- Complete execution commands.
- Test results.
- Known limitations.
- Resource consumption.
- Next milestone.

The final objective is a functioning, reproducible,
measurable and extensible autonomous logistics simulation
platform backed by engineering evidence.

Begin now.
