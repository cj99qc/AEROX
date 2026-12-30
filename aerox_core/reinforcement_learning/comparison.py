"""Small tabular RL comparison on the AEROX 3D plant (research only).

The Q policy can only add a small velocity-reference correction. The existing
cascaded controller and its deterministic clamps always produce rotor commands.
No learned output reaches the plant directly.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
import random
from typing import Iterable

from aerox_core.flight.control import NavigationConfig, control, limit_xy
from aerox_core.models.config import DEFAULT
from aerox_core.models.physics import QuadrotorParameters, QuadrotorState, hover_rotor_speed, step_quadrotor


@dataclass(frozen=True)
class ComparisonConfig:
    train_seeds: tuple[int, ...] = tuple(range(100, 124))
    test_seeds: tuple[int, ...] = tuple(range(900, 912))
    dt_s: float = 0.02
    duration_s: float = 4.0
    target_m: tuple[float, float, float] = (0.0, 0.0, 1.0)
    correction_limit_m_s: float = 0.25
    alpha: float = 0.18
    gamma: float = 0.96
    epsilon: float = 0.22
    training_episodes_per_seed: int = 8
    minimum_q_advantage: float = 0.5

    def __post_init__(self) -> None:
        if not self.train_seeds or not self.test_seeds or set(self.train_seeds) & set(self.test_seeds):
            raise ValueError("training and held-out test seeds must be nonempty and disjoint")
        if not all(math.isfinite(v) and v > 0 for v in (self.dt_s, self.duration_s, self.correction_limit_m_s)):
            raise ValueError("time and correction limits must be finite and positive")
        if (self.dt_s > 0.05 or self.correction_limit_m_s > 0.25 or not 0 < self.alpha <= 1
                or not 0 <= self.gamma < 1 or not 0 <= self.epsilon <= 1
                or type(self.training_episodes_per_seed) is not int
                or self.training_episodes_per_seed < 1 or self.training_episodes_per_seed > 100
                or not math.isfinite(self.minimum_q_advantage) or self.minimum_q_advantage < 0):
            raise ValueError("invalid integration or Q-learning setting")
        if len(self.target_m) != 3 or not all(math.isfinite(v) for v in self.target_m):
            raise ValueError("target must be a finite 3-vector")


@dataclass(frozen=True)
class TrialMetrics:
    seed: int
    tracking_rmse_m: float
    final_error_m: float
    energy_proxy: float
    completed: bool
    max_tilt_rad: float
    max_rotor_rad_s: float
    learned_correction_fraction: float = 0.0


@dataclass(frozen=True)
class ObservationNoise:
    position_sigma_m: tuple[float, float, float]
    velocity_sigma_m_s: tuple[float, float, float]
    attitude_sigma_rad: tuple[float, float, float]
    angular_rate_sigma_rad_s: tuple[float, float, float]


@dataclass(frozen=True)
class ComparisonReport:
    label: str
    method: str
    train_seeds: tuple[int, ...]
    test_seeds: tuple[int, ...]
    conventional: tuple[TrialMetrics, ...]
    learned: tuple[TrialMetrics, ...]
    reward_coefficients: tuple[tuple[str, float], ...]
    action_limit_m_s: float
    safety_clamps: tuple[str, ...]
    training_episodes_per_seed: int = 1
    minimum_q_advantage: float = 0.0
    active_residual: tuple[TrialMetrics, ...] = ()

    def as_dict(self) -> dict:
        def summarize(rows: Iterable[TrialMetrics]) -> dict:
            values = tuple(rows)
            n = len(values)
            rmse = sum(x.tracking_rmse_m for x in values) / n
            energy = sum(x.energy_proxy for x in values) / n
            completion = sum(x.completed for x in values) / n
            return {"trials": n, "mean_tracking_rmse_m": rmse,
                    "mean_final_error_m": sum(x.final_error_m for x in values) / n,
                    "mean_energy_proxy": energy, "completion_rate": completion,
                    "mean_max_tilt_rad": sum(x.max_tilt_rad for x in values) / n,
                    "mean_max_rotor_rad_s": sum(x.max_rotor_rad_s for x in values) / n,
                    "mean_learned_correction_fraction": sum(x.learned_correction_fraction for x in values) / n}
        paired_rmse = tuple(learned.tracking_rmse_m - baseline.tracking_rmse_m
                            for baseline, learned in zip(self.conventional, self.learned, strict=True))
        active_rmse = tuple(active.tracking_rmse_m - baseline.tracking_rmse_m
                            for baseline, active in zip(self.conventional, self.active_residual, strict=True))
        paired_completion = sum(learned.completed and not baseline.completed
                                for baseline, learned in zip(self.conventional, self.learned, strict=True))
        return {"label": self.label, "method": self.method,
                "train_seeds": list(self.train_seeds), "held_out_test_seeds": list(self.test_seeds),
                "training_episodes_per_seed": self.training_episodes_per_seed,
                "minimum_q_advantage": self.minimum_q_advantage,
                "conventional": summarize(self.conventional), "learned": summarize(self.learned),
                "fallback": summarize(self.learned),
                "active_residual": summarize(self.active_residual),
                "policy_settings": {
                    "fallback": {"minimum_q_advantage": self.minimum_q_advantage,
                                 "meaning": "zero residual unless a visited action clears the configured advantage"},
                    "active_residual": {"minimum_q_advantage": 0.0,
                                        "meaning": "best visited Q action, with no positive advantage margin"},
                    "training_episodes_per_seed": self.training_episodes_per_seed,
                    "shared_training_and_held_out_seeds": True,
                },
                "paired_comparison": {
                    "mean_tracking_rmse_delta_m_learned_minus_conventional": sum(paired_rmse) / len(paired_rmse),
                    "trials_with_lower_learned_rmse": sum(delta < 0 for delta in paired_rmse),
                    "trials_with_higher_learned_rmse": sum(delta > 0 for delta in paired_rmse),
                    "trials_learned_completed_while_conventional_failed": paired_completion,
                    "active_residual_mean_tracking_rmse_delta_m": sum(active_rmse) / len(active_rmse),
                    "active_residual_trials_with_lower_rmse": sum(delta < 0 for delta in active_rmse),
                    "active_residual_trials_with_higher_rmse": sum(delta > 0 for delta in active_rmse),
                },
                "reward_coefficients": dict(self.reward_coefficients),
                "learned_action_limit_m_s": self.action_limit_m_s,
                "deterministic_safety_clamps": list(self.safety_clamps),
                "interpretation": "Simulation results only; no Stage A gate passage or real-world claim."}


# Each of six observed error/rate coordinates maps to a compact five-bin state.
_ERROR_EDGES = (-0.6, -0.18, 0.18, 0.6)
_RATE_EDGES = (-0.7, -0.2, 0.2, 0.7)
_ACTIONS = ((0., 0., 0.), (.25, 0., 0.), (-.25, 0., 0.),
            (0., .25, 0.), (0., -.25, 0.), (0., 0., .25), (0., 0., -.25))


def _bin(value: float, edges: tuple[float, ...]) -> int:
    return sum(value >= edge for edge in edges)


def _state_key(state: QuadrotorState, target: tuple[float, float, float]) -> tuple[int, ...]:
    error = tuple(t - p for t, p in zip(target, state.position_m))
    return tuple(_bin(v, _ERROR_EDGES) for v in error) + tuple(
        _bin(v, _RATE_EDGES) for v in state.velocity_m_s)


def _randomized(seed: int) -> tuple[QuadrotorParameters, tuple[float, float, float], ObservationNoise, int, float]:
    rng = random.Random(seed)
    mass = rng.uniform(DEFAULT.empty_mass_kg, DEFAULT.empty_mass_kg + 0.50)
    base = NavigationConfig()
    cfg = base.aircraft(mass - base.mass_kg)
    # Randomized actuator response and wind are fixed within a trial.
    params = QuadrotorParameters(mass, cfg.gravity_m_s2, cfg.drag_coefficient,
        rng.uniform(0.065, 0.105), cfg.thrust_coefficient,
        arm_length_m=cfg.arm_length_m, yaw_moment_coefficient=cfg.yaw_moment_coefficient,
        inertia_kg_m2=cfg.inertia_kg_m2, angular_damping_nms=cfg.angular_damping_nms,
        com_xy_m=(rng.uniform(-.012, .012), rng.uniform(-.012, .012)),
        max_rotor_speed_rad_s=cfg.max_rotor_speed_rad_s)
    wind = (rng.uniform(-1.2, 1.2), rng.uniform(-1.2, 1.2), rng.uniform(-.1, .1))
    observation_noise = ObservationNoise(
        tuple(rng.uniform(0., .025) for _ in range(3)),
        tuple(rng.uniform(0., .04) for _ in range(3)),
        tuple(rng.uniform(0., .006) for _ in range(3)),
        tuple(rng.uniform(0., .035) for _ in range(3)),
    )
    observation_latency_steps = rng.randrange(0, 3)
    battery_efficiency = rng.uniform(.82, .98)
    return params, wind, observation_noise, observation_latency_steps, battery_efficiency


def observe_state(state: QuadrotorState, rng: random.Random,
                  noise: ObservationNoise) -> QuadrotorState:
    """Return noisy feedback; plant truth is kept out of controller inputs."""
    position = tuple(v + rng.gauss(0.0, s)
                     for v, s in zip(state.position_m, noise.position_sigma_m))
    velocity = tuple(v + rng.gauss(0.0, s)
                     for v, s in zip(state.velocity_m_s, noise.velocity_sigma_m_s))
    attitude = tuple(v + rng.gauss(0.0, s)
                     for v, s in zip(state.attitude_rad, noise.attitude_sigma_rad))
    angular_rate = tuple(v + rng.gauss(0.0, s)
                         for v, s in zip(state.angular_rate_rad_s,
                                         noise.angular_rate_sigma_rad_s))
    # Rotor speed is not read by the controller. It is included only to retain
    # the plant state's shape; no reward or Q-state feature reads this value.
    return QuadrotorState(position, velocity, state.rotor_speed_rad_s,
                          attitude, angular_rate)


def _one_trial(seed: int, config: ComparisonConfig, q: dict | None, *, training: bool = False,
               visits: dict | None = None,
               minimum_q_advantage: float | None = None) -> tuple[TrialMetrics, float]:
    rng = random.Random(seed ^ 0xA30F)
    params, wind, noise, latency_steps, battery_efficiency = _randomized(seed)
    base = NavigationConfig(dt_s=config.dt_s, max_duration_s=config.duration_s)
    # Small reproducible initial displacement and velocity are part of the task.
    state = QuadrotorState(position_m=(rng.uniform(-.12, .12), rng.uniform(-.12, .12),
        config.target_m[2] + rng.uniform(-.10, .10)),
        velocity_m_s=(rng.uniform(-.12, .12), rng.uniform(-.12, .12), rng.uniform(-.08, .08)))
    state = QuadrotorState(state.position_m, state.velocity_m_s,
                           (hover_rotor_speed(params),) * 4, state.attitude_rad, state.angular_rate_rad_s)
    count = int(round(config.duration_s / config.dt_s))
    squared_error = energy = 0.0
    correction_steps = 0
    max_tilt = max_rotor = 0.0
    total_reward = 0.0
    delayed_observations: list[QuadrotorState] = []
    for _ in range(count):
        delayed_observations.append(observe_state(state, rng, noise))
        observation_index = max(0, len(delayed_observations) - latency_steps - 1)
        observed = delayed_observations[observation_index]
        key = _state_key(observed, config.target_m)
        action = 0
        if q is not None:
            values = q.get(key, [0.] * len(_ACTIONS))
            if training:
                action = max(range(len(values)), key=lambda i: (values[i], -i))
                if rng.random() < config.epsilon:
                    action = rng.randrange(len(_ACTIONS))
            elif key in q:
                # Conservative policy improvement: only use visited actions
                # whose learned value exceeds the zero-residual baseline.
                trained_actions = [i for i in range(len(values))
                                   if i == 0 or (visits is not None and visits.get(key, [0] * len(values))[i] > 0)]
                baseline_value = values[0]
                action = max(trained_actions, key=lambda i: (values[i], -i))
                advantage = config.minimum_q_advantage if minimum_q_advantage is None else minimum_q_advantage
                if values[action] < baseline_value + advantage:
                    action = 0
        correction = _ACTIONS[action]
        correction_steps += int(any(component != 0.0 for component in correction))
        correction = limit_xy(correction[0], correction[1], config.correction_limit_m_s) + (
            max(-config.correction_limit_m_s, min(config.correction_limit_m_s, correction[2])),)
        error = tuple(t - p for t, p in zip(config.target_m, observed.position_m))
        # Conventional feedback remains dominant; learned command is only a bounded residual.
        nominal = tuple(max(-base.max_speed_m_s, min(base.max_speed_m_s, .72 * e)) for e in error)
        reference = tuple(a + b for a, b in zip(nominal, correction))
        rotor = control(observed, params, base, reference)
        state = step_quadrotor(state, params, rotor, config.dt_s, wind_m_s=wind)
        actual_error = math.dist(config.target_m, state.position_m)
        squared_error += actual_error ** 2
        # Dimensionless simulated effort proxy, not battery energy.
        energy += (sum((v / params.max_rotor_speed_rad_s) ** 2 for v in rotor)
                   * config.dt_s / battery_efficiency)
        max_tilt = max(max_tilt, abs(state.attitude_rad[0]), abs(state.attitude_rad[1]))
        max_rotor = max(max_rotor, *state.rotor_speed_rad_s)
        # Tracking + completion - energy - oscillation - effort - hard-limit violation.
        speed = math.sqrt(sum(v * v for v in state.velocity_m_s))
        oscillation = sum(abs(v) for v in state.angular_rate_rad_s)
        effort = sum((v / params.max_rotor_speed_rad_s) ** 2 for v in rotor)
        violation = float(max_tilt > base.max_tilt_rad or max_rotor > params.max_rotor_speed_rad_s)
        reward = -actual_error - .01 * effort - .01 * oscillation - 10. * violation
        if actual_error < .12 and speed < .18:
            reward += .5
        total_reward += reward
        if training and q is not None:
            next_key = _state_key(state, config.target_m)
            current = q.setdefault(key, [0.] * len(_ACTIONS))
            next_values = q.get(next_key, [0.] * len(_ACTIONS))
            current[action] += config.alpha * (reward + config.gamma * max(next_values) - current[action])
            if visits is not None:
                visits.setdefault(key, [0] * len(_ACTIONS))[action] += 1
    final_error = math.dist(config.target_m, state.position_m)
    return TrialMetrics(seed, math.sqrt(squared_error / count), final_error,
                        energy, final_error < .12 and math.sqrt(sum(v*v for v in state.velocity_m_s)) < .18,
                        max_tilt, max_rotor, correction_steps / count if q is not None else 0.0), total_reward


def run_comparison(config: ComparisonConfig = ComparisonConfig()) -> ComparisonReport:
    """Train tabular Q-learning on train seeds and compare on untouched seeds."""
    q: dict[tuple[int, ...], list[float]] = {}
    visits: dict[tuple[int, ...], list[int]] = {}
    for seed in config.train_seeds:
        for episode in range(config.training_episodes_per_seed):
            # Deterministic episode-specific domain randomization without
            # consuming or changing the held-out test seed stream.
            episode_seed = (seed * 1_000_003 + episode * 97_409) & 0x7FFF_FFFF
            _one_trial(episode_seed, config, q, training=True, visits=visits)
    conventional = tuple(_one_trial(seed, config, None)[0] for seed in config.test_seeds)
    learned = tuple(_one_trial(seed, config, q, visits=visits)[0] for seed in config.test_seeds)
    active_residual = tuple(_one_trial(seed, config, q, visits=visits,
                                       minimum_q_advantage=0.0)[0] for seed in config.test_seeds)
    return ComparisonReport("SIMULATION RESULTS", "tabular Q-learning residual over conventional cascaded control",
        config.train_seeds, config.test_seeds, conventional, learned,
        (("tracking", 1.0), ("completion_bonus", .5), ("energy_effort", .01),
        ("oscillation", .01), ("control_effort", .01), ("constraint_violation", 10.0)),
        config.correction_limit_m_s,
        ("velocity-reference residual <= 0.25 m/s per commanded axis",
         "controller reference speed and acceleration clamps", "controller tilt envelope",
         "mixer rotor-speed saturation", "plant attitude and integration bounds"),
        config.training_episodes_per_seed, config.minimum_q_advantage, active_residual)
