"""Small standardized ridge regressions. No simulator labels enter the feature map."""

from __future__ import annotations

from dataclasses import dataclass
import math
from statistics import fmean, pstdev

from .simulation import Mission, Sample

MODELS = ("analytical", "regression", "hybrid")


def features(m: Mission) -> tuple[float, ...]:
    """Same preflight features for both learners, excluding any power prediction."""
    along = m.wind_east_m_s * math.cos(m.heading_rad) + m.wind_north_m_s * math.sin(m.heading_rad)
    wind_sq = m.wind_east_m_s**2 + m.wind_north_m_s**2
    time = m.distance_m / m.cruise_speed_m_s
    return (
        time, m.distance_m, m.cruise_speed_m_s, m.altitude_m,
        m.payload_kg, m.return_payload_kg, m.handling_time_s, m.waiting_time_s,
        m.repositioning_distance_m, m.temperature_c, m.health, m.wind_up_m_s,
        time * m.payload_kg, time * m.return_payload_kg, time * wind_sq,
        time * along**2, time * m.temperature_c, time * m.health,
        m.waiting_time_s * m.payload_kg, m.repositioning_distance_m * math.sqrt(wind_sq),
    )


def _dot(a, b) -> float:
    return math.fsum(x * y for x, y in zip(a, b, strict=True))


def _cholesky_solve(matrix: list[list[float]], rhs: list[float]) -> tuple[float, ...]:
    """Solve the symmetric positive definite ridge system without forming its inverse."""
    size = len(rhs)
    lower = [[0.0] * size for _ in rhs]
    for i in range(size):
        for j in range(i + 1):
            remainder = matrix[i][j] - _dot(lower[i][:j], lower[j][:j])
            if i == j:
                if remainder <= 0:
                    raise ValueError("ridge system is not positive definite")
                lower[i][j] = math.sqrt(remainder)
            else:
                lower[i][j] = remainder / lower[j][j]
    intermediate = []
    for i in range(size):
        intermediate.append((rhs[i] - _dot(lower[i][:i], intermediate)) / lower[i][i])
    weights = [0.0] * size
    for i in reversed(range(size)):
        tail = math.fsum(lower[j][i] * weights[j] for j in range(i + 1, size))
        weights[i] = (intermediate[i] - tail) / lower[i][i]
    return tuple(weights)


@dataclass(frozen=True)
class Ridge:
    means: tuple[float, ...]
    scales: tuple[float, ...]
    weights: tuple[float, ...]
    intercept: float

    @classmethod
    def fit(cls, training: tuple[Sample, ...], *, residual: bool) -> Ridge:
        if not training or any(row.split != "train" for row in training):
            raise ValueError("fit requires training rows only")
        columns = tuple(zip(*(features(row.mission) for row in training), strict=True))
        means = tuple(map(fmean, columns))
        scales = tuple(pstdev(c) or 1.0 for c in columns)
        standardized = [tuple((x - mu) / sd for x in c) for c, mu, sd in zip(columns, means, scales)]
        targets = [r.simulated_wh - r.physics_wh if residual else r.simulated_wh for r in training]
        intercept = fmean(targets)
        centered = [value - intercept for value in targets]
        # Fixed unit penalty on slopes, never on the intercept.
        gram = [[_dot(a, b) + float(i == j) for j, b in enumerate(standardized)]
                for i, a in enumerate(standardized)]
        rhs = [_dot(c, centered) for c in standardized]
        return cls(means, scales, _cholesky_solve(gram, rhs), intercept)

    def predict(self, mission: Mission) -> float:
        values = ((x - mu) / sd for x, mu, sd in zip(features(mission), self.means, self.scales, strict=True))
        return self.intercept + _dot(values, self.weights)


@dataclass(frozen=True)
class Predictors:
    regression: Ridge
    residual: Ridge

    @classmethod
    def fit(cls, training: tuple[Sample, ...]) -> Predictors:
        return cls(Ridge.fit(training, residual=False), Ridge.fit(training, residual=True))

    def predict(self, mission: Mission, physics_wh: float) -> dict[str, float]:
        return {
            "analytical": physics_wh,
            "regression": self.regression.predict(mission),
            "hybrid": physics_wh + self.residual.predict(mission),
        }
