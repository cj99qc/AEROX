"""Validate scalar standard deviations and diagonal or dense covariance blocks."""
from __future__ import annotations

from math import isclose, sqrt
from types import MappingProxyType
from typing import Mapping

from .fields import number


# Attitude errors are three local rotation components in radians, never four
# independent quaternion errors. Temperature and charge have different units.
_VECTORS = {
    "position", "velocity", "attitude", "wind", "job.pickup", "job.dropoff",
    "intruder_track.rel_pos", "intruder_track.rel_vel",
}
_SCALARS = {
    "payload_mass", "battery_state.voltage", "battery_state.current", "battery_state.soc",
    "battery_state.temp_c", "battery_state.health", "wind.gust_mps",
    "compartment_state.parcel_temp_c", "dock_state.parcel_temp_c",
    "intruder_track.conf", "maintenance_state.motor_score",
}


def _check_dense(block: tuple[float, ...], key: str) -> None:
    """Test all principal minors of a symmetric 3x3 matrix in correlation units."""
    diagonal = block[::4]
    correlations = []
    for i, j in ((0, 1), (0, 2), (1, 2)):
        entry = block[3*i+j]
        if entry != block[3*j+i]:
            raise ValueError(f"{key} covariance must be symmetric")
        if diagonal[i] == 0 or diagonal[j] == 0:
            if entry != 0:
                raise ValueError(f"{key} zero variance cannot carry covariance")
            correlations.append(0.0)
        else:
            r = entry / sqrt(diagonal[i]) / sqrt(diagonal[j])
            if abs(r) > 1 + 1e-12:
                raise ValueError(f"{key} covariance exceeds the variance bound")
            correlations.append(r)
    a, b, c = correlations
    if 1 + 2*a*b*c - a*a - b*b - c*c < -1e-12:
        raise ValueError(f"{key} covariance must be positive semidefinite")


def validate_uncertainty(
    uncertainty: Mapping[str, float], covariance: Mapping[str, tuple[float, ...]],
    *, has_track: bool,
) -> tuple[Mapping[str, float], Mapping[str, tuple[float, ...]]]:
    """Return independent immutable mappings. An absent estimate stays unknown."""
    if not isinstance(uncertainty, Mapping) or not isinstance(covariance, Mapping):
        raise ValueError("measurement_uncertainty and covariance must be mappings")
    for key in set(uncertainty) | set(covariance):
        if key not in _VECTORS and key not in _SCALARS:
            raise ValueError(f"unknown measurement {key!r}")
        if key.startswith("intruder_track.") and not has_track:
            raise ValueError("uncertainty for absent intruder_track")
    sigma = {key: number(value, key, 0) for key, value in uncertainty.items()}
    blocks = {}
    for key, values in covariance.items():
        sizes = (3, 9) if key in _VECTORS else (1,)
        if not isinstance(values, (tuple, list)) or len(values) not in sizes:
            raise ValueError(f"{key} covariance requires length in {sizes}")
        block = tuple(number(x, key) for x in values)
        diagonal = block[::4] if len(block) == 9 else block
        if min(diagonal) < 0:
            raise ValueError(f"{key} variances cannot be negative")
        if len(block) == 9:
            _check_dense(block, key)
        if key in sigma:
            largest = sqrt(max(diagonal))
            if sigma[key] < largest and not isclose(sigma[key], largest, rel_tol=1e-12):
                raise ValueError(f"{key} uncertainty understates the reported variance")
        blocks[key] = block
    return MappingProxyType(sigma), MappingProxyType(blocks)
