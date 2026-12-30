"""Local, right-handed axes and active body-to-world Hamilton quaternions (wxyz)."""

from __future__ import annotations

import math
from collections.abc import Iterable, Mapping, Set
from sys import float_info

Vector3 = tuple[float, float, float]
Quaternion = tuple[float, float, float, float]
WORLD_FRAMES = ("ENU", "NED")


def _components(values: Iterable[float], size: int, name: str) -> tuple[float, ...]:
    if not isinstance(values, Iterable) or isinstance(values, (str, bytes, Mapping, Set)):
        raise ValueError(f"{name} must be an ordered numeric vector")
    items = tuple(values)
    if len(items) != size or any(
        type(x) not in (int, float) or not -float_info.max <= x <= float_info.max
        for x in items
    ):
        raise ValueError(f"{name} requires {size} finite numbers")
    return tuple(float(x) for x in items)


def vector3(values: Iterable[float], name: str = "vector") -> Vector3:
    x, y, z = _components(values, 3, name)
    return x, y, z


def unit_quaternion(values: Iterable[float]) -> Quaternion:
    """Reject corrupt attitudes. Preserve received components within norm tolerance."""
    w, x, y, z = _components(values, 4, "quaternion (w, x, y, z)")
    if abs(math.hypot(w, x, y, z) - 1.0) > 1e-6:
        raise ValueError("attitude must be a unit quaternion")
    return w, x, y, z


def _normalized(values: Iterable[float]) -> Quaternion:
    w, x, y, z = unit_quaternion(values)
    norm = math.hypot(w, x, y, z)
    return w / norm, x / norm, y / norm, z / norm


def enu_to_ned(vector: Iterable[float]) -> Vector3:
    east, north, up = vector3(vector)
    return north, east, -up


def ned_to_enu(vector: Iterable[float]) -> Vector3:
    north, east, down = vector3(vector)
    return east, north, -down


def _product(a: Quaternion, b: Quaternion) -> Quaternion:
    """Hamilton product. The rotation on the right acts first."""
    w, x, y, z = a
    s, i, j, k = b
    return (
        w*s - x*i - y*j - z*k,
        w*i + x*s + y*k - z*j,
        w*j - x*k + y*s + z*i,
        w*k + x*j - y*i + z*s,
    )


def rotate_vector(attitude: Quaternion, vector: Vector3) -> Vector3:
    """Rotate a body vector into the world frame via q (0,v) q*."""
    w, x, y, z = q = _normalized(attitude)
    pure = (0.0, *vector3(vector))
    result = _product(_product(q, pure), (w, -x, -y, -z))
    return vector3(result[1:])


# A half-turn around the (east + north) diagonal swaps x and y and flips z.
_H = math.sqrt(0.5)
_NED_FROM_ENU = (0.0, _H, _H, 0.0)
_ENU_FROM_NED = (0.0, -_H, -_H, 0.0)


def enu_to_ned_quaternion(attitude: Quaternion) -> Quaternion:
    """Re-express the same body axes in NED world coordinates."""
    return _product(_NED_FROM_ENU, _normalized(attitude))


def ned_to_enu_quaternion(attitude: Quaternion) -> Quaternion:
    """Re-express the same body axes in ENU world coordinates."""
    return _product(_ENU_FROM_NED, _normalized(attitude))


def enu_flu_to_ned_frd(attitude: Quaternion) -> Quaternion:
    """Additionally switch body axes from forward-left-up to forward-right-down."""
    return _product(enu_to_ned_quaternion(attitude), (0.0, 1.0, 0.0, 0.0))


def ned_frd_to_enu_flu(attitude: Quaternion) -> Quaternion:
    """Undo both the world and body changes of enu_flu_to_ned_frd."""
    return _product(ned_to_enu_quaternion(attitude), (0.0, -1.0, 0.0, 0.0))


def quaternion_from_yaw_pitch_roll(yaw: float, pitch: float, roll: float) -> Quaternion:
    """Compose intrinsic Z-Y-X angles in radians as Rz(yaw) Ry(pitch) Rx(roll)."""
    yaw, pitch, roll = vector3((yaw, pitch, roll), "yaw, pitch, roll")
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    return (
        cy*cp*cr + sy*sp*sr, cy*cp*sr - sy*sp*cr,
        cy*sp*cr + sy*cp*sr, sy*cp*cr - cy*sp*sr,
    )


def quaternion_to_yaw_pitch_roll(attitude: Quaternion) -> Vector3:
    """Return radians. At gimbal lock, choose roll = 0 and preserve the rotation."""
    w, x, y, z = _normalized(attitude)
    r11, r21 = 1 - 2*(y*y + z*z), 2*(x*y + w*z)
    cos_pitch = math.hypot(r11, r21)
    pitch = math.atan2(2*(w*y - x*z), cos_pitch)
    if cos_pitch < 1e-12:
        return math.atan2(2*(w*z - x*y), 1 - 2*(x*x + z*z)), pitch, 0.0
    yaw = math.atan2(r21, r11)
    roll = math.atan2(2*(w*x + y*z), 1 - 2*(x*x + y*y))
    return yaw, pitch, roll

