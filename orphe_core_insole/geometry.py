"""
クォータニオン → Euler 角の変換と、クォータニオンの正規化

JS SDK（ORPHE-CORE-INSOLE.js の protocol/geometry）と同じ結果になるよう、式の形と演算の順序をそろえている。
数学的に同じでも書き換えないこと。
"""

from __future__ import annotations

import math
import sys
from dataclasses import dataclass
from typing import Protocol


class QuaternionLike(Protocol):
    """w, x, y, z を持つもの（QuatData・Quaternion など）"""

    w: float
    x: float
    y: float
    z: float


@dataclass(frozen=True)
class Quaternion:
    """クォータニオン（w が実部）"""

    w: float
    x: float
    y: float
    z: float


@dataclass(frozen=True)
class EulerAngles:
    """
    Euler 角[rad]

    Attributes:
        roll: X 軸まわり
        pitch: Y 軸まわり（±π/2 に収める）
        yaw: Z 軸まわり
    """

    roll: float
    pitch: float
    yaw: float


def quat_to_euler(q: QuaternionLike) -> EulerAngles:
    """|q| = 1 を仮定して Euler 角にする。ジンバルロックでは pitch を ±π/2 に収める"""
    w, x, y, z = q.w, q.x, q.y, q.z
    t = 2 * (w * y - z * x)
    return EulerAngles(
        roll=math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
        pitch=math.pi / 2 if t >= 1 else (-math.pi / 2 if t <= -1 else math.asin(t)),
        yaw=math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)),
    )


_CORE_NORMALIZE_EPSILON = 1e-16
_ZERO = Quaternion(0.0, 0.0, 0.0, 0.0)


def normalize_quaternion_core_style(q: QuaternionLike) -> Quaternion:
    """
    CORE 流の正規化

    ノルムは sqrt(w² + x² + y² + z²)、1e-16 未満ならゼロ。割り算ではなく逆数を掛ける（丸めが違うので変えないこと）。
    """
    w, x, y, z = q.w, q.x, q.y, q.z
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    if norm < _CORE_NORMALIZE_EPSILON:
        return _ZERO
    norm = 1 / norm
    return Quaternion(w * norm, x * norm, y * norm, z * norm)


def normalize_quaternion_insole_style(q: QuaternionLike) -> Quaternion:
    """
    INSOLE 流の正規化

    ノルムは hypot(w, x, y, z)、非有限・機械イプシロン以下ならゼロ。各成分をノルムで割る。
    """
    norm = math.hypot(q.w, q.x, q.y, q.z)
    if not math.isfinite(norm) or norm <= sys.float_info.epsilon:
        return _ZERO
    return Quaternion(q.w / norm, q.x / norm, q.y / norm, q.z / norm)
