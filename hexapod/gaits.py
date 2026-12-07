"""Periodic gait generator: velocity command -> foot targets in the body frame.

Each leg has a phase in a shared cycle clock. Every gait swings a leg in the same time
(GaitParams.swing_time), so a gait with more feet down has a longer cycle: tripod 1 s, ripple 1.5 s,
wave 3 s at the default 0.5 s swing. In stance the foot moves
opposite the commanded body motion; in swing it travels from where it
lifted off to a landing spot half a stride ahead of neutral. During the first
and last part of the swing the foot keeps moving with the ground while it
lifts and lowers, so it never skids, and the lift starts and ends with zero
vertical speed.
"""

from __future__ import annotations

import math
from typing import Sequence

import numpy as np

from .config import GaitParams, LegMount

# name -> (duty factor, swing start as a fraction of the cycle, per leg)
GAITS: dict[str, tuple[float, dict[str, float]]] = {
    "tripod": (1 / 2, {"LF": 0, "RM": 0, "LR": 0, "RF": 1 / 2, "LM": 1 / 2, "RR": 1 / 2}),
    "ripple": (2 / 3, {"LR": 0, "LM": 1 / 3, "LF": 2 / 3, "RR": 1 / 2, "RM": 5 / 6, "RF": 1 / 6}),
    "wave": (5 / 6, {"LR": 0, "LM": 1 / 6, "LF": 2 / 6, "RR": 3 / 6, "RM": 4 / 6, "RF": 5 / 6}),
}

_FULL_LIFT_DISTANCE = 0.005  # feet that need to move less than this lift proportionally less
_GROUND_TRACK_FRACTION = 0.2  # first/last part of a swing where the foot follows the ground while lifting/lowering


def _check_gait(name: str) -> None:
    if name not in GAITS:
        raise ValueError(f"unknown gait {name!r}; choose from {sorted(GAITS)}")


class GaitGenerator:
    def __init__(self, mounts: Sequence[LegMount], params: GaitParams, gait: str = "tripod"):
        _check_gait(gait)
        self.params = params
        self._mounts = tuple(mounts)
        self._gait = gait
        self._pending: str | None = None
        self._tau = 0.0
        self._feet = self.neutral_feet()
        self._ground = self._feet.copy()
        self._lowering = np.zeros(len(self._mounts), dtype=bool)
        self._was_stance = np.ones(len(self._mounts), dtype=bool)

    @property
    def gait(self) -> str:
        return self._gait

    @property
    def cycle_time(self) -> float:
        """s per full cycle of the current gait: its swing time stretched by the duty factor."""
        duty, _ = GAITS[self._gait]
        return self.params.swing_time / (1.0 - duty)

    def set_gait(self, name: str) -> None:
        """Queue a gait change; it takes effect when the cycle clock wraps."""
        _check_gait(name)
        self._pending = None if name == self._gait else name

    def neutral_feet(self) -> np.ndarray:
        reach = self.params.stance_reach
        return np.array([
            [m.hip_xy[0] + reach * math.cos(m.yaw), m.hip_xy[1] + reach * math.sin(m.yaw)]
            for m in self._mounts
        ])

    def _foot_velocities(self, vx: float, vy: float, wz: float, points: np.ndarray) -> np.ndarray:
        """Body velocity at each point (v + wz x p); a stance foot moves at minus this."""
        return np.column_stack((vx - wz * points[:, 1], vy + wz * points[:, 0]))

    def clamp_command(self, vx: float, vy: float, wz: float) -> tuple[float, float, float]:
        duty, _ = GAITS[self._gait]
        strides = np.linalg.norm(self._foot_velocities(vx, vy, wz, self.neutral_feet()), axis=1)
        longest = strides.max() * duty * self.cycle_time
        k = 1.0 if longest <= self.params.max_stride else self.params.max_stride / longest
        return vx * k, vy * k, wz * k

    def update(self, dt: float, vx: float, vy: float, wz: float) -> tuple[np.ndarray, np.ndarray]:
        """Advance the gait by dt. Returns feet (6, 3) [x, y, lift] and the stance mask (6,)."""
        vx, vy, wz = self.clamp_command(vx, vy, wz)
        p = self.params

        self._tau += dt / self.cycle_time
        switched = False
        if self._tau >= 1.0:
            self._tau %= 1.0
            if self._pending is not None:
                self._gait, self._pending = self._pending, None
                switched = True

        duty, starts = GAITS[self._gait]
        phase = np.array([(self._tau - starts[m.name] + duty) % 1.0 for m in self._mounts])
        stance = phase < duty

        neutral = self.neutral_feet()
        strides = self._foot_velocities(vx, vy, wz, neutral) * duty * self.cycle_time
        swing_time = p.swing_time
        c, s = math.cos(-wz * dt), math.sin(-wz * dt)
        rot = np.array([[c, -s], [s, c]])
        lift = np.zeros(len(self._mounts))

        def ride_ground(point: np.ndarray) -> np.ndarray:
            return rot @ point - np.array([vx, vy]) * dt

        for i in range(len(self._mounts)):
            if stance[i]:
                self._feet[i] = ride_ground(self._feet[i])
                continue
            if self._was_stance[i] or switched:
                self._ground[i] = self._feet[i]
                self._lowering[i] = False
            # Where the foot would be had it stayed planted: the swing is an offset from this
            # track, so the foot moves at ground speed while it lifts and cannot skid even if it
            # is still touching (servo lag, leg sag under load).
            self._ground[i] = ride_ground(self._ground[i])
            w = (phase[i] - duty) / (1.0 - duty)
            remaining = (1.0 - w) * swing_time
            ground = self._ground[i]
            ground_at_landing = ground - self._foot_velocities(vx, vy, wz, ground[None])[0] * remaining
            land = neutral[i] + strides[i] / 2
            offset = land - ground_at_landing
            if self._lowering[i]:
                # Landing spot is fixed to the ground once lowering starts, so the foot touches
                # down at ground speed even while the command changes or the body turns.
                self._feet[i] = ride_ground(self._feet[i])
            else:
                u = min(1.0, max(0.0, (w - _GROUND_TRACK_FRACTION) / (1.0 - 2 * _GROUND_TRACK_FRACTION)))
                self._feet[i] = ground + offset * (3 * u * u - 2 * u * u * u)
                self._lowering[i] = w >= 1.0 - _GROUND_TRACK_FRACTION
            scale = min(1.0, float(np.linalg.norm(offset)) / _FULL_LIFT_DISTANCE)
            lift[i] = p.step_height * scale * math.sin(math.pi * w) ** 2  # zero vertical speed at both ends

        self._was_stance = stance
        return np.column_stack((self._feet, lift)), stance.copy()
