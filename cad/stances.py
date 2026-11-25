"""Leg stances solved with planar two-link IK (standard library only).

Same knee-up branch as hexapod.kinematics.leg_ik: femur angle up from level,
knee angle = 90 deg + the simulator's tibia angle.
"""
import math
from dataclasses import dataclass

from . import params as P


def solve(reach: float, height: float) -> tuple[float, float]:
    """(femur_deg, knee_deg) putting the foot tip `reach` out and `height` below the femur axis."""
    tibia = P.TIBIA_LEN - P.FOOT_R          # knee axis -> foot sphere centre
    x, z = reach, -height + P.FOOT_R        # sphere centre in the leg plane
    d = math.hypot(x, z)
    if not abs(P.FEMUR_LEN - tibia) < d < P.FEMUR_LEN + tibia:
        raise ValueError(f"stance reach={reach}, height={height} is unreachable")
    cos_q2 = (d * d - P.FEMUR_LEN**2 - tibia**2) / (2 * P.FEMUR_LEN * tibia)
    q2 = -math.acos(max(-1.0, min(1.0, cos_q2)))
    femur = math.atan2(z, x) - math.atan2(tibia * math.sin(q2), P.FEMUR_LEN + tibia * math.cos(q2))
    return math.degrees(femur), 180.0 + math.degrees(q2)


@dataclass(frozen=True)
class Stance:
    name: str
    reach: float
    height: float
    femur_deg: float
    knee_deg: float

    @property
    def sim_tibia_deg(self) -> float:
        return self.knee_deg - 90.0

    def sim_angles_deg(self, coxa_deg: float = 0.0) -> tuple[float, float, float]:
        """(coxa, femur, tibia) in the simulator's convention."""
        return (coxa_deg, self.femur_deg, self.sim_tibia_deg)


def _make(name: str, reach: float, height: float) -> Stance:
    return Stance(name, reach, height, *solve(reach, height))


STANCES: dict[str, Stance] = {
    "walk": _make("walk", P.WALK_REACH, P.WALK_HEIGHT),
    "low": _make("low", P.LOW_REACH, P.LOW_HEIGHT),
    "tall": _make("tall", P.TALL_REACH, P.TALL_HEIGHT),
}
