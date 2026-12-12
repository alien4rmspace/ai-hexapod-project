"""Printed parts: one module per part type, each with a cached build() -> BuiltPart."""
from __future__ import annotations

import importlib
from typing import TYPE_CHECKING

from cad import params as P
from hexapod.config import LEG_NAMES

if TYPE_CHECKING:
    from cad.part import BuiltPart

_LEGS = len(LEG_NAMES)
PART_COUNTS: dict[str, int] = {                    # copies printed per robot: one per leg, or one
    "femur": _LEGS, "coxa_bracket": _LEGS, "tibia": _LEGS, "tibia_shank": _LEGS, "foot_cap": _LEGS,
    "belly_plate": _LEGS,
    "body_bottom": 1, "body_top": 1, "body_servo_pad": _LEGS,
    "battery_rail": 1, "battery_latch": 1, "battery_cap": 2, "deck": 1, "deck_post": len(P.DECK_POSTS),
    "adapter_frame": 1,
    "arm_base": 1, "arm_base_collar": 1, "fuse_panel": 1, "wrist_cam_bracket": 1,
    "arm_pan_housing": 1, "arm_pan_carrier": 1, "arm_pan_hub": 1, "arm_pan_clamp": 1,
    "arm_pan_disc": 2, "arm_pan_spacer": 1, "arm_pan_horn_adapter": 1, "arm_pan_nut_keeper": 1}


def build_all() -> dict[str, BuiltPart]:
    """Every part type in PART_COUNTS, built once (each module caches its build)."""
    return {name: importlib.import_module(f"cad.parts.{name}").build() for name in PART_COUNTS}
