"""Printed parts: one module per part type, each with a cached build() -> BuiltPart."""
from __future__ import annotations

import importlib
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from cad.part import BuiltPart

PART_COUNTS: dict[str, int] = {"femur": 6, "coxa_bracket": 6, "tibia": 6, "foot_cap": 6,   # copies printed per robot
                               "body_bottom": 1, "body_top": 1, "body_spacer": 6, "body_servo_pad": 6,
                               "battery_rail": 1, "battery_latch": 1, "deck": 1, "lidar_mast": 1}


def build_all() -> dict[str, BuiltPart]:
    """Every part type in PART_COUNTS, built once (each module caches its build)."""
    return {name: importlib.import_module(f"cad.parts.{name}").build() for name in PART_COUNTS}
