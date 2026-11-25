"""Shared part record returned by every cad part module's build()."""
from __future__ import annotations

from dataclasses import dataclass

from build123d import Axis, Location, Part, Vector

from cad import params


@dataclass
class BuiltPart:
    name: str
    solid: Part                     # mm, in its link or body frame
    material: str                   # "PETG" | "TPU"
    print_class: str                # key of params.PRINT_SETTINGS
    print_location: Location        # build frame -> print pose (flat face on z = 0)
    datums: dict[str, Axis | Vector | Location]
    screws: list[int]               # M3 lengths, one per screw this part's joints use
    nuts: int
    nut_pockets: list[Location]     # origin at the opening, +z into the pocket


def effective_density(part: BuiltPart) -> float:
    """Printed-part bulk density in kg/m^3 (shell walls solid, interior at infill)."""
    walls, infill = params.PRINT_SETTINGS[part.print_class]
    rho = {"PETG": params.PETG_DENSITY, "TPU": params.TPU_DENSITY}[part.material] * 1000.0
    f = min(1.0, part.solid.area * walls * params.PRINT_LINE_W / part.solid.volume)
    return rho * (f + (1.0 - f) * infill)
