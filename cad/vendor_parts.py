"""Bought parts: the vendor STEP aligned into its part frame, or a datasheet box in that frame.

Servos use the servo frame (origin on the output axis at the housing top, +z out of the shaft,
+x from the shaft toward the far end); other parts have their origin at the bottom-face centre,
+z up. A missing STEP is flagged by `from_step=False`.
"""
from __future__ import annotations

import functools
from dataclasses import dataclass
from pathlib import Path

from build123d import Align, Box, Location, Shape, import_step

from cad import params as P

VENDOR_DIR = Path(__file__).parent / "vendor"
_SERVOS = {"sts3215": P.STS3215_GEOM, "sts3250": P.STS3250_GEOM}


@dataclass(frozen=True)
class VendorPart:
    name: str
    solid: Shape          # mm, in the part frame
    mass_g: float
    from_step: bool       # False: datasheet box stand-in
    source: str


def _datasheet_box(name: str, size: tuple[float, float, float]) -> Shape:
    if name in _SERVOS:  # housing from the near end, top face at z = 0
        box = Box(*size, align=(Align.MIN, Align.CENTER, Align.MAX))
        return box.moved(Location((-_SERVOS[name].shaft_from_end, 0, 0)))
    return Box(*size, align=(Align.CENTER, Align.CENTER, Align.MIN))


@functools.cache
def load(name: str) -> VendorPart:
    spec = P.VENDOR[name]
    path = VENDOR_DIR / spec.file if spec.file else None
    if path is not None and path.is_file():
        solid = import_step(path).moved(Location(*spec.align))
        return VendorPart(name, solid, spec.mass_g, True, spec.source)
    return VendorPart(name, _datasheet_box(name, spec.size), spec.mass_g, False, spec.source)
