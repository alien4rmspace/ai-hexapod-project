"""Bought parts: the vendor STEP aligned into its part frame, or a datasheet box in that frame.

Servos use the servo frame (origin on the output axis at the housing top, +z out of the shaft,
+x from the shaft toward the far end); other parts have their origin at the bottom-face centre,
+z up. A missing STEP is flagged by `from_step=False`.

A STEP is guarded on the way in (`step_solid`): the checks and the mass model need one solid with volume. A STEP
of several solids is fused into one (or, if they don't fuse into one, its largest is taken), with a warning; a STEP
with no solid of positive volume (only shells or faces) is ignored for the datasheet box, with a warning naming it.

Some printed parts are trimmed to a bought part's solid (`STEP_SHAPED_PRINTS`, R47): without that part's STEP their
print STEPs come out trimmed to the datasheet box instead, so they differ from the validated ones.
"""
from __future__ import annotations

import functools
import warnings
from dataclasses import dataclass
from pathlib import Path

from build123d import Align, Axis, Box, Cylinder, Location, Shape, fillet, import_step

from cad import params as P

VENDOR_DIR = Path(__file__).parent / "vendor"
_SERVOS = {"sts3215": P.STS3215_GEOM, "sts3250": P.STS3250_GEOM}
_MIN_VOLUME = 1e-9    # mm^3: a solid with no more volume than this has none (not a part dimension)

STEP_SHAPED_PRINTS: dict[str, tuple[str, ...]] = {
    # VENDOR part -> the printed parts (cad.parts names) whose build trims material to its solid
    "sts3215": ("femur", "body_top", "body_servo_pad"),   # the knee servo's case-screw pads; the coxa servo's pads
}                                                          # under the top plate and on the floor (R30)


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
    box = Box(*size, align=(Align.CENTER, Align.CENTER, Align.MIN))
    if name in P.BOX_CORNER_R:               # its vertical corners rounded (the Jetson kit's, in the deck's recess)
        box = fillet(box.edges().filter_by(Axis.Z), P.BOX_CORNER_R[name])
    if name in P.BOX_HOLES:                  # room kept round its holes, top to bottom (the URT-2's bolts and tubes)
        (px, py), d = P.BOX_HOLES[name]
        for sx in (-1, 1):
            for sy in (-1, 1):
                hole = Cylinder(d / 2, size[2] + 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
                box -= hole.moved(Location((sx * px / 2, sy * py / 2, -1.0)))
    return box


def step_solid(path: Path) -> Shape | None:
    """The STEP's shape as one solid with volume: as it is when it is one; its solids fused when there are several
    (the largest of them if they don't fuse into one), with a warning; None, with a warning naming the file, when it
    has no solid of positive volume."""
    path = Path(path)
    shape = import_step(path)
    solids = [s for s in shape.solids() if s.volume > _MIN_VOLUME]
    if not solids:
        warnings.warn(f"{path.name}: no solid with volume in the STEP (only shells or faces); the datasheet box "
                      "stands in for it", UserWarning, stacklevel=2)
        return None
    if len(solids) == 1:
        return shape if len(shape.solids()) == 1 else solids[0]
    fused = solids[0].fuse(*solids[1:]).clean()
    one = fused.solids()
    if len(one) == 1 and one[0].volume > _MIN_VOLUME:
        warnings.warn(f"{path.name}: {len(solids)} solids in the STEP, fused into one", UserWarning, stacklevel=2)
        return one[0]
    largest = max(solids, key=lambda s: s.volume)
    warnings.warn(f"{path.name}: {len(solids)} solids in the STEP that don't fuse into one; the largest "
                  f"({largest.volume:.0f} mm^3 of {sum(s.volume for s in solids):.0f}) is taken", UserWarning,
                  stacklevel=2)
    return largest


def _load(name: str, spec: P.VendorSpec, vendor_dir: Path) -> VendorPart:
    path = Path(vendor_dir) / spec.file if spec.file else None
    if path is not None and path.is_file():
        solid = step_solid(path)
        if solid is not None:
            return VendorPart(name, solid.moved(Location(*spec.align)), spec.mass_g, True, spec.source)
    return VendorPart(name, _datasheet_box(name, spec.size), spec.mass_g, False, spec.source)


@functools.cache
def load(name: str) -> VendorPart:
    return _load(name, P.VENDOR[name], VENDOR_DIR)


def step_shaped_prints_missing() -> dict[str, tuple[str, ...]]:
    """The STEP_SHAPED_PRINTS whose bought part is a datasheet box in this build (its STEP isn't in cad/vendor/):
    vendor part -> the printed parts that come out trimmed to the box instead of the STEP."""
    return {name: prints for name, prints in STEP_SHAPED_PRINTS.items() if not load(name).from_step}


def step_shaped_text() -> str:
    """One line on the R47 prints: trimmed to their vendor STEPs as validated, or which print STEPs differ and why."""
    from cad.parts import PART_COUNTS                      # only here: the counts for the file names
    missing = step_shaped_prints_missing()
    if not missing:
        return "; ".join(f"{', '.join(prints)} trimmed to {P.VENDOR[name].file} as validated"
                         for name, prints in STEP_SHAPED_PRINTS.items())
    return "; ".join(
        f"{P.VENDOR[name].file} isn't in cad/vendor/: " + ", ".join(f"{p}_x{PART_COUNTS[p]}.step" for p in prints)
        + " come out trimmed to the datasheet box instead and differ from the validated prints (put the STEP in "
          "cad/vendor/ first, see vendor/MANIFEST.md)"
        for name, prints in missing.items())
