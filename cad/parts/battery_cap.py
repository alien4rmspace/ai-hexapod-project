"""Battery cap: one of the 4S2P pack's two 26650 end caps (the rear one is this part turned about z).

Battery frame (cad.body.battery_location places it): origin at the centre of the pack's underside, x
forward, z up; built as the front cap, standing on the cells' wrap (z BATT_WRAP_T) at the pack's front end.
- A block holds the cells' ends: 2 rows x 4 columns of bores (CELL_D + FIT_PRESS wide, BATT_CAP_BORE deep, at a
  pitch of a bore plus BATT_CAP_WEB), BATT_CAP_WALL round the outer ones. Each bore is closed by a BATT_CAP_LIP
  past the cell's end with a BATT_CAP_WINDOW window through it, so the cell's end stays in view.
- Three balance-wire holes (BATT_CAP_WIRE_D) run through the block above the top row.
- A ledge stands out of the lip's face, over the block's full width and up to BATT_STOP_H, as far as the pack's
  end face (BATT_L / 2 less the wrap): the rail's stop tabs (or, on the turned rear cap, the latch) bear on it
  rather than on the lip, which leaves BATT_STRIP_ALLOW or more for the cells' nickel strips.
Print pose: standing on the pack's underside, print-up = battery +z, no support: each bore and window has a
teardrop roof toward +z, flat at its radius.
"""
from __future__ import annotations

import functools

from build123d import Align, Cylinder, Location, Part, Plane

from cad import params as P
from cad.part import BuiltPart
from cad.parts.femur import _EPS, _OVER, _box, _overhang, _yz_prism


def bore_d() -> float:
    """A cell's bore: the cell plus a snug press fit."""
    return P.CELL_D + P.FIT_PRESS


def pitch() -> float:
    """Bore centre to bore centre."""
    return bore_d() + P.BATT_CAP_WEB


def ledge_proud() -> float:
    """How far the ledge stands out of the lip's face, to the pack's end face."""
    return P.BATT_L / 2 - P.BATT_WRAP_T - lip_face_x()


def lip_face_x() -> float:
    """The lip's outer face, BATT_CAP_LIP past the cells' ends."""
    return P.CELL_L / 2 + P.BATT_CAP_LIP


def cell_centres() -> list[tuple[float, float]]:
    """The cells' axes (y, z), battery frame: 4 columns, 2 rows."""
    z0 = P.BATT_WRAP_T + P.BATT_CAP_WALL + bore_d() / 2
    return [(c * pitch(), z) for z in (z0, z0 + pitch()) for c in (-1.5, -0.5, 0.5, 1.5)]


def wire_holes() -> list[tuple[float, float]]:
    """The balance-wire holes' axes (y, z)."""
    z = cell_centres()[-1][1] + P.BATT_CAP_WIRE_DZ
    return [(c * pitch(), z) for c in (-1, 0, 1)]


def _round_hole(r: float, y: float, z: float, x0: float, x1: float, roof: bool = True) -> Part:
    """A hole along x between x0 and x1 at (y, z); with a teardrop roof toward +z, flat at r, if roof."""
    cyl = Cylinder(r, x1 - x0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    cut = Part(cyl.moved(Location(Plane(origin=(x0, y, z), x_dir=(0, 1, 0), z_dir=(1, 0, 0)))).wrapped)
    if roof:
        (ts, ta), (fs, fa) = _overhang(r)
        cut += _yz_prism([(y, z), (y + ts, z + ta), (y + fs, z + fa), (y - fs, z + fa), (y - ts, z + ta)], x0, x1)
    return cut


def ledge() -> Part:
    """The ledge out of the lip's face: full width, from the wrap up to BATT_STOP_H."""
    half = 1.5 * pitch() + bore_d() / 2 + P.BATT_CAP_WALL
    return _box(lip_face_x() - _EPS, lip_face_x() + ledge_proud(), -half, half, P.BATT_WRAP_T, P.BATT_STOP_H)


@functools.cache
def build() -> BuiltPart:
    if ledge_proud() < P.BATT_STRIP_ALLOW:
        raise ValueError(f"the cells' length leaves the ledge {ledge_proud():.2f} mm proud of the lip, under "
                         f"BATT_STRIP_ALLOW ({P.BATT_STRIP_ALLOW}): no room for the nickel strips")
    half = 1.5 * pitch() + bore_d() / 2 + P.BATT_CAP_WALL
    x_in, x_cell, x_lip = P.CELL_L / 2 - P.BATT_CAP_BORE, P.CELL_L / 2, lip_face_x()
    solid = _box(x_in, x_lip, -half, half, P.BATT_WRAP_T, P.BATT_WRAP_T + 2 * P.BATT_CAP_WALL + pitch() + bore_d())
    for y, z in cell_centres():
        solid -= _round_hole(bore_d() / 2, y, z, x_in - _OVER, x_cell)
        solid -= _round_hole(P.BATT_CAP_WINDOW / 2, y, z, x_cell - _EPS, x_lip + _EPS)
    for y, z in wire_holes():
        solid -= _round_hole(P.BATT_CAP_WIRE_D / 2, y, z, x_in - _OVER, x_lip + _OVER, roof=False)
    solid += ledge()                                  # after the windows: solid in front of the bottom row
    solid = Part(solid.wrapped)

    bb = solid.bounding_box()
    return BuiltPart(
        name="battery_cap", solid=solid, material=P.BODY_MATERIAL, print_class="frame",
        print_location=Location((-bb.min.X, -bb.min.Y, -bb.min.Z)),
        datums={}, screws=[], nuts=0, nut_pockets=[],
    )
