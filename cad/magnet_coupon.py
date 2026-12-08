"""Two small print tests for the Jetson case's magnet joint (the 2026-12-06 jetson-case design): a 16 x 16 mm square
of the deck's thickness with a deck-magnet pocket (CASE_DECK_POCKET), and one of the cover's pocket depth plus 1 mm with
a cover-magnet pocket (CASE_COVER_POCKET). Print them in ASA, pockets up, and glue a 6 x 2 mm magnet in each: the deck's
should sit 1 mm proud and slide into the cover's with a little play, before the deck and the cover are printed."""
from __future__ import annotations

from pathlib import Path

from build123d import Align, Box, Cylinder, Location, Part, export_step

from cad import params as P
from cad.part import BuiltPart

SIDE = 16.0                     # mm: the coupons' side (a test piece, not a part dimension)
_OVER = 0.5                     # mm: a cutter's overshoot through the top face


def _coupon(name: str, pocket: tuple[float, float], thick: float) -> BuiltPart:
    d, depth = pocket
    solid = Box(SIDE, SIDE, thick, align=(Align.CENTER, Align.CENTER, Align.MIN))
    solid -= Cylinder(d / 2, depth + _OVER, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(
        Location((0, 0, thick - depth)))
    return BuiltPart(name=name, solid=Part(solid.wrapped), material=P.BODY_MATERIAL, print_class="frame",
                     print_location=Location((SIDE / 2, SIDE / 2, 0)),      # built on its underside: print as built
                     datums={"top": Location((0, 0, thick))}, screws=[], nuts=0, nut_pockets=[])


def deck_coupon() -> BuiltPart:
    """The deck's thickness (DECK_T) with a CASE_DECK_POCKET pocket in its top's centre."""
    return _coupon("magnet_deck_coupon", P.CASE_DECK_POCKET, P.DECK_T)


def cover_coupon() -> BuiltPart:
    """The cover's pocket depth plus 1 mm thick, with a CASE_COVER_POCKET pocket in its top's centre."""
    return _coupon("magnet_cover_coupon", P.CASE_COVER_POCKET, P.CASE_COVER_POCKET[1] + 1.0)


def write_steps(out_dir: Path) -> list[Path]:
    """out_dir/<coupon>.step per coupon, in its print pose."""
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    paths = []
    for part in (deck_coupon(), cover_coupon()):
        solid = part.solid.moved(part.print_location)
        solid.label = part.name
        path = out_dir / f"{part.name}.step"
        if not export_step(solid, path):
            raise OSError(f"couldn't write {path}")
        paths.append(path)
    return paths
