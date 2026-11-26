"""Assembly-path helpers (R19): a part slides onto its holder at its seated position, along a fixed direction,
from clear of everything to seated; and the overlap test the checks share. The part modules' path and fit checks
and the tests use them (they lived in tests/cad/paths.py until Task 13 lifted the checks into run_all)."""
import math

from build123d import Align, Cylinder, Location, Vector

from cad import params as P


def _apart(a, b) -> bool:
    ba, bb = a.bounding_box(), b.bounding_box()
    return (ba.min.X > bb.max.X or bb.min.X > ba.max.X or ba.min.Y > bb.max.Y or bb.min.Y > ba.max.Y
            or ba.min.Z > bb.max.Z or bb.min.Z > ba.max.Z)


def hits(a, b) -> float:
    """Intersection volume, with a bounding-box prefilter (a Solid's empty intersection is None)."""
    if _apart(a, b):
        return 0.0
    common = a & b
    return 0.0 if common is None else common.volume


def path_overlaps(rider, obstacles, direction, step: float = 2.0) -> list[tuple[float, int, float]]:
    """Back the seated `rider` off against `direction` until its bounding box clears every
    obstacle, then step it in to seated. Returns (distance from seated, obstacle index, volume)
    for every step where it overlaps an obstacle by more than CLEAR_VOL."""
    d = Vector(*direction).normalized()
    start = step
    while not all(_apart(rider.moved(Location(tuple(d * -start))), o) for o in obstacles):
        start += step
    n = math.ceil(start / step)
    bad = []
    for k in range(n, -1, -1):
        t = start * k / n
        moved = rider.moved(Location(tuple(d * -t)))
        for i, o in enumerate(obstacles):
            v = hits(moved, o)
            if v > P.CLEAR_VOL:
                bad.append((round(t, 2), i, round(v, 3)))
    return bad


def servo_without_centre_screw(solid, g: P.ServoGeom):
    """A servo (servo frame) with the horn's centre-screw head taken off: it goes in last (R19)."""
    head = Cylinder(P.HORN_CENTRE_HOLE_D / 2, 3.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return solid - head.moved(Location((0, 0, g.horn_h - 0.01)))


def housing_and_horn(solid, g: P.ServoGeom):
    """A datasheet-box servo (servo frame) with its horn disc added, horn_d across, up to horn_h."""
    horn = Cylinder(g.horn_d / 2, g.horn_h, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return solid + horn
