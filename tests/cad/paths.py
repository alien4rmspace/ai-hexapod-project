"""Insertion-path helpers shared by the CAD tests (R19): a rider slides onto its holder at its
seated axial position, along a fixed direction, from clear of everything to seated."""
import math

from build123d import Align, Box, Cylinder, Location, Part, Vector

from cad import params as P


def _apart(a, b) -> bool:
    ba, bb = a.bounding_box(), b.bounding_box()
    return (ba.min.X > bb.max.X or bb.min.X > ba.max.X or ba.min.Y > bb.max.Y or bb.min.Y > ba.max.Y
            or ba.min.Z > bb.max.Z or bb.min.Z > ba.max.Z)


def hits(a, b) -> float:
    """Intersection volume, with a bounding-box prefilter."""
    return 0.0 if _apart(a, b) else (a & b).volume


def path_overlaps(rider, obstacles, direction, step: float = 2.0) -> list[tuple[float, int, float]]:
    """Back the seated `rider` off against `direction` until its bounding box clears every
    obstacle, then step it in to seated. Returns (distance from seated, obstacle index, volume)
    for every step where it overlaps an obstacle by more than 0.01 mm^3."""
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
            if v > 0.01:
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


def rider_stand_in(s, direction: tuple[float, float], half_h: float = P.FEMUR_HALF_H) -> Part:
    """A rider built from the pitch stack s, in the servo frame, pointing along `direction` (servo
    x, y): hub on the horn face, horn and idler cheeks (round ends of half_h, run out past
    PITCH_CLEVIS_R) and a MIN_WALL bridge joining them at PITCH_CLEVIS_R."""
    ang = math.degrees(math.atan2(direction[1], direction[0]))
    reach = P.PITCH_CLEVIS_R + P.MIN_WALL

    def slab(z0, z1, x0, x1):
        b = Box(x1 - x0, 2 * half_h, z1 - z0, align=(Align.MIN, Align.CENTER, Align.MIN))
        return b.moved(Location((x0, 0, z0)))

    def cheek(z0, z1):
        z0, z1 = sorted((z0, z1))
        disc = Cylinder(half_h, z1 - z0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Location((0, 0, z0)))
        return disc + slab(z0, z1, 0.0, reach)

    rider = cheek(s.horn_cheek_in, s.horn_cheek_out) + cheek(s.idler_cheek_out, s.idler_cheek_in)
    rider += slab(s.idler_cheek_out, s.horn_cheek_out, P.PITCH_CLEVIS_R, reach)
    hub = Cylinder(s.hub_d / 2, s.horn_cheek_in - s.horn_face, align=(Align.CENTER, Align.CENTER, Align.MIN))
    rider += hub.moved(Location((0, 0, s.horn_face)))
    return Part(rider.moved(Location((0, 0, 0), (0, 0, ang))).wrapped)
