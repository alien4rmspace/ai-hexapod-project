"""The pan turntable as a drop-in unit through the arm pad (spec 5.1, 5.2): two 6808 bearings in a PETG housing, the
pan STS3215 hanging under the body's top plate.

Frames. The torso frame is the body's (z up, x forward). The arm frame has its origin on the pan output (the
official shoulder frame, torso (ARM_PAD_X, 0, BODY_TOP_Z + ARM_BASE_PAN_Z)), x forward at pan 0, y left, z up; parts
built in it are placed in the torso by `arm.pan_output()`.

The stack, in torso z from the top: the hub's top face (TT_HUB_TOP_Z, the new bracket's flange on it, under arm z
TT_BRACKET_CUT_Z), the clamp ring over the upper bearing's inner race (TT_CLAMP_T, beside the hub's web), the two
bearings TT_BEARING_GAP apart, the hub's own shoulder under the lower one's inner race (TT_HUB_LIP_T, down to
TT_HUB_BOTTOM_Z): R8, the hub goes into the bearings from below. In the hub's bore the coupling (`coupling_room`) joins
its web to the servo's horn (TT_HORN_Z), the servo hanging with its housing top at TT_SERVO_TOP_Z, so its plugs clear
the floor by TT_NOSE_CLEAR.

The first section holds the stack's layout; the second the fixed parts' (the carrier in the servo's frame, the
window through the pad, the flange's outline and bolts, the lead's route); the third the turning parts' (the hub's
bolts, the coupling's discs, each part placed in the arm frame, the arm frame in the shoulder link's meshes'
(`arm_to_mesh`), and the running clearance of what turns against what doesn't); the fourth writes the STLs of the
shoulder link's turntable meshes, the new bracket (cad.parts.arm_shoulder_bracket) and the turning parts
(`write_assets`, `python -m cad.turntable`), which cad.so101 places on that link.
"""
from __future__ import annotations

import math
import sys
from collections.abc import Sequence
from pathlib import Path
from typing import NamedTuple

from build123d import Align, Box, Cylinder, Edge, Location, Part, Shape, Vector

from cad import params as P
from cad import vendor_parts

ARM_FRAME = "arm frame: origin on the pan output, x forward at pan 0, y left, z up (arm.pan_output() places it)"


def servo_location() -> Location:
    """The pan STS3215's VENDOR "sts3215" frame in the torso: origin on the output axis at the housing top, +z up out of
    the shaft, +x to the far end, which points back (-x) turned TT_SERVO_YAW_DEG about the pan axis toward +y."""
    return Location((P.ARM_PAD_X, 0.0, P.TT_SERVO_TOP_Z), (0.0, 0.0, 180.0 - P.TT_SERVO_YAW_DEG))


def servo_footprint() -> list[tuple[float, float]]:
    """The bare housing's outline in torso xy: the bounding box of the servo solid in its frame, turned by
    servo_location()."""
    bb = vendor_parts.load("sts3215").solid.bounding_box()
    loc = servo_location()
    corners = [(bb.min.X, bb.min.Y), (bb.max.X, bb.min.Y), (bb.max.X, bb.max.Y), (bb.min.X, bb.max.Y)]
    out = []
    for x, y in corners:
        p = (loc * Location((x, y, 0.0))).position
        out.append((p.X, p.Y))
    return out


def bearing_rings() -> tuple[Shape, Shape]:
    """(inner ring, outer ring): Ø40 to Ø BEARING_6808_RING_D and that to Ø52, each BEARING_6808[2] tall on the z axis
    with its bottom at z 0."""
    d, D, w = P.BEARING_6808
    ring_d = P.BEARING_6808_RING_D

    def ring(od: float, bore: float) -> Shape:
        return (Cylinder(od / 2, w, align=(Align.CENTER, Align.CENTER, Align.MIN))
                - Cylinder(bore / 2, w, align=(Align.CENTER, Align.CENTER, Align.MIN)))

    return ring(ring_d, d), ring(D, ring_d)


def bearing_locations() -> tuple[Location, Location]:
    """(lower, upper) bearing placements in the torso."""
    lower, upper = (Location((P.ARM_PAD_X, 0.0, z)) for z in P.TT_BEARING_Z)
    return lower, upper


class Room(NamedTuple):
    z0: float   # torso z, bottom
    z1: float   # torso z, top
    r: float    # radius from the pan axis


def coupling_room() -> Room:
    """The coupling's room: from the horn face to under the hub's web (which spans the clamp ring's height, TT_CLAMP_T
    under the hub's top), inside the bearings' bore less a wall and the running clearance."""
    return Room(P.TT_HORN_Z, P.TT_HUB_TOP_Z - P.TT_CLAMP_T, P.BEARING_6808[0] / 2 - P.MIN_WALL - P.TT_RUN_CLEAR)


# --- The fixed parts' layout (spec 5.3): the carrier in the servo's frame, the window, the flange and the lead ---

_ARC_SEGMENTS = 64   # a circle's sides where the flange's outline goes round it (circumscribed; not a part dimension)


def _yaw() -> tuple[float, float]:
    """(cos, sin) of the servo frame's turn about the pan axis (servo_location's)."""
    a = math.radians(180.0 - P.TT_SERVO_YAW_DEG)
    return math.cos(a), math.sin(a)


def servo_to_torso(x: float, y: float) -> tuple[float, float]:
    """A servo-frame (x, y) in torso xy (servo_location's turn, about the pan axis)."""
    c, s = _yaw()
    return P.ARM_PAD_X + c * x - s * y, s * x + c * y


def _servo_x_at(torso_x: float, y: float) -> float:
    """The servo x where the servo-frame line at y meets the torso plane x = torso_x."""
    c, s = _yaw()
    return (torso_x - P.ARM_PAD_X + s * y) / c


class CarrierLayout(NamedTuple):
    """The carrier's outline in the servo frame (x to the far end, z 0 on the housing's top); its rear face is the
    torso plane x = TT_CARRIER_REAR_X (`carrier_rear_x`)."""
    near: float     # x of the side walls' front ends, SERVO_CLEAR ahead of the housing's output end
    far: float      # x of the rear block's front face, SERVO_CLEAR behind the housing's far end
    inner: float    # |y| of the side walls' inner faces, SERVO_CLEAR off the housing's flat sides
    outer: float    # |y| of their outer faces, MIN_WALL out
    lug_x: float    # x of the lugs' front faces: MIN_WALL ahead of their M3's hole
    lug_y: float    # |y| of the lugs' outer faces: MIN_WALL past their M3's hole
    bottom: float   # z of the walls', lugs' and rear block's underside: the M3's grip below its nut's face
    cut: float      # z of the lugs' tops, on the flange's underside (the pad's top face); the walls stop here ahead
                    # of the pan axis and inside the coupling's room's reach
    top: float      # z of the plate's top face: MIN_WALL over its underside, SERVO_CLEAR over the housing's top


def carrier_layout() -> CarrierLayout:
    far_x, half = P.ARM_PAN_HOUSING
    bx, by = P.TT_CARRIER_BOLT
    hole = P.M3_CLEAR / 2 + P.MIN_WALL
    nut_face = P.BODY_TOP_Z + P.TT_HOUSING_FLANGE_T - P.M3_NUT_DEPTH
    grip = P.TT_CARRIER_SCREW - P.M3_NUT_H - P.M3_PROTRUDE
    return CarrierLayout(near=-P.STS3215_GEOM.shaft_from_end - P.SERVO_CLEAR, far=far_x + P.SERVO_CLEAR,
                         inner=half + P.SERVO_CLEAR, outer=half + P.SERVO_CLEAR + P.MIN_WALL,
                         lug_x=bx - hole, lug_y=by + hole, bottom=nut_face - grip - P.TT_SERVO_TOP_Z,
                         cut=P.BODY_TOP_Z - P.TT_SERVO_TOP_Z, top=P.SERVO_CLEAR + P.MIN_WALL)


def carrier_rear_x(y: float) -> float:
    """The servo x of the carrier's rear face (the torso plane x = TT_CARRIER_REAR_X) at servo y."""
    return _servo_x_at(P.TT_CARRIER_REAR_X, y)


def window() -> list[tuple[float, float]]:
    """The window through the pad (torso xy, anticlockwise): the carrier's section through it (its side walls, the lugs
    beside their rear ends and its rear face; the bare servo between the walls' front ends) grown FIT_SLIP, its rear
    edge on the torso line x = TT_CARRIER_REAR_X - FIT_SLIP. It holds servo_footprint() grown SERVO_CLEAR."""
    lay, g = carrier_layout(), P.FIT_SLIP
    front, side, lug_x, lug_y = lay.near - g, lay.outer + g, lay.lug_x - g, lay.lug_y + g
    rear = P.TT_CARRIER_REAR_X - g
    pts = [servo_to_torso(front, -side), servo_to_torso(lug_x, -side), servo_to_torso(lug_x, -lug_y)]
    pts.append((rear, servo_to_torso(_servo_x_at(rear, -lug_y), -lug_y)[1]))
    pts.append((rear, servo_to_torso(_servo_x_at(rear, lug_y), lug_y)[1]))
    pts += [servo_to_torso(lug_x, lug_y), servo_to_torso(lug_x, side), servo_to_torso(front, side)]
    return pts


def flange_bolts() -> list[tuple[float, float]]:
    """The flange's M3s down into the pad's nuts, torso xy (TT_FLANGE_BOLTS)."""
    return [tuple(b) for b in P.TT_FLANGE_BOLTS]


def carrier_bolts() -> list[tuple[float, float]]:
    """The carrier's two M3s up into nuts in the flange, torso xy (TT_CARRIER_BOLT, either side of the servo)."""
    x, y = P.TT_CARRIER_BOLT
    return [servo_to_torso(x, s * y) for s in (1.0, -1.0)]


def _hull(points: list[tuple[float, float]]) -> list[tuple[float, float]]:
    """The convex hull, anticlockwise (Andrew's monotone chain)."""
    pts = sorted(set(points))

    def half(seq):
        out = []
        for p in seq:
            while len(out) >= 2 and ((out[-1][0] - out[-2][0]) * (p[1] - out[-2][1])
                                     - (out[-1][1] - out[-2][1]) * (p[0] - out[-2][0])) <= 0:
                out.pop()
            out.append(p)
        return out

    lower, upper = half(pts), half(reversed(pts))
    return lower[:-1] + upper[:-1]


def _circle(cx: float, cy: float, r: float) -> list[tuple[float, float]]:
    """A polygon round the circle (circumscribed, _ARC_SEGMENTS sides)."""
    rc = r / math.cos(math.pi / _ARC_SEGMENTS)
    return [(cx + rc * math.cos(2 * math.pi * k / _ARC_SEGMENTS), cy + rc * math.sin(2 * math.pi * k / _ARC_SEGMENTS))
            for k in range(_ARC_SEGMENTS)]


def flange_outline() -> list[tuple[float, float]]:
    """The housing flange's plan outline (torso xy, anticlockwise), on the pad's top face: the convex hull of the tube
    round the seats, each flange bolt's counterbore with MIN_WALL round it, the carrier's nuts' walls (their grown
    hexes, nut_wall_violations') and the window, which it covers."""
    tube = (P.BEARING_6808[1] + P.FIT_PRESS) / 2 + P.TT_HOUSING_WALL
    cbore = (P.M3_HEAD_D + P.FIT_SLIP) / 2 + P.MIN_WALL
    nut = (P.M3_NUT_AF + 2 * P.M3_NUT_WALL) / math.sqrt(3)
    pts = _circle(P.ARM_PAD_X, 0.0, tube) + window()
    for x, y in flange_bolts():
        pts += _circle(x, y, cbore)
    for x, y in carrier_bolts():
        pts += _circle(x, y, nut)
    return _hull(pts)


def lead_route(port: int) -> list[tuple[Vector, tuple[float, float, float]]]:
    """The pan servo's bus lead from plug `port` (torso frame; (point, half-sizes x, y, z) for cad.leg._ribbon, the
    lead flat, BUS_LEAD): where its bend off the plug ends (cad.arm._plug_exit's, BUS_LEAD_BEND_R behind the connector
    at the bend's height, in this servo's frame); under the servo to behind its far end, in the middle of the carrier's
    slot (between the rear block's front face and the rear face, on the servo's centre plane); straight up the slot
    and out above the housing's flange, BUS_LEAD_BEND_R over its top face, where it turns off toward the arm."""
    from cad.arm import _plug_exit                       # here, not at the top: cad.arm comes to import this module
    w, t = P.BUS_LEAD
    flat = (t / 2, w / 2, t / 2)
    x, y, _, z_run = _plug_exit(port)
    start = (servo_location() * Location((x + P.BUS_LEAD_BEND_R, y, z_run))).position
    sx, sy = servo_to_torso((carrier_layout().far + carrier_rear_x(0.0)) / 2, 0.0)
    top = P.BODY_TOP_Z + P.TT_HOUSING_FLANGE_T + P.BUS_LEAD_BEND_R
    return [(start, flat), (Vector(sx, sy, start.Z), flat), (Vector(sx, sy, top), flat)]


# --- The turning parts (spec 5.4, 5.5; R8, R10): the hub's bolts and the running clearance ---

_SWEEP_TOL = 0.001   # mm, the tessellation tolerance _swept reads a slab's most radius at (not a part dimension)

TURNING_PARTS = ("arm_pan_hub", "arm_pan_clamp", "arm_pan_spacer", "arm_pan_disc_upper")   # the shoulder link's
FIXED_COUPLING = ("arm_pan_horn_adapter", "arm_pan_disc_lower", "arm_pan_nut_keeper")   # the torso's: spec 5.11's
                                                                 # servo half (the keeper: R18)
_DISC_NAMES = {"arm_pan_disc_lower": 0, "arm_pan_disc_upper": 1}


def hub_bolts() -> list[tuple[float, float]]:
    """The hub's M3s up through its web into the new bracket's flange, arm-frame xy: on TT_BORE_BOLT_R at
    TT_HUB_BOLT_DEG (R10), where the stock bracket leaves their nuts room.

    For Task 5: each goes in from below, through the empty bore before the coupling, its head on the web's underside
    (TT_CLAMP_T under the hub's top); its nut in a pocket M3_NUT_DEPTH deep in the flange's top face, so the grip is
    TT_CLAMP_T + TT_FLANGE_T - M3_NUT_DEPTH = 5.2 and the screw an M3 x 10 (fasteners.screw_length; booked on the hub,
    its nut on the bracket). A nut on the flange's top instead would take an M3 x 12."""
    r = P.TT_BORE_BOLT_R
    return [(r * math.cos(math.radians(a)), r * math.sin(math.radians(a))) for a in P.TT_HUB_BOLT_DEG]


def _annulus(r0: float, r1: float, z0: float, z1: float) -> Part:
    """The ring r0..r1 about the arm z axis, z0..z1 (a disc when r0 is 0)."""
    c = Cylinder(r1, z1 - z0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    if r0 > 0:
        c -= Cylinder(r0, z1 - z0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return Part(c.moved(Location((0.0, 0.0, z0))).wrapped)


def _swept(solid: Shape) -> list[Part]:
    """`solid` (arm frame) turned a full turn about the pan axis (arm z), held conservatively as rings: between each
    two heights where one of its faces starts or ends, the ring from its least radius in that slab (exact, its distance
    to the axis) to its most (its tessellation's, to within _SWEEP_TOL; exact on faces round the axis). A slab across a
    sloping face (a chamfer, a cone) takes that face's widest radius over its whole height."""
    zs = set()
    for f in solid.faces():
        fb = f.bounding_box()
        zs.update((round(fb.min.Z, 6), round(fb.max.Z, 6)))
    bb = solid.bounding_box()
    zs = sorted(zs)
    axis = Edge.make_line((0.0, 0.0, bb.min.Z - 1.0), (0.0, 0.0, bb.max.Z + 1.0))
    size = 2 * max(abs(bb.min.X), abs(bb.max.X), abs(bb.min.Y), abs(bb.max.Y)) + 2.0
    rings = []
    for z0, z1 in zip(zs, zs[1:]):
        if z1 - z0 < 1e-5:
            continue
        slab = Part((solid & Box(size, size, z1 - z0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(
            Location((0.0, 0.0, z0)))).wrapped)
        if not slab.solids() or slab.volume < P.CLEAR_VOL:
            continue
        r0 = slab.distance_to(axis)
        r1 = max(math.hypot(v.X, v.Y) for f in slab.faces() for v in f.tessellate(_SWEEP_TOL, 0.05)[0])
        rings.append(_annulus(r0, r1, z0, z1))
    return rings


def _running_gaps(turning: dict[str, Shape], fixed: dict[str, Shape],
                  contacts: frozenset[tuple[str, str]] = frozenset()) -> list[str]:
    """One line for each turning part (arm frame, swept a full turn: `_swept`) that comes within TT_RUN_CLEAR of a
    fixed one (arm frame), but at the designed contacts, (turning, fixed) pairs."""
    out = []
    for t_name, t_solid in turning.items():
        rings = _swept(t_solid)
        for f_name, f_solid in fixed.items():
            if (t_name, f_name) in contacts:
                continue
            fb = f_solid.bounding_box()
            gap = math.inf
            for ring in rings:
                rb = ring.bounding_box()
                if any(lo > hi + P.TT_RUN_CLEAR for lo, hi in ((rb.min.X, fb.max.X), (fb.min.X, rb.max.X),
                                                               (rb.min.Y, fb.max.Y), (fb.min.Y, rb.max.Y),
                                                               (rb.min.Z, fb.max.Z), (fb.min.Z, rb.max.Z))):
                    continue
                gap = min(gap, ring.distance_to(f_solid))
            if gap < P.TT_RUN_CLEAR - 1e-6:
                out.append(f"{t_name} turning comes {gap:.3f} mm from {f_name} (TT_RUN_CLEAR {P.TT_RUN_CLEAR:g})")
    return out


def disc_locations() -> tuple[Location, Location]:
    """(lower, upper) placements of cad.parts.arm_pan_disc in the arm frame: each on its mid-plane (TT_DISC_Z), turned
    so its raised pair of bosses is the pair it sits on. The lower disc's is on the A axes (TT_COUPLING_DEG), on the
    horn adapter's pads. The upper disc's is on the B' axes, 90 on, on the spacer."""
    from cad.parts.arm_pan_disc import RAISED_DEG
    pz = P.BODY_TOP_Z + P.ARM_BASE_PAN_Z
    turn = (P.TT_COUPLING_DEG - RAISED_DEG[0], P.TT_COUPLING_DEG + 90.0 - RAISED_DEG[0])
    lower, upper = (Location((0.0, 0.0, z - pz), (0.0, 0.0, a)) for z, a in zip(P.TT_DISC_Z, turn))
    return lower, upper


def part_solid(name: str) -> Shape:
    """Each TURNING_PARTS and FIXED_COUPLING name as placed in the arm frame: a part's own solid, or the disc at its
    disc_locations()."""
    import importlib
    if name in _DISC_NAMES:
        disc = importlib.import_module("cad.parts.arm_pan_disc").build().solid
        return disc.moved(disc_locations()[_DISC_NAMES[name]])
    if name not in TURNING_PARTS + FIXED_COUPLING:
        raise KeyError(f"{name} is not a turntable part")
    return importlib.import_module(f"cad.parts.{name}").build().solid


def arm_to_mesh(mesh: str) -> Location:
    """The arm frame in shoulder mesh `mesh`'s frame: the mesh's pose in the shoulder link, inverted, times the arm
    frame in that link (`link_locations(0)["shoulder"].inverse() * pan_output()`). A solid built in the arm frame,
    moved by it, sits in the mesh's frame. The mesh is looked up on the fitted shoulder (so101.links(): the new
    bracket, the turning parts), then on the official one (the stock bracket). KeyError if neither carries it."""
    from cad import arm, so101                  # here, not at the top: cad.arm imports this module
    fitted, official = (next(l for l in links if l.name == arm.SHOULDER).meshes
                        for links in (so101.links(), so101.official_links()))
    m = next((m for m in (*fitted, *official) if m.name == mesh), None)
    if m is None:
        raise KeyError(f"the shoulder link carries no mesh {mesh!r}")
    arm_in_link = arm.link_locations([0.0] * len(so101.joint_names()))[arm.SHOULDER].inverse() * arm.pan_output()
    return arm.frame(m.pos, m.quat).inverse() * arm_in_link


def _servo_without_horn() -> Shape:
    """The pan servo in the arm frame, less its horn and centre screw, which turn with the coupling: everything inside
    ARM_PAN_TURN_R from its housing top up through the coupling's room."""
    pz = P.BODY_TOP_Z + P.ARM_BASE_PAN_Z
    to_arm = Location((-P.ARM_PAD_X, 0.0, -pz))
    servo = vendor_parts.load("sts3215").solid.moved(to_arm * servo_location())
    return servo - _annulus(0.0, P.ARM_PAN_TURN_R, P.TT_SERVO_TOP_Z - pz, coupling_room().z1 - pz)


def running_gap_problems() -> list[str]:
    """Review Focus 5: one line for each turning part that comes within TT_RUN_CLEAR of a fixed one, each turned a full
    turn about the pan axis (`_swept`).
    - Turning: the hub, the clamp ring, the spacer, both discs, the horn adapter, the A-nut keeper, and both bearings'
      inner rings.
    - Fixed: the housing, the carrier, the servo without its horn, and both outer rings.
    - The designed contacts are left out: each inner ring on its own outer ring. The plan's others are turning on
      turning (the inner rings on the hub and the ring, the adapter on the horn) or fixed on fixed (the outer rings in
      the housing), which this doesn't pair."""
    import importlib
    pz = P.BODY_TOP_Z + P.ARM_BASE_PAN_Z
    to_arm = Location((-P.ARM_PAD_X, 0.0, -pz))
    inner, outer = bearing_rings()
    turning = {n: part_solid(n) for n in TURNING_PARTS + FIXED_COUPLING}
    fixed = {n: importlib.import_module(f"cad.parts.{n}").build().solid for n in ("arm_pan_housing", "arm_pan_carrier")}
    fixed["servo"] = _servo_without_horn()
    for k, loc in zip(("lower", "upper"), bearing_locations()):
        turning[f"inner ring {k}"] = inner.moved(to_arm * loc)
        fixed[f"outer ring {k}"] = outer.moved(to_arm * loc)
    contacts = frozenset((f"inner ring {k}", f"outer ring {k}") for k in ("lower", "upper"))
    return _running_gaps(turning, fixed, contacts)


# --- the shoulder link's meshes: the new bracket (cad.parts.arm_shoulder_bracket) and the turning parts ---

def write_assets() -> list[Path]:
    """Write so101.ASSETS_DIR / f"{name}.stl" for each so101.TURNTABLE_MESHES name, in m in its mesh frame (as the
    official meshes): the bracket in the stock bracket's (cad.parts.arm_shoulder_bracket, from the SO-101 STEPs), each
    turning part in the arm frame (part_solid). Each is arm.mesh_solid's solid over 1000 (twin_jaw.metres), meshed at
    cad.urdf.VISUAL_TOL, the linear deflection over 1000 too, as twin_jaw.write_assets."""
    from cad import arm, so101, twin_jaw, urdf
    so101.ASSETS_DIR.mkdir(parents=True, exist_ok=True)
    tol = (urdf.VISUAL_TOL[0] / 1000, urdf.VISUAL_TOL[1])
    out = []
    for name in so101.TURNTABLE_MESHES:
        path = so101.ASSETS_DIR / f"{name}.stl"
        urdf.write_stl([twin_jaw.metres(arm.mesh_solid(name))], path, tol)
        out.append(path)
    return out


def main(argv: Sequence[str] | None = None) -> int:
    """`python -m cad.turntable`: build the shoulder bracket from the official STEPs and the turning parts, and write
    their STLs (write_assets), naming each. Without the STEPs, say what's missing and how to fetch it
    (arm.official_steps_missing) and return 1."""
    import argparse

    from cad import arm, so101
    argparse.ArgumentParser(prog="python -m cad.turntable", description=main.__doc__).parse_args(argv)
    if not so101.official_steps_present():
        print(arm.official_steps_missing())
        return 1
    for path in write_assets():
        print(path)
    return 0


if __name__ == "__main__":
    sys.exit(main())
