"""The pan turntable as a drop-in unit through the arm pad (spec 5.1, 5.2): two 6808 bearings in a printed housing, the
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
(`arm_to_mesh`), and the running clearance of what turns against what doesn't); then what cad.checks.turntable_checks
reads (spec 5.3, 5.10): the loads at SHOCK_FACTOR times the worst pick (`loads`: the bearings, their seats and the
upper ledge, the hub's and the flange's bolts by `bolt_tension`, the new bracket's section, `bracket_section`), the
hanging servo, its plugs and its leads against the body (`nose_gaps`, R22) and the flange bolts' reach with the arm on,
its other joints at zero (`bolt_reach`, R23); then the shoulder link's inertial from its parts (spec 5.11:
`shoulder_inertial`, P.SHOULDER_INERTIAL, printed by `python -m cad.turntable --inertial`; its fasteners,
`shoulder_fasteners`) and its new bracket's collision box (`bracket_box`); the last writes the STLs of the shoulder
link's turntable meshes, the new bracket (cad.parts.arm_shoulder_bracket) and the turning parts (`write_assets`,
`python -m cad.turntable`), which cad.so101 places on that link.
"""
from __future__ import annotations

import functools
import math
import sys
from collections.abc import Sequence
from pathlib import Path
from typing import NamedTuple

from build123d import Align, Box, Cylinder, Edge, Location, Part, Plane, Shape, Vector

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


def _gap_table(turning: dict[str, Shape], fixed: dict[str, Shape],
               contacts: frozenset[tuple[str, str]] = frozenset()) -> dict[tuple[str, str], float]:
    """(turning, fixed) -> how near the turning part (arm frame, swept a full turn: `_swept`) comes to the fixed one
    (arm frame), mm: measured where a swept ring's box comes within TT_RUN_CLEAR of the fixed part's, inf where none
    does; the designed contacts, (turning, fixed) pairs, left out."""
    out = {}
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
            out[(t_name, f_name)] = gap
    return out


def _gap_lines(table: dict[tuple[str, str], float]) -> list[str]:
    """One line for each pair of `_gap_table` under TT_RUN_CLEAR."""
    return [f"{t_name} turning comes {gap:.3f} mm from {f_name} (TT_RUN_CLEAR {P.TT_RUN_CLEAR:g})"
            for (t_name, f_name), gap in table.items() if gap < P.TT_RUN_CLEAR - 1e-6]


def _running_gaps(turning: dict[str, Shape], fixed: dict[str, Shape],
                  contacts: frozenset[tuple[str, str]] = frozenset()) -> list[str]:
    """One line for each turning part (arm frame, swept a full turn: `_swept`) that comes within TT_RUN_CLEAR of a
    fixed one (arm frame), but at the designed contacts, (turning, fixed) pairs."""
    return _gap_lines(_gap_table(turning, fixed, contacts))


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


def running_gaps() -> dict[tuple[str, str], float]:
    """Review Focus 5: (turning, fixed) -> how near each turning part comes to each fixed one, each turned a full turn
    about the pan axis (`_gap_table`: measured within TT_RUN_CLEAR of their boxes, else inf).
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
    return _gap_table(turning, fixed, contacts)


def running_gap_problems(gaps: dict[tuple[str, str], float] | None = None) -> list[str]:
    """Review Focus 5: one line for each turning part that comes within TT_RUN_CLEAR of a fixed one (running_gaps(),
    or the table given)."""
    return _gap_lines(running_gaps() if gaps is None else gaps)


# --- the loads (spec 5.10): SHOCK_FACTOR times the worst pick's tipping and the turning weight, through the unit ---

_PIVOT_TOL = 1e-9               # mm^2: a bolt group whose sum of d^2 is under this pivots on its bolts (no dimension)
BRACKET_SECTION_ABOVE = 0.5     # mm: the bracket's section is checked this far over its cut, in the stock part just
                                # clear of the flange's fused join (the plan's; not a part dimension)
LAYER_LIMIT_DEG = 45.0          # a section whose plane's normal lies within this of its part's print z bends across the
                                # layers (ARM_LAYER_MPA); past it, along them (ASA_STRENGTH_ALONG_MPA)


def bolt_tension(points: Sequence[tuple[float, float]], moment_nmm: float, step_deg: float = 1.0) -> float:
    """N: the worst bolt's tension in a group (xy, mm) holding a tipping moment (N*mm) that may point any way: over the
    tipping directions every step_deg, each bolt's M d_i / sum(d_j^2), d its distance from the pattern's centroid along
    the direction (the group pivots on the centroidal axis square to it; the bolts on the far side take none). inf
    where some direction finds every bolt on that axis (one bolt, or a row along it)."""
    n = len(points)
    cx, cy = sum(x for x, _ in points) / n, sum(y for _, y in points) / n
    worst = 0.0
    for k in range(math.ceil(360.0 / step_deg - 1e-9)):
        a = math.radians(k * step_deg)
        d = [(x - cx) * math.cos(a) + (y - cy) * math.sin(a) for x, y in points]
        s = sum(v * v for v in d)
        if s < _PIVOT_TOL:
            return math.inf
        worst = max(worst, moment_nmm * max(d) / s)
    return worst


def upper_ledge_area() -> float:
    """mm^2: where the upper outer race sits on the housing's flat upper ledge (cad.parts.arm_pan_housing), from the
    ledge's bore (TT_LEDGE_D) out to the race's OD. R8 puts the weight there: the bracket's flange, the clamp ring, the
    upper inner race, its balls, its outer race, this ledge. The upward load (the hub's shoulder, the lower race) bears
    on the lower ledge, a 45 deg cone over the lower race, instead."""
    return math.pi / 4 * (P.BEARING_6808[1] ** 2 - P.TT_LEDGE_D ** 2)


class BracketSection(NamedTuple):
    """The new bracket's checked section (`bracket_section`), its skin alone (cad.stiffness.section_properties)."""
    z: float                  # arm z of its level plane
    ix: float                 # mm^4, its second moment bending about the arm frame's x
    cx: float                 # mm, its farthest fibre from that axis
    iy: float                 # the same about y
    cy: float
    area: float               # mm^2, its skin's area: the axial load's
    layer_angle_deg: float    # the plane's normal off the bracket's print z
    limit_mpa: float          # ARM_LAYER_MPA within LAYER_LIMIT_DEG of it, else ASA_STRENGTH_ALONG_MPA


def _skin_area(solid: Shape, plane: Plane) -> float:
    """mm^2: the area of the solid's section by the plane that cad.stiffness.section_properties counts, the skin (each
    section face less its inward offset by the link print class's walls; a face whose offset fails or vanishes counts
    whole), from that function's own helpers."""
    import numpy as np

    from cad import stiffness
    origin = np.array(tuple(plane.origin))
    a, b, skin = np.array(tuple(plane.x_dir)), np.array(tuple(plane.y_dir)), stiffness._skin()
    total = 0.0
    for f in stiffness._section_faces(solid, plane):
        inner, _ = stiffness._inside_offset(f, skin, origin, a, b)
        total += stiffness._moments(f, origin, a, b)[0] - (0.0 if inner is None else float(inner[0]))
    return total


@functools.cache
def bracket_section() -> BracketSection:
    """The new bracket's (cad.parts.arm_shoulder_bracket) section where its top arm meets the flange (spec 5.6, 5.10):
    level at arm z TT_BRACKET_CUT_Z + BRACKET_SECTION_ABOVE, the stock part just over the cut, bending about the arm
    frame's x and y, its skin alone (the infill as void: errs safe), and its limit by the bracket's print pose (its
    print_location: upright, the flange's underside on the bed). Needs the official STEPs (FileNotFoundError naming
    them)."""
    from cad import arm, stiffness
    from cad.parts import arm_shoulder_bracket
    arm._need_official_steps()
    part = arm_shoulder_bracket.build()
    to_mesh = part.datums["pan_output"]                       # the arm frame in the bracket's own
    solid = part.solid.moved(to_mesh.inverse())
    z = P.TT_BRACKET_CUT_Z + BRACKET_SECTION_ABOVE
    plane = Plane.XY.offset(z)
    sx = stiffness.section_properties(solid, plane, Vector(1, 0, 0))
    sy = stiffness.section_properties(solid, plane, Vector(0, 1, 0))
    to_arm = (part.print_location * to_mesh).inverse()        # the print frame in the arm frame
    up = ((to_arm * Location((0.0, 0.0, 1.0))).position - to_arm.position).normalized()
    angle = math.degrees(math.acos(min(1.0, abs(up.dot(plane.z_dir)))))
    limit = P.ARM_LAYER_MPA if angle <= LAYER_LIMIT_DEG else P.ASA_STRENGTH_ALONG_MPA
    return BracketSection(z, sx.i, sx.c, sy.i, sy.c, _skin_area(solid, plane), angle, limit)


class Loads(NamedTuple):
    """The unit's loads at SHOCK_FACTOR times the worst pick (spec 5.10): N, N*m, MPa."""
    moment_nm: float                  # SHOCK_FACTOR x arm.pan_tipping_moment(): it may point any way as the arm pans
    axial_n: float                    # SHOCK_FACTOR x arm.turning_weight_n(): down through the bearings
    radial_n: float                   # on each bearing: the moment over their centres' spacing (7 + TT_BEARING_GAP)
    seat_mpa: float                   # a seat's bearing stress: radial_n over the race's 52 x 7
    ledge_mpa: float                  # the upper ledge's: axial_n over upper_ledge_area()
    hub_bolt_n: float                 # the worst hub bolt's tension (bolt_tension on hub_bolts)
    flange_bolt_n: float              # the worst flange bolt's (bolt_tension on flange_bolts)
    bracket_mpa: float | None         # the new bracket's section: the worse bending of its two axes plus the axial load
                                      # over its skin (bracket_section); None without the official STEPs
    bracket_limit_mpa: float | None   # its limit by its print pose; None without the official STEPs


def loads() -> Loads:
    """The unit's loads (spec 5.10), the moment M = SHOCK_FACTOR x arm.pan_tipping_moment() and the axial load
    SHOCK_FACTOR x arm.turning_weight_n(): each bearing's radial load M / (BEARING_6808[2] + TT_BEARING_GAP), its
    seat's stress that over 52 x 7, the upper ledge's the axial load over its annulus (R8), the hub's and the flange's
    bolts' worst tension (bolt_tension: the weight presses both joints shut, so it's left out, which errs safe), and
    the new bracket's section, M c / I about the worse axis plus the axial load over its area (bracket_section; None
    without the official STEPs)."""
    from cad import arm
    m = P.SHOCK_FACTOR * arm.pan_tipping_moment()
    nmm, axial = m * arm.MM, P.SHOCK_FACTOR * arm.turning_weight_n()
    _, od, w = P.BEARING_6808
    radial = nmm / (w + P.TT_BEARING_GAP)
    bracket = limit = None
    if not arm.official_steps_missing():
        s = bracket_section()
        bracket, limit = max(nmm * s.cx / s.ix, nmm * s.cy / s.iy) + axial / s.area, s.limit_mpa
    return Loads(m, axial, radial, radial / (od * w), axial / upper_ledge_area(), bolt_tension(hub_bolts(), nmm),
                 bolt_tension(flange_bolts(), nmm), bracket, limit)


# --- the nose (spec 5.3; Review Focus 2; R22): the hanging servo, its plugs and its leads against the body ---

NOSE_TOL = 1e-6           # mm: a nose gap this close under its limit meets it (TT_SERVO_TOP_Z puts the leads' bends
                          # exactly TT_NOSE_CLEAR over the bottom plate: R22); not a part dimension
WINDOW_PLATE = "body_top"  # the body solid whose window the servo's housing passes (cad.body.body_parts' label)
_CUT_PAD = 1.0            # mm: the box that cuts the housing under the plate stands this far past it (not a dimension)


class NoseGap(NamedTuple):
    mm: float          # how near the piece comes to the body solid, mm, up to CLEARANCE_CAP (inf past it)
    piece: str         # the servo's housing, its part under the plate, a plug or a lead
    body: str          # the body solid (cad.checks' body items, the keep-outs left out)
    limit: float       # what it's held to
    limit_name: str    # its name: "SERVO_CLEAR" or "TT_NOSE_CLEAR"


def window_foot_z() -> float:
    """Torso z of the window walls' foot: the pad's underside round the window (ARM_PAD_T under the top face)."""
    return P.BODY_TOP_Z - P.ARM_PAD_T


@functools.cache
def _nose_pieces() -> tuple[tuple[str, Shape], ...]:
    """(name, solid in the torso frame): the servo's housing (its vendor solid at servo_location()); the housing from
    TT_NOSE_CLEAR under the window walls' foot down (its part under the plate, held to TT_NOSE_CLEAR from the plate
    too: higher up, beside the window's bottom edge, it is the window's SERVO_CLEAR fit); both plugs
    (cad.leg._plug_boxes); and both leads, each from its plug's rear face round its bend (BUS_LEAD_BEND_R) and up the
    carrier's slot (lead_route; both leads ride one ribbon envelope there, BUS_LEAD)."""
    from cad import arm, leg
    loc = servo_location()
    servo = vendor_parts.load("sts3215").solid.moved(loc)
    bb, foot = servo.bounding_box(), window_foot_z() - P.TT_NOSE_CLEAR
    cut = Box(bb.size.X + 2 * _CUT_PAD, bb.size.Y + 2 * _CUT_PAD, foot - bb.min.Z + _CUT_PAD,
              align=(Align.CENTER, Align.CENTER, Align.MAX)).moved(Location((bb.center().X, bb.center().Y, foot)))
    out = [("the servo's housing", servo), ("the servo's housing under the plate", Part((servo & cut).wrapped))]
    out += [(f"the servo's plug (port {i})", b) for i, b in enumerate(leg._plug_boxes(loc, P.STS3215_GEOM))]
    w, t = P.BUS_LEAD
    for port in arm.LEAD_PORTS:
        x, y, z_rear, _ = arm._plug_exit(port)
        rear = (loc * Location((x, y, z_rear))).position
        out.append((f"the servo's lead (port {port})", leg._ribbon([(rear, (t / 2, w / 2, 0.0))] + lead_route(port))))
    return tuple(out)


@functools.cache
def _nose_items():
    from cad import checks
    return tuple(checks._Item(name, checks._prep(s), Location(), "arm", "base", False) for name, s in _nose_pieces())


def nose_gaps() -> list[NoseGap]:
    """R22: each nose piece (`_nose_pieces`) against each body solid but the keep-outs (cad.checks' body items), with
    what it's held to:
    - the servo's housing against body_top (WINDOW_PLATE), SERVO_CLEAR: it passes the window with that all round by
      design (spec 5.3), its output end 0.8 from the window's front edge; and its part under the plate against body_top,
      TT_NOSE_CLEAR;
    - everything else, TT_NOSE_CLEAR (spec 5.3: "below the carrier the servo hangs bare ... clears every body solid by
      at least 1 mm"): the housing against every other body solid, both plugs and both leads against every body
      solid."""
    from cad import checks
    housing, under, *rest = _nose_items()
    nose = (P.TT_NOSE_CLEAR, "TT_NOSE_CLEAR")
    out = []
    for b in checks._body_items():
        if b.keep_out:
            continue
        held = ([(housing, (P.SERVO_CLEAR, "SERVO_CLEAR")), (under, nose)] if b.name == WINDOW_PLATE else
                [(housing, nose)])
        for a, (limit, name) in held + [(a, nose) for a in rest]:
            out.append(NoseGap(checks._distance(a, b, P.CLEARANCE_CAP), a.name, b.name, limit, name))
    return out


def nose_lowest() -> tuple[float, str]:
    """The nose pieces' lowest point, torso z, and whose."""
    return min((s.bounding_box().min.Z, name) for name, s in _nose_pieces())


def nose_problems(gaps: Sequence[NoseGap] | None = None) -> list[str]:
    """Review Focus 2: one line for each nose gap (nose_gaps(), or those given) under its limit (to NOSE_TOL), and for a
    nose piece below BODY_FLOOR."""
    gaps = nose_gaps() if gaps is None else gaps
    out = [f"{g.piece} {g.mm:.3f} mm from {g.body} ({g.limit_name} {g.limit:g})" for g in gaps
           if g.mm < g.limit - NOSE_TOL]
    z, what = nose_lowest()
    if z < P.BODY_FLOOR - NOSE_TOL:
        out.append(f"{what} reaches z {z:.2f}, under BODY_FLOOR {P.BODY_FLOOR:g}")
    return out


# --- the flange bolts' reach with the arm on (spec 5.3; Review Focus 4) ---

KEY_D = P.M3_HEAD_D + 2.0   # mm: a flange bolt's hex key's way, its head's diameter and 1 a side (the plan's, as
                            # TT_FLANGE_BOLTS' comment has it; a tool's room, not a part dimension)
REACH_REST_DEG = (0.0,) * (len(P.ARM_STOW_DEG) - 1)
                            # R23: the arm's other joints (after the pan, as ARM_STOW_DEG lists them) at zero for
                            # the reach. Spec 5.3 asks only that each bolt "can be reached from above with the arm
                            # on, at some pan angle in range"; the stow folds the arm over the pad, so before a swap
                            # the arm is set to zero, by command or by hand (cad/README.md's swap steps)


class BoltReach(NamedTuple):
    bolt: tuple[float, float]     # the flange bolt, torso xy
    pan_deg: float | None         # the pan angle nearest straight ahead whose arm leaves its key's way clear, or None
    blockers: tuple[str, ...]     # the arm's solids in its way at pan 0 (empty: it clears there)


def key_way(x: float, y: float, top_z: float | None = None) -> Part:
    """The hex key's way down to the flange bolt at torso (x, y): a vertical cylinder KEY_D across from its head's top,
    flush with the housing's flange's top (TT_HOUSING_FLANGE_T over the pad), up to top_z (default ARM_KEEPOUT's
    top)."""
    z0 = P.BODY_TOP_Z + P.TT_HOUSING_FLANGE_T
    z1 = P.BODY_TOP_Z + P.ARM_KEEPOUT[2] if top_z is None else top_z
    return Part(Cylinder(KEY_D / 2, z1 - z0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(
        Location((x, y, z0))).wrapped)


@functools.cache
def _key_items(top_z: float | None) -> tuple:
    from cad import checks
    return tuple(checks._Item(f"the key's way to ({x:g}, {y:g})", checks._prep(key_way(x, y, top_z)), Location(),
                              "torso", "torso", False) for x, y in flange_bolts())


def bolt_reach(rest_deg: Sequence[float] | None = None, top_z: float | None = None) -> list[BoltReach]:
    """Review Focus 4: for each flange bolt, the pan angle (every arm.PAN_STEP_DEG over +-ARM_PAN_RANGE_DEG, nearest
    straight ahead first) at which no solid of the arm (arm.link_solids: every link that turns, the camera's too)
    touches its key's way (`key_way`, up to top_z), the other joints at rest_deg (default REACH_REST_DEG, zero: R23),
    and what stands in it at pan 0. Needs the arm's STEPs and the camera's STLs (FileNotFoundError naming them)."""
    from cad import arm, checks
    arm._need_steps()
    rest = list(REACH_REST_DEG if rest_deg is None else rest_deg)
    degs = sorted(arm._degs(P.ARM_PAN_RANGE_DEG), key=lambda a: (abs(a), a))

    def arm_at(deg: float):
        return arm._arm_items([math.radians(v) for v in [deg] + rest])

    def touching(key, deg: float) -> list[str]:
        return [a.name for a in arm_at(deg) if checks._distance(a, key, checks._TOUCH) <= checks._TOUCH]

    out = []
    for (x, y), key in zip(flange_bolts(), _key_items(top_z)):
        found = next((d for d in degs if all(checks._distance(a, key, checks._TOUCH) > checks._TOUCH
                                             for a in arm_at(d))), None)
        out.append(BoltReach((x, y), found, tuple(touching(key, 0.0))))
    return out


def bolt_reach_problems(reach: Sequence[BoltReach] | None = None) -> list[str]:
    """Review Focus 4: one line for each flange bolt no pan angle in range reaches (bolt_reach(), or those given)."""
    reach = bolt_reach() if reach is None else reach
    return [f"flange bolt ({r.bolt[0]:g}, {r.bolt[1]:g}): no pan angle in +-{P.ARM_PAN_RANGE_DEG:g} clears its "
            f"key's way (at pan 0: {', '.join(r.blockers)})" for r in reach if r.pan_deg is None]


# --- the shoulder link's inertial (spec 5.11): its parts, the new bracket and the STS3250 down to the inner rings ---

STOCK_HOLDER = "motor_holder_so101_base_v1"   # the shoulder link's stock motor holder's mesh (its STEP: so101)
LIFT_SERVO_MESH = "sts3215_03a_v1"            # the shoulder link's servo mesh, where the shoulder-lift STS3250 sits
_DENSITY_OF = {"arm_pan_disc_upper": "arm_pan_disc"}   # a TURNING_PARTS name -> its cad.parts part (its density)


class Fastener(NamedTuple):
    what: str                        # which screw or nut
    length: int                      # mm, a screw's (0: a nut)
    grams: float
    at: tuple[float, float, float]   # its middle, arm frame, mm


def shoulder_fasteners() -> list[Fastener]:
    """The shoulder link's fasteners, each once, as its parts book them (spec 5.11; cad.pan_coupling's assembly), with
    their middles in the arm frame:
    - the hub's: its three bolts (hub_bolts) up from the web's underside into the bracket's flange, and the two A' nuts
      in the web's slots (cad.parts.arm_pan_hub.a_slots);
    - the bracket's: the bolts' nuts in its flange's pockets (cad.parts.arm_shoulder_bracket.nut_pockets);
    - the spacer's: the two A' screws up from the upper disc's underside (its flush A' bosses) into the web's nuts, the
      two B/B' bolts down from its top through the spacer and the lower disc, a B' nut on each on the lower disc's flat
      top and a B nut under its flush B boss.
    A screw weighs its length at M3_SCREW_G_PER_MM, at the middle of its length from its head's seat; a nut
    M3_NUT_MASS_G, at the middle of its M3_NUT_H where it bears (a slot's or pocket's floor, the face toward the
    screw's head). The servo half's (the horn adapter's A screws and the keeper's A nuts) are the torso's."""
    from cad.parts import arm_pan_hub, arm_pan_spacer, arm_shoulder_bracket
    pz = P.BODY_TOP_Z + P.ARM_BASE_PAN_Z
    t = P.TT_DISCS[2]
    z_lo, z_up = (z - pz for z in P.TT_DISC_Z)
    z_web = P.TT_HUB_TOP_Z - P.TT_CLAMP_T - pz

    def screw(what: str, length: int, x: float, y: float, seat: float, down: bool) -> Fastener:
        middle = seat - length / 2 if down else seat + length / 2
        return Fastener(what, length, length * P.M3_SCREW_G_PER_MM, (x, y, middle))

    def nut(what: str, x: float, y: float, z: float) -> Fastener:
        return Fastener(what, 0, P.M3_NUT_MASS_G, (x, y, z))

    def floor_nut(what: str, loc: Location, depth: float) -> Fastener:
        p = (loc * Location((0.0, 0.0, depth - P.M3_NUT_H / 2))).position
        return nut(what, p.X, p.Y, p.Z)

    out = [screw("hub bolt", arm_pan_hub.bolt_screw(), x, y, z_web, False) for x, y in hub_bolts()]
    out += [floor_nut("hub bolt's nut", loc, P.M3_NUT_DEPTH) for loc in arm_shoulder_bracket.nut_pockets()]
    out += [floor_nut("A' nut", slot, slot.depth) for slot in arm_pan_hub.a_slots()]
    out += [screw("A' screw", arm_pan_spacer.a_screw(), x, y, z_up - t / 2, False) for x, y in arm_pan_spacer.a_axes()]
    for x, y in arm_pan_spacer.b_axes():
        out += [screw("B/B' bolt", arm_pan_spacer.bolt_screw(), x, y, z_up + t / 2, True),
                nut("B' nut", x, y, z_lo + t / 2 + P.M3_NUT_H / 2), nut("B nut", x, y, z_lo - t / 2 - P.M3_NUT_H / 2)]
    return out


def stock_holder():
    """The shoulder's stock motor holder (STOCK_HOLDER's STEP solid, its mesh frame) as a printed part in ARM_MATERIAL at the
    "link" class (cad.part.BuiltPart), for cad.part.effective_density: printed as its STEP stands, its lowest point on
    the bed. Its walls are thin enough that its skin is its whole volume in any pose, so the pose doesn't change its
    density. Needs the official STEPs (FileNotFoundError naming them)."""
    from cad import arm
    from cad.part import BuiltPart
    arm._need_official_steps()
    solid = arm.step_solid(STOCK_HOLDER)
    bb = solid.bounding_box()
    return BuiltPart(name=STOCK_HOLDER, solid=solid, material=P.ARM_MATERIAL, print_class="link",
                     print_location=Location((-bb.min.X, -bb.min.Y, -bb.min.Z)), datums={}, screws=[], nuts=0,
                     nut_pockets=[])


def shoulder_inertial():
    """The shoulder link's inertial from its parts (spec 5.11; P.SHOULDER_INERTIAL), SI in its frame, as
    cad.twin_jaw.link_inertials builds one (cad.mass_report.combine):
    - the new bracket (cad.parts.arm_shoulder_bracket) at its effective density, at its mesh pose;
    - the stock holder (stock_holder) at its effective density, at its mesh pose;
    - the STS3250: VENDOR[ARM_LIFT_SERVO].mass_g spread through LIFT_SERVO_MESH's STEP solid, at its mesh pose;
    - each TURNING_PARTS part at its density (cad.mass_report._density: the upper disc arm_pan_disc's), at its mesh
      pose (the arm frame's);
    - both bearings' inner rings (bearing_rings, at bearing_locations), at the 6808's mass over its two rings'
      volume (mass_report._density("6808"));
    - the fasteners its parts book (shoulder_fasteners), point masses at their middles.
    The servo half of the coupling, the pan servo, the housing, the carrier and the outer rings are the torso's
    (cad.assembly.arm_base_parts). Needs the official STEPs (FileNotFoundError naming them)."""
    from cad import arm, so101
    from cad.mass_report import _density, combine, solid_inertial
    from cad.part import effective_density
    from cad.parts import arm_shoulder_bracket
    from hexapod.cad_props import Inertial
    arm._need_official_steps()
    link = next(l for l in so101.links() if l.name == arm.SHOULDER)
    pose = {m.name: arm.frame(m.pos, m.quat) for m in link.meshes}
    in_torso = arm.link_locations([0.0] * len(so101.joint_names()))[arm.SHOULDER]
    arm_in_link = in_torso.inverse() * arm.pan_output()
    bracket, holder = arm_shoulder_bracket.build(), stock_holder()
    servo = arm.step_solid(LIFT_SERVO_MESH).moved(pose[LIFT_SERVO_MESH])
    items = [solid_inertial(bracket.solid.moved(pose[so101.SHOULDER_BRACKET]), effective_density(bracket)),
             solid_inertial(holder.solid.moved(pose[STOCK_HOLDER]), effective_density(holder)),
             solid_inertial(servo, P.VENDOR[P.ARM_LIFT_SERVO].mass_g * 1e-3 / (servo.volume * 1e-9))]
    items += [solid_inertial(part_solid(name).moved(pose[name]), _density(_DENSITY_OF.get(name, name)))
              for name in TURNING_PARTS]
    inner, _ = bearing_rings()
    items += [solid_inertial(inner.moved(in_torso.inverse() * loc), _density("6808")) for loc in bearing_locations()]
    for f in shoulder_fasteners():
        p = (arm_in_link * Location(f.at)).position
        items.append(Inertial(f.grams * 1e-3, (p.X * 1e-3, p.Y * 1e-3, p.Z * 1e-3), (0.0,) * 6))
    return combine(items)


def bracket_box() -> tuple:
    """The new bracket's collision box (P.ARM_COLLISION["shoulder"][2]), its form, mm in the shoulder link's frame:
    as ARM_COLLISION's comment fits the official meshes, the bracket's bounding box at its mesh pose, square to the
    link (cad.mesh_geom._box over its tessellation's vertices, mesh_geom._mesh_of): the centre to the nearest 0.1, the
    half sizes up to the 0.1 that still covers. Needs the official STEPs (FileNotFoundError naming them)."""
    import numpy as np

    from cad import arm, so101
    from cad.mesh_geom import _box, _mesh_of
    link = next(l for l in so101.links() if l.name == arm.SHOULDER)
    m = next(m for m in link.meshes if m.name == so101.SHOULDER_BRACKET and m.collision)
    return _box(_mesh_of(arm.mesh_solid(m.name), arm.frame(m.pos, m.quat)).reshape(-1, 3), np.eye(3))


def inertial_text(i) -> str:
    """An inertial as P.SHOULDER_INERTIAL's literal (mass kg, CoM m (3), fullinertia kg m^2 (6)), 9 significant
    digits."""
    def g(v: float) -> str:
        return f"{v:.9g}"
    return (f"({g(i.mass)},\n ({', '.join(g(v) for v in i.com)}),\n ({', '.join(g(v) for v in i.inertia)}))")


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
    their STLs (write_assets), naming each. With --inertial, print the shoulder link's inertial from its parts
    (shoulder_inertial) as P.SHOULDER_INERTIAL's literal instead. Without the STEPs, say what's missing and how to
    fetch it (arm.official_steps_missing) and return 1."""
    import argparse

    from cad import arm, so101
    parser = argparse.ArgumentParser(prog="python -m cad.turntable", description=main.__doc__)
    parser.add_argument("--inertial", action="store_true", help="print SHOULDER_INERTIAL's measured literal")
    args = parser.parse_args(argv)
    if not so101.official_steps_present():
        print(arm.official_steps_missing())
        return 1
    if args.inertial:
        print("SHOULDER_INERTIAL =", inertial_text(shoulder_inertial()))
        return 0
    for path in write_assets():
        print(path)
    return 0


if __name__ == "__main__":
    sys.exit(main())
