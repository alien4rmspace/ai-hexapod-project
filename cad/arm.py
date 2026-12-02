"""The SO-101 arm in the CAD (spec D2, D4, D5, D6, D8): where it stands on the arm pad, its links' STEP solids, the
shoulder sweep, the stowed pose and its search, the pick poses against the robot, the lidar's shadow and the arm's mass.

Frames. The official model's `base` frame is level with +x the arm's direction at pan 0, so `mount_location` places
it in the torso frame by a translation only: the `shoulder` frame (the pan output, on the pan STS3215's horn face, its
z axis down along the pan axis) lands at (ARM_PAD_X, 0, BODY_TOP_Z + ARM_BASE_PAN_Z), `pan_output`. The placement and
the links' frames (`link_locations`) are the sim's: hexapod.arm's forward kinematics, in metres; every Location here
is in mm. A link's STEP solids sit in its frame by the official mesh poses (each STEP shares its mesh's frame:
test_step_alignment_matches_meshes measures it), so nothing is placed by hand.

The stock base (Base_SO101, Base_motor_holder_SO101) is replaced by the hexapod's own: `arm_base` on the pad and
`arm_base_collar` round the pan servo's output end (cad.parts), with the pan STS3215 where the official model puts it
on the base body (`pan_servo_location`). cad.assembly.torso() carries the three. `link_solids` gives the links that
turn (shoulder to the jaw); `stock_base` places the stock base's parts for the checks that measure against them.

The shoulder sweep (D2, hard: the row "arm shoulder sweep clears (D2)", `shoulder_sweep_report`): the shoulder link's
solids (the STEPs of the bracket, the shoulder-lift STS3215 and its holder), turned about the pan axis every
PAN_STEP_DEG over +-ARM_PAN_RANGE_DEG, against both base parts, the pan servo's bus lead on its route into arm_base
(`pan_lead`, from either plug), every solid of the body (body_top, the deck, the Jetson ...: cad.checks' body
obstacles less their keep-outs) and every coxa link (its bracket and STS3250) of the six legs at each angle of the
coxa sweep (they only yaw: any stance, the walk's), by ARM_SWEEP_CLEAR or more (to MM_TOL, the STEPs' float noise).
And against the pan servo's housing (its STEP less the horns that turn with the shoulder, ARM_PAN_TURN_R round the
axis above ARM_PAN_HORN_UNDER and below ARM_PAN_IDLER_TOP): no contact. The stock bracket rides 0.3 to 1.2 mm off that
housing by its own design, which this build doesn't change, so that pair can't be held to ARM_SWEEP_CLEAR; the
servo's connector pins under it are what stop the bracket's lower arm past the pan range (`pan_range_that_clears`).
`lowest_pan_z` measures ARM_BASE_PAN_Z the same way. It uses cad.checks' sweep kernel (imported where used:
cad.checks imports cad.assembly, which imports this module).

The pan servo's two plugs (BUS_PLUG, an unmeasured estimate) sit where the stock arm puts them, on the connector
under the servo, and the lead's bend off its plug (BUS_LEAD_BEND_R) hangs on the plug: neither is the base's to move,
so `plug_sweep` reports them (the row "arm pan servo plugs vs shoulder (BUS_PLUG estimate)", not hard). With the
plugs fitted over the pins, ARM_PAN_RANGE_DEG (the pins' contact) is an upper bound.

The whole arm (cad.checks' arm_stow_checks and arm_pick_checks). Its links' STEP solids are sweep items named
"<link> <mesh>"; the arm's own pairs are the links that don't share a joint, as in the sim, and the shoulder isn't
held to the base (the shoulder sweep is). Joint angles are in degrees but where a function says rad (the IK's).
- The stow (D5, ARM_STOW_DEG): `stow_report` (the robot's solids and keep-outs, the base, the legs over the walk gait
  at every coxa angle, itself; ARM_STOW_CLEAR), `stow_box_problems` (above the top plate, behind the front feet,
  within ARM_STOW_HALF_Y), `stow_torque` (ARM_STOW_TORQUE_FRAC of the sustained torque). `stow_search` measures
  ARM_STOW_DEG: a grid (STOW_STEP_DEG on the lift, elbow and wrist flex, STOW_ROLLS_DEG, the pan ahead, the gripper
  closed) screened on the ARM_COLLISION boxes (`stow_screen`), then the exact rules on the solids in order of the
  smallest lidar shadow (within STOW_SHADOW_TOL_DEG) and the lowest CoM.
- The lidar's shadow (D4): `lidar_shadow_deg`, the azimuth span the solids cut within LIDAR_SHADOW_SLAB of
  LIDAR_SCAN_Z seen from LIDAR_XY, from their tessellations (`shadow_intervals`, each solid's span).
- The pick (D6): `pick_poses` (solve_ik at each pick target), `pick_clearance_report` (the robot at the walk stance,
  itself and, but for the jaws, the ground; ARM_SWEEP_CLEAR), the item's torques (`item_torques`, `held_torque`,
  `heaviest_item` at the zone's far corners, at the tool point or the held item's centre, `held_item_point`) and the
  CoM's margin in the six feet's polygon (`pick_com_margin`).
- The mass (D8): `arm_inertial`, the base from its geometry (cad.mass_report) and the links from the official model.
"""
from __future__ import annotations

import copy
import functools
import itertools
import math
from typing import TYPE_CHECKING, NamedTuple, Sequence

import numpy as np
from build123d import Align, Box, Compound, Cylinder, GeomType, Location, Part, Plane, Shape, Vector

from cad import params as P
from cad import so101, vendor_parts
from hexapod import arm as shared

if TYPE_CHECKING:
    from cad.checks import Collision, Gap, SweepReport

MM = 1000.0                  # mm per metre: the official model is in metres (not a part dimension)
PAN_STEP_DEG = 1.0           # the shoulder sweep's step over the pan range (spec D2)
PAN_SERVO = "sts3215_03a_v1"  # the pan STS3215's mesh on the official base body
SHOULDER = "shoulder"        # the link that turns on the pan joint
BASE_LABELS = ("arm_base", "arm_base_collar", "arm_pan_servo")   # the arm base's solids in cad.assembly.torso()
FETCH = "run python -m cad.vendor_fetch so101"
MM_TOL = 1e-6                # mm: a clearance this close under ARM_SWEEP_CLEAR meets it (the STEPs' float noise)
LEAD_PORTS = (0, 1)          # the pan servo's connector ports (cad.leg._plug_boxes' order): the base's lead uses either


# --- frames ---

def _axes(quat: Sequence[float]) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    """A MuJoCo quaternion (w, x, y, z) as the rotated x and z axes."""
    n = math.sqrt(sum(c * c for c in quat))
    w, x, y, z = (c / n for c in quat)
    x_dir = (1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y))
    z_dir = (2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y))
    return x_dir, z_dir


def frame(pos: Sequence[float], quat: Sequence[float]) -> Location:
    """An official pose (position in metres, MuJoCo quaternion) as a Location in mm."""
    x_dir, z_dir = _axes(quat)
    return Location(Plane(origin=tuple(c * MM for c in pos), x_dir=x_dir, z_dir=z_dir))


def _location(t: np.ndarray) -> Location:
    """A 4x4 transform in metres (hexapod.arm's) as a Location in mm."""
    return Location(Plane(origin=tuple(t[:3, 3] * MM), x_dir=tuple(t[:3, 0]), z_dir=tuple(t[:3, 2])))


@functools.cache
def _links() -> dict[str, so101.Link]:
    return {link.name: link for link in so101.links()}


def _pan_z(pan_z: float | None) -> float:
    return P.ARM_BASE_PAN_Z if pan_z is None else float(pan_z)


def pan_output(pan_z: float | None = None) -> Location:
    """The pan output (the official shoulder frame's origin, on the pan axis) in the torso frame, with the torso's
    axes: the arm frame of the ARM_* parameters' comments, at (ARM_PAD_X, 0, BODY_TOP_Z + pan_z)."""
    return Location((P.ARM_PAD_X, 0.0, P.BODY_TOP_Z + _pan_z(pan_z)))


def mount_location(pan_z: float | None = None) -> Location:
    """The official `base` frame in the torso frame (mm), a translation only: it puts the `shoulder` frame (the pan
    output) at (ARM_PAD_X, 0, BODY_TOP_Z + pan_z), pan_z defaulting to ARM_BASE_PAN_Z (hexapod.arm.mount_transform)."""
    return _location(shared.mount_transform(pan_z_mm=pan_z))


def link_locations(q_rad: Sequence[float], pan_z: float | None = None) -> dict[str, Location]:
    """Each SO-101 link's frame in the torso frame (mm) at the joint angles q_rad (radians, so101.joint_names()
    order), the base at mount_location(pan_z): the shared FK, hexapod.arm.link_transforms."""
    return {name: _location(t) for name, t in shared.link_transforms(q_rad, pan_z_mm=pan_z).items()}


def pan_servo_location(pan_z: float | None = None) -> Location:
    """The pan STS3215's part frame (the VENDOR "sts3215" servo frame: origin on the output axis at the housing top,
    +z out of the shaft, +x to the far end) in the torso frame: the official model's sts3215_03a_v1 geom on the base
    body, less the STEP's own alignment into that frame (VENDOR align). Its horn face meets the shoulder frame."""
    mesh = next(m for m in _links()["base"].meshes if m.name == PAN_SERVO)
    return mount_location(pan_z) * frame(mesh.pos, mesh.quat) * Location(*P.VENDOR["sts3215"].align).inverse()


# --- the pan servo's bus lead ---

def _servo_pt(pan_z: float, x: float, y: float, z: float) -> Vector:
    """A point given in the pan servo's frame, in the torso frame."""
    return (pan_servo_location(pan_z) * Location((x, y, z))).position


def _plug_exit(port: int) -> tuple[float, float, float, float]:
    """Plug `port`'s lead in the servo frame (cad.leg._port_run's): the connector's x, the plug's middle y, its rear
    face's z (BUS_PLUG proud of the pocket mouth) and the bend's height (BUS_LEAD_BEND_R under it)."""
    x, _, z = P.STS3215_GEOM.cable_exit
    z_rear = z - P.BUS_PLUG[2]
    return x, P.BUS_PLUG[1] / 2 * (1.0 if port == 0 else -1.0), z_rear, z_rear - P.BUS_LEAD_BEND_R


def pan_lead_route(port: int, pan_z: float | None = None,
                   from_corner: bool = False) -> list[tuple[Vector, tuple[float, float, float]]]:
    """The pan servo's bus lead from plug `port` into arm_base (torso frame; (point, half-sizes x, y, z) for
    cad.leg._ribbon, the lead flat, BUS_LEAD): where its bend off the plug ends, BUS_LEAD_BEND_R behind the connector
    at the bend's height and turned toward the tower; to the bus slot's mouth at the tower's front face (servo x
    ARM_TOWER_FRONT), laid on the slot's floor (the flange's top face) on its middle; along the floor out of the base's
    rear face. The run between can sag anywhere from the bend's height to the flange: the ribbon's box takes it all in.
    from_corner starts the run at the bend's corner (cad.leg._port_run's, BUS_LEAD_BEND_R nearer the connector)
    instead: inside the lead's own bend, the sweep's tests show it would fail there."""
    pan_z = _pan_z(pan_z)
    w, t = P.BUS_LEAD
    x, y, _, z_run = _plug_exit(port)
    flat = (t / 2, w / 2, t / 2)
    start = _servo_pt(pan_z, x + (0.0 if from_corner else P.BUS_LEAD_BEND_R), y, z_run)
    mouth = _servo_pt(pan_z, P.ARM_TOWER_FRONT - t / 2, 0.0, 0.0)
    floor = P.BODY_TOP_Z + P.ARM_BASE_FLANGE_T + t / 2
    return [(start, flat), (Vector(mouth.X, mouth.Y, floor), flat), (Vector(P.ARM_BASE_REAR_X, 0.0, floor), flat)]


@functools.lru_cache(maxsize=16)
def _pan_lead(port: int, pan_z: float, from_corner: bool) -> Part:
    from cad import leg
    return leg._ribbon(pan_lead_route(port, pan_z, from_corner))


def pan_lead(port: int, pan_z: float | None = None, from_corner: bool = False) -> Part:
    """The lead's envelope on pan_lead_route (torso frame): held to ARM_SWEEP_CLEAR in the shoulder sweep."""
    return _pan_lead(port, _pan_z(pan_z), from_corner)


@functools.lru_cache(maxsize=16)
def _pan_lead_bend(port: int, pan_z: float) -> Part:
    from cad import leg
    w, t = P.BUS_LEAD
    x, y, z_rear, z_run = _plug_exit(port)
    return leg._ribbon([(_servo_pt(pan_z, x, y, z_rear), (t / 2, w / 2, 0.0)),
                        (_servo_pt(pan_z, x + P.BUS_LEAD_BEND_R, y, z_run), (t / 2, w / 2, t / 2))])


def pan_lead_bend(port: int, pan_z: float | None = None) -> Part:
    """The lead's bend off plug `port` (torso frame): the box round its turn from the plug's rear face to where
    pan_lead starts. It hangs on the plug where the stock arm puts it, so plug_sweep reports it with the plugs."""
    return _pan_lead_bend(port, _pan_z(pan_z))


# --- the STEP solids ---

def _step_path(mesh: str):
    return so101.STEP_DIR / so101.STEP_FOR_MESH[mesh]


@functools.cache
def step_solid(mesh: str) -> Shape:
    """A mesh's STEP as one solid in its own frame (mm), which is its mesh's frame (vendor_parts.step_solid)."""
    solid = vendor_parts.step_solid(_step_path(mesh))
    if solid is None:
        raise ValueError(f"{_step_path(mesh).name}: no solid with volume in the STEP")
    return solid


def _placed(link: so101.Link) -> list[tuple[str, Shape]]:
    """The link's meshes that have a STEP, each its STEP solid at the official mesh pose in the link's frame (one per
    mesh: the XML lists most twice, as visual and as collision geom)."""
    out, seen = [], set()
    for m in link.meshes:
        if m.name in so101.STEP_FOR_MESH and m.name not in seen:
            seen.add(m.name)
            out.append((m.name, step_solid(m.name).moved(frame(m.pos, m.quat))))
    return out


@functools.cache
def _link_solids() -> tuple[tuple[str, tuple[tuple[str, Shape], ...]], ...] | None:
    if not so101.steps_present():
        return None
    return tuple((link.name, tuple(_placed(link))) for link in so101.links() if link.parent is not None)


def link_solids() -> dict[str, list[tuple[str, Shape]]] | None:
    """Per SO-101 link that turns (the official names, shoulder to the moving jaw): its STEP solids in the link's frame
    (mm), labelled by mesh name. None when the STEPs aren't in cad/vendor (FETCH). The base link's stock parts are
    left out: the hexapod's arm base replaces them (`stock_base` places them)."""
    solids = _link_solids()
    return None if solids is None else {name: list(items) for name, items in solids}


def stock_base(pan_z: float | None = None) -> dict[str, Shape] | None:
    """The stock base link's STEP solids (Base_SO101, Base_motor_holder_SO101 and the pan STS3215, by mesh name) in
    the torso frame, where mount_location(pan_z) puts the base; None without the STEPs."""
    if not so101.steps_present():
        return None
    loc = mount_location(pan_z)
    return {name: s.moved(loc) for name, s in _placed(_links()["base"])}


# --- the pan STS3215 (its STEP: cad/vendor/STS3215_03a.step) ---

def _flat_faces(solid: Shape, normal_z: float) -> list[tuple[float, float, float, float, float]]:
    """The solid's planar faces facing straight along normal_z (+1 up, -1 down), as (z, area, x0, x1, r): x0..x1
    their x span and r their farthest from the z axis (sampled along their edges)."""
    out = []
    for f in solid.faces():
        if f.geom_type != GeomType.PLANE or abs(f.normal_at().Z - normal_z) > 1e-9:
            continue
        pts = [e.position_at(t / 16) for e in f.edges() for t in range(17)]
        out.append((pts[0].Z, f.area, min(p.X for p in pts), max(p.X for p in pts),
                    max(math.hypot(p.X, p.Y) for p in pts)))
    return out


def pan_horn_faces() -> tuple[float, float, float]:
    """Measured from the STS3215 STEP (servo frame): how far below the housing top the output horn's underside is
    and the rear idler horn's top (each the largest flat face that way round within ARM_PAN_TURN_R of the axis, above
    and below the housing's mid-height), and the larger of the two faces' radii (ARM_PAN_HORN_UNDER,
    ARM_PAN_IDLER_TOP, <= ARM_PAN_TURN_R)."""
    solid, mid = vendor_parts.load("sts3215").solid, -P.STS3215_GEOM.body[2] / 2
    turn = P.ARM_PAN_TURN_R
    under = max((f for f in _flat_faces(solid, -1.0) if f[0] > mid and f[4] <= turn), key=lambda f: f[1])
    idler = max((f for f in _flat_faces(solid, 1.0) if f[0] < mid and f[4] <= turn), key=lambda f: f[1])
    return -under[0], -idler[0], max(under[4], idler[4])


def pan_cover() -> tuple[float, float]:
    """Measured from the STS3215 STEP (servo frame): the bottom cover (the largest flat underside below the far end's
    case-hole mouths, wholly past ARM_PAN_TURN_R from the axis) as its far edge's servo x and its depth under the
    housing top (ARM_PAN_SEAT_X, ARM_PAN_COVER_DEPTH)."""
    mouth = min(h[2] for h in P.STS3215_GEOM.case_holes)
    cover = max((f for f in _flat_faces(vendor_parts.load("sts3215").solid, -1.0)
                 if f[0] < mouth - 1e-6 and f[2] > P.ARM_PAN_TURN_R), key=lambda f: f[1])
    return cover[3], -cover[0]


def pan_housing_extent() -> tuple[float, float]:
    """Measured from the STS3215 STEP (servo frame): its far end's servo x and its half-width (ARM_PAN_HOUSING)."""
    bb = vendor_parts.load("sts3215").solid.bounding_box()
    return bb.max.X, max(-bb.min.Y, bb.max.Y)


def servo_fit_overlaps(pan_z: float | None = None) -> list[tuple[str, float]]:
    """(part, mm^3) for each base part overlapping the pan STS3215 (its STEP, at pan_servo_location) by CLEAR_VOL or
    more: the servo seats on the tower and clears the collar and the tower's walls by SERVO_CLEAR."""
    from cad.parts import arm_base, arm_base_collar
    from cad.paths import hits
    servo = vendor_parts.load("sts3215").solid.moved(pan_servo_location(pan_z))
    out = []
    for mod in (arm_base, arm_base_collar):
        part = mod.make(_pan_z(pan_z))
        v = hits(part.solid, servo)
        if v >= P.CLEAR_VOL:
            out.append((part.name, round(v, 3)))
    return out


def base_fit_problems(pan_z: float | None = None) -> list[str]:
    """The base on the pad, the collar on the base (spec D2), what fails if anything: the flange's holes on the pad's
    (body_top.arm_holes, 1e-6 mm), its underside on the pad's top face, no overlap (CLEAR_VOL) with body_top or
    between the parts, the pan lead (pan_lead, either port) clear of the base on its route into the slot, both parts
    inside ARM_KEEPOUT and the collar inside the stock holder's envelope (ARM_COLLAR_ENVELOPE). Needs no STEP."""
    from cad.parts import arm_base, arm_base_collar, body_top
    from cad.paths import hits
    pan_z = _pan_z(pan_z)
    base, collar = arm_base.make(pan_z), arm_base_collar.make(pan_z)
    out = []
    if sorted(arm_base.pad_holes()) != sorted(body_top.arm_holes()):
        out.append(f"the flange's holes {arm_base.pad_holes()} aren't the pad's {body_top.arm_holes()}")
    if abs(base.solid.bounding_box().min.Z - P.BODY_TOP_Z) > 1e-6:
        out.append(f"the flange's underside at z {base.solid.bounding_box().min.Z:.3f}, not on the pad")
    for a, b, name in ((base, body_top.build(), "body_top"), (collar, base, "arm_base")):
        if (v := hits(a.solid, b.solid)) >= P.CLEAR_VOL:
            out.append(f"{a.name} into {name}: {v:.3f} mm^3")
    for port in LEAD_PORTS:
        if (v := hits(pan_lead(port, pan_z), base.solid)) >= P.CLEAR_VOL:
            out.append(f"the pan lead (port {port}) into arm_base: {v:.3f} mm^3")
    kx, ky, kz = P.ARM_KEEPOUT
    keep = ((P.ARM_PAD_X - kx / 2, P.ARM_PAD_X + kx / 2), (-ky / 2, ky / 2), (P.BODY_TOP_Z, P.BODY_TOP_Z + kz))
    o = pan_output(pan_z).position
    env = tuple((a + c, b + c) for (a, b), c in zip(P.ARM_COLLAR_ENVELOPE, (o.X, o.Y, o.Z)))
    for part, box, what in ((base, keep, "ARM_KEEPOUT"), (collar, keep, "ARM_KEEPOUT"),
                            (collar, env, "the stock holder's envelope")):
        bb = part.solid.bounding_box()
        lo, hi = (bb.min.X, bb.min.Y, bb.min.Z), (bb.max.X, bb.max.Y, bb.max.Z)
        if any(lo[k] < box[k][0] - 1e-6 or hi[k] > box[k][1] + 1e-6 for k in range(3)):
            out.append(f"{part.name} outside {what}")
    return out


@functools.cache
def _pan_housing() -> Shape:
    """The pan STS3215's STEP less the horns that turn with the shoulder, in the servo frame."""
    solid, h, turn = vendor_parts.load("sts3215").solid, P.STS3215_GEOM.body[2], P.ARM_PAN_TURN_R
    top = Cylinder(turn, h, align=(Align.CENTER, Align.CENTER, Align.MIN))
    low = Cylinder(turn, h, align=(Align.CENTER, Align.CENTER, Align.MAX))
    return (solid - top.moved(Location((0, 0, -P.ARM_PAN_HORN_UNDER)))
            - low.moved(Location((0, 0, -P.ARM_PAN_IDLER_TOP))))


# --- the shoulder sweep ---

class ShoulderSweep(NamedTuple):
    report: SweepReport       # closest: to everything but the pan servo; collisions: with anything (the pan servo's
    pan_servo: Gap            # housing by contact). pan_servo: the closest to that housing (up to ARM_SWEEP_CLEAR)
    degs: tuple[float, ...]   # the pan angles swept


def _degs(range_deg: float) -> tuple[float, ...]:
    """-range_deg..+range_deg in equal steps of at most PAN_STEP_DEG, both ends."""
    n = math.ceil(2 * range_deg / PAN_STEP_DEG - 1e-9)
    return tuple(-range_deg + k * 2 * range_deg / n for k in range(n + 1)) if n > 0 else (0.0,)


def _pose(deg: float) -> str:
    return f"pan {deg:+g} deg"


@functools.lru_cache(maxsize=8)
def _obstacles(pan_z: float):
    """(clearance items, the pan servo's housing item) in the torso frame: both base parts at pan_z, the pan lead
    from either port, the body's solids, every coxa link of the six legs at each coxa sweep angle; the housing at
    pan_servo_location(pan_z)."""
    from cad import body, checks, leg
    from cad.parts import arm_base, arm_base_collar
    from hexapod.config import LEG_NAMES
    items = [checks._Item(p.name, checks._prep(p.solid), Location(), "arm", "base", False)
             for p in (arm_base.make(pan_z), arm_base_collar.make(pan_z))]
    items += _lead_items(pan_z, False)
    items += [it for it in checks._body_items() if not it.keep_out]
    coxa = [(label, checks._prep(s)) for label, s in leg.link_solids()["coxa"]]
    for n in LEG_NAMES:
        hip = body.hip_location(n)
        for c in leg.coxa_sweep():
            loc = hip * leg.link_locations((c, 0.0, 0.0))["coxa"]       # a coxa link only yaws
            items += [checks._Item(f"{n}_{label} (coxa {c:+g})", prep, loc, n, "coxa", False) for label, prep in coxa]
    housing = checks._Item("arm_pan_servo housing", checks._prep(_pan_housing()), pan_servo_location(pan_z), "arm",
                           "base", False)
    return tuple(items), housing


@functools.cache
def _shoulder_preps():
    from cad import checks
    return tuple((name, checks._prep(s)) for name, s in link_solids()[SHOULDER])


def _shoulder_items(deg: float, pan_z: float):
    from cad import checks
    q = [math.radians(deg)] + [0.0] * (len(so101.joint_names()) - 1)
    loc = link_locations(q, pan_z)[SHOULDER]
    return [checks._Item(f"{SHOULDER} {name}", prep, loc, "arm", SHOULDER, False) for name, prep in _shoulder_preps()]


def _lead_items(pan_z: float, from_corner: bool):
    from cad import checks
    return [checks._Item(f"arm_pan_servo lead (port {port})", checks._prep(_pan_lead(port, pan_z, from_corner)),
                         Location(), "arm", "base", False) for port in LEAD_PORTS]


def steps_missing() -> str:
    """'' with every STEP the arm's checks need (so101.STEP_FOR_MESH) in cad/vendor, else what's missing and how to
    get it: the SO-101's from `FETCH`, the STS3215's (cad/vendor/STS3215_03a.step) per cad/vendor/MANIFEST.md."""
    missing = [rel for rel in so101.STEP_FOR_MESH.values() if not (so101.STEP_DIR / rel).is_file()]
    out = []
    if any(not rel.startswith("..") for rel in missing):
        out.append(f"the SO-101 STEPs aren't in cad/vendor/so101/step: {FETCH}")
    if any(rel.startswith("..") for rel in missing):
        out.append("cad/vendor/STS3215_03a.step is missing (cad/vendor/MANIFEST.md)")
    return "; ".join(out)


def _need_steps() -> None:
    if (text := steps_missing()):
        raise FileNotFoundError(text)


@functools.lru_cache(maxsize=16)
def _sweep(pan_z: float, degs: tuple[float, ...], cap: float) -> ShoulderSweep:
    from cad import checks
    _need_steps()
    items, housing = _obstacles(pan_z)
    clear, servo_pairs = checks._Sweep(cap), []
    for deg in degs:
        moving = _shoulder_items(deg, pan_z)
        clear.add(_pose(deg), [(a, b) for a in moving for b in items])
        servo_pairs += [(_pose(deg), a) for a in moving]
    report = clear.run()
    best, collisions = checks.Gap(P.ARM_SWEEP_CLEAR, "", "", ""), list(report.collisions)
    for pose, a in servo_pairs:                    # contact only: a running minimum, every pair measured down to it
        d = checks._distance(a, housing, best.mm)
        if d < best.mm:
            best = checks.Gap(d, a.name, housing.name, pose)
        if d <= checks._TOUCH:
            collisions.append(checks.Collision(a.name, housing.name, round(checks._volume(a, housing), 3), pose))
    return ShoulderSweep(checks.SweepReport(report.closest, collisions), best, degs)


def shoulder_sweep(pan_z: float | None = None, range_deg: float | None = None) -> ShoulderSweep:
    """The shoulder sweep (see the module docstring) at the pan height pan_z (default ARM_BASE_PAN_Z) over
    +-range_deg (default ARM_PAN_RANGE_DEG) every PAN_STEP_DEG, both ends. Needs the STEPs (FETCH)."""
    r = P.ARM_PAN_RANGE_DEG if range_deg is None else float(range_deg)
    return _sweep(_pan_z(pan_z), _degs(r), P.CLEARANCE_CAP)


def shoulder_sweep_report(pan_z: float | None = None, range_deg: float | None = None) -> SweepReport:
    """shoulder_sweep's report: the closest the shoulder link comes to anything but the pan servo (it clears at
    ARM_SWEEP_CLEAR or more, to MM_TOL), and every collision, contact with the pan servo's housing among them."""
    return shoulder_sweep(pan_z, range_deg).report


def pan_angle_report(deg: float, pan_z: float | None = None) -> SweepReport:
    """The shoulder sweep's report at this one pan angle, measured only up to ARM_SWEEP_CLEAR (its closest is that
    cap when nothing comes nearer)."""
    return _sweep(_pan_z(pan_z), (float(deg),), P.ARM_SWEEP_CLEAR).report


def pan_angle_clears(deg: float, pan_z: float | None = None) -> bool:
    """Whether the shoulder link at this one pan angle clears (shoulder_sweep's rule)."""
    return sweep_clears(pan_angle_report(deg, pan_z))


def official_pan_range_deg() -> float:
    """The official model's shoulder_pan range, +- this (deg)."""
    return math.degrees(_links()[SHOULDER].range_rad[1])


def pan_range_that_clears(pan_z: float | None = None) -> int:
    """Measures ARM_PAN_RANGE_DEG: the largest whole-degree range +-r, at most the official one, whose every degree
    clears (-1 when the arm's straight-ahead pose doesn't)."""
    official = official_pan_range_deg()
    r = -1
    while r + 1 <= official + 1e-9 and all(pan_angle_clears(s * (r + 1), pan_z) for s in (1, -1)):
        r += 1
    return r


def lowest_pan_z(lo: float = 50.0, hi: float = 60.0, step: float = 0.1) -> float:
    """Measures ARM_BASE_PAN_Z: the lowest pan height on the step grid at which the full sweep over
    ARM_PAN_RANGE_DEG clears, by bisection between lo (failing) and hi (clearing); a height the base can't be built at
    (cad.parts.arm_base raises) fails."""
    def clears(k: int) -> bool:
        try:
            return sweep_clears(shoulder_sweep(round(k * step, 6)).report)
        except ValueError:
            return False
    a, b = round(lo / step), round(hi / step)
    if clears(a) or not clears(b):
        raise ValueError(f"the sweep must fail at pan z {lo:g} and clear at {hi:g}")
    while b - a > 1:
        m = (a + b) // 2
        a, b = (a, m) if clears(m) else (m, b)
    return round(b * step, 6)


# --- the pan lead's clearance on its own, and the plugs (reported) ---

@functools.lru_cache(maxsize=8)
def _lead_gap(pan_z: float, degs: tuple[float, ...], from_corner: bool) -> Gap:
    from cad import checks
    _need_steps()
    leads, sweep = _lead_items(pan_z, from_corner), checks._Sweep(P.CLEARANCE_CAP)
    for deg in degs:
        sweep.add(_pose(deg), [(a, b) for a in _shoulder_items(deg, pan_z) for b in leads])
    return sweep.run().closest


def lead_gap(pan_z: float | None = None, range_deg: float | None = None, from_corner: bool = False) -> Gap:
    """The closest the shoulder link comes to the pan lead (pan_lead, either port) over +-range_deg (default
    ARM_PAN_RANGE_DEG) every PAN_STEP_DEG, up to CLEARANCE_CAP: the shoulder sweep holds it to ARM_SWEEP_CLEAR. Needs
    the STEPs (FETCH)."""
    r = P.ARM_PAN_RANGE_DEG if range_deg is None else float(range_deg)
    return _lead_gap(_pan_z(pan_z), _degs(r), from_corner)


class PlugSweep(NamedTuple):
    worst: Collision | None     # the shoulder's largest overlap with a plug (mm^3) and where; None: it touches neither
    depth: float                # that overlap's bounding box's thinnest side, mm (how deep it goes, near enough)
    touching: tuple[int, ...]   # per plug (LEAD_PORTS order), the pan angles at which the shoulder touches it
    bend: Gap                   # the closest the shoulder comes to the lead's bend off either plug (up to
    degs: tuple[float, ...]     # ARM_SWEEP_CLEAR: an empty pair when it clears that); the pan angles swept


def _overlap_depth(shoulder_item: str, plug: Shape, deg: float, pan_z: float) -> float:
    q = [math.radians(deg)] + [0.0] * (len(so101.joint_names()) - 1)
    solid = dict(link_solids()[SHOULDER])[shoulder_item.removeprefix(f"{SHOULDER} ")]
    common = solid.moved(link_locations(q, pan_z)[SHOULDER]).intersect(plug)
    common = [] if common is None else list(common) if isinstance(common, list) else [common]
    if not common:
        return 0.0
    size = Compound(common).bounding_box().size
    return min(size.X, size.Y, size.Z)


@functools.lru_cache(maxsize=4)
def _plug_sweep(pan_z: float, degs: tuple[float, ...]) -> PlugSweep:
    from cad import checks, leg
    _need_steps()
    boxes = leg._plug_boxes(pan_servo_location(pan_z), P.STS3215_GEOM)
    plugs = [checks._Item(f"arm_pan_servo plug {i}", checks._prep(b), Location(), "arm", "base", False)
             for i, b in enumerate(boxes)]
    bends = [checks._Item(f"arm_pan_servo lead bend (port {port})", checks._prep(_pan_lead_bend(port, pan_z)),
                          Location(), "arm", "base", False) for port in LEAD_PORTS]
    worst, touching, bend = None, [0] * len(plugs), checks.Gap(P.ARM_SWEEP_CLEAR, "", "", "")
    for deg in degs:
        moving = _shoulder_items(deg, pan_z)
        for i, p in enumerate(plugs):
            hit = False
            for a in moving:
                if checks._distance(a, p, checks._TOUCH) <= checks._TOUCH:
                    hit, v = True, checks._volume(a, p)
                    if worst is None or v > worst.volume:
                        worst = checks.Collision(a.name, p.name, round(v, 3), _pose(deg))
                        where = (a.name, boxes[i], deg)
            touching[i] += hit
        for a in moving:
            for b in bends:
                if (d := checks._distance(a, b, bend.mm)) < bend.mm:
                    bend = checks.Gap(d, a.name, b.name, _pose(deg))
    depth = 0.0 if worst is None else _overlap_depth(*where, pan_z)
    return PlugSweep(worst, depth, tuple(touching), bend, degs)


def plug_sweep(pan_z: float | None = None, range_deg: float | None = None) -> PlugSweep:
    """The shoulder link against the pan servo's plugs (cad.leg._plug_boxes at pan_servo_location: BUS_PLUG, an
    unmeasured estimate, where the stock arm puts them) and the lead's bend off them (pan_lead_bend), over
    +-range_deg (default ARM_PAN_RANGE_DEG) every PAN_STEP_DEG: reported, not held (the base can't move them). Needs
    the STEPs (FETCH)."""
    r = P.ARM_PAN_RANGE_DEG if range_deg is None else float(range_deg)
    return _plug_sweep(_pan_z(pan_z), _degs(r))


# --- the whole arm: its links' solids as sweep items, and the robot round it (spec D5, D6) ---

STOW_STEP_DEG = 5.0                  # the stow search's grid step on the lift, the elbow and the wrist flex (spec D5)
STOW_ROLLS_DEG = (-90.0, 0.0, 90.0)  # the wrist roll angles it tries
STOW_PAN_DEG = 0.0                   # the stowed pan: straight ahead
STOW_SHADOW_TOL_DEG = 0.5            # lidar shadows within this of the smallest count as equal: the lowest CoM wins
SHADOW_TESS = (0.1, 0.1)             # the shadow's tessellation: mm off the surface, rad between facets
GROUND_SLAB = (2000.0, 10.0)         # mm: the pick sweep's ground, a slab this wide and thick (not a part dimension)
JAW_MESHES = ("wrist_roll_follower_so101_v1", "moving_jaw_so101_v1")   # the gripper's two jaws (fixed, moving)
G_PER_KG = 1000.0


def _mesh(item_name: str) -> str:
    """An arm item's mesh name ("<link> <mesh>")."""
    return item_name.split(" ", 1)[1]


@functools.cache
def _parents() -> dict[str, str | None]:
    return {link.name: link.parent for link in so101.links()}


def _adjacent(a: str, b: str) -> bool:
    """Links that share a joint (or one link): their contact isn't checked, as in the sim."""
    return a == b or _parents()[a] == b or _parents()[b] == a


@functools.cache
def _arm_preps():
    from cad import checks
    return tuple((link, mesh, checks._prep(s)) for link, items in link_solids().items() for mesh, s in items)


def _arm_items(q_rad: Sequence[float]):
    """Every turning link's STEP solids at q_rad as sweep items, named "<link> <mesh>", part the link."""
    from cad import checks
    locs = link_locations(q_rad)
    return [checks._Item(f"{link} {mesh}", prep, locs[link], "arm", link, False) for link, mesh, prep in _arm_preps()]


def _self_pairs(items) -> list:
    """The arm's own pairs that count: solids of links that don't share a joint."""
    return [(a, b) for i, a in enumerate(items) for b in items[i + 1:] if not _adjacent(a.part, b.part)]


@functools.cache
def _base_items():
    """The arm base's solids (cad.assembly.arm_base_parts: arm_base, arm_base_collar, the pan STS3215) and the pan
    servo's lead from either port, torso frame."""
    from cad import assembly, checks
    items = [checks._Item(p.label, checks._prep(p.solid), Location(), "arm", "base", False)
             for p in assembly.arm_base_parts()]
    return tuple(items + _lead_items(P.ARM_BASE_PAN_Z, False))


@functools.cache
def stow_leg_poses() -> tuple[tuple[float, float, float], ...]:
    """The leg poses the stowed arm clears (spec D5): each walk gait pose (cad.checks.gait_poses) at every coxa angle
    of the coxa sweep and at its own."""
    from cad import checks
    return tuple(sorted({checks._key((c, f, k)) for c0, f, k in checks.gait_poses("walk")
                         for c in (*checks.coxa_sweep(), c0)}))


@functools.cache
def _stow_robot():
    """What the stowed arm clears: the body's solids and keep-outs (cad.checks' body obstacles), and the six legs'
    solids and keep-outs at every stow_leg_poses pose."""
    from cad import checks
    from hexapod.config import LEG_NAMES
    legs = [it for n in LEG_NAMES for a in stow_leg_poses() for it in checks._leg_items(n, a)]
    return tuple(checks._body_items()) + tuple(legs)


@functools.cache
def _pick_robot():
    """What the picking arm clears: the body's solids and keep-outs, and the six legs at the walk stance (every coxa
    at 0)."""
    from cad import assembly, checks
    from hexapod.config import LEG_NAMES
    angles = checks._key(assembly.leg_angles("walk"))
    return tuple(checks._body_items()) + tuple(it for n in LEG_NAMES for it in checks._leg_items(n, angles))


@functools.cache
def _ground_item():
    """The ground at the walk stance: a slab whose top face is at z = -WALK_HEIGHT."""
    from cad import checks
    w, t = GROUND_SLAB
    slab = Box(w, w, t, align=(Align.CENTER, Align.CENTER, Align.MAX)).moved(Location((0.0, 0.0, -P.WALK_HEIGHT)))
    return checks._Item("ground", checks._prep(slab), Location(), "ground", "ground", False)


def _arm_pairs(items, robot) -> list:
    """The arm's items against the robot's and the arm base's (not the shoulder against the base: the shoulder sweep,
    spec D2, holds that over the pan range) and against each other."""
    base = _base_items()
    return ([(a, b) for a in items for b in robot] + [(a, b) for a in items if a.part != SHOULDER for b in base]
            + _self_pairs(items))


def sweep_clears(report: SweepReport, clear: float | None = None) -> bool:
    """No collision and the closest pair `clear` (default ARM_SWEEP_CLEAR) or more apart, to MM_TOL."""
    clear = P.ARM_SWEEP_CLEAR if clear is None else float(clear)
    return not report.collisions and report.closest.mm >= clear - MM_TOL


def _q_key(q_deg: Sequence[float]) -> tuple[float, ...]:
    return tuple(round(float(v), 9) for v in q_deg)


def _q_text(q_deg: Sequence[float]) -> str:
    return "(" + ", ".join(f"{v:g}" for v in q_deg) + ")"


# --- the stowed pose (spec D5) ---

def sustained_torque() -> float:
    """N*m: an arm STS3215's sustained torque (hexapod.config.STS3215: its stall torque times sustained_fraction)."""
    from hexapod.config import STS3215
    return STS3215.sustained_fraction * STS3215.stall_torque


def stow_torque_limit() -> float:
    """N*m: what the stowed arm may need of each servo to hold itself, ARM_STOW_TORQUE_FRAC of the sustained torque."""
    return P.ARM_STOW_TORQUE_FRAC * sustained_torque()


def stow_torque(q_deg: Sequence[float]) -> tuple[float, str]:
    """The largest holding torque (N*m, hexapod.arm.holding_torques) of the arm at q_deg, and its joint."""
    tau = np.abs(shared.holding_torques(np.radians(np.asarray(q_deg, dtype=float))))
    return float(tau.max()), shared.ARM_JOINTS[int(tau.argmax())]


def closed_gripper_deg() -> float:
    """The stowed gripper (closed, spec D5): the official range's closed end, rounded into the range to 0.1 deg."""
    return math.ceil(math.degrees(shared.joint_limits()[-1, 0]) * 10 - 1e-9) / 10


@functools.lru_cache(maxsize=64)
def _stow_sweep(q: tuple[float, ...], cap: float) -> SweepReport:
    from cad import checks
    _need_steps()
    items = _arm_items(np.radians(q))
    sweep = checks._Sweep(cap)
    sweep.add(f"stow {_q_text(q)}", _arm_pairs(items, _stow_robot()))
    return sweep.run()


def stow_report(q_deg: Sequence[float], cap: float | None = None) -> SweepReport:
    """The arm's STEP solids at q_deg against everything of the robot: the body's solids and keep-outs, the arm base
    and the pan lead (but the shoulder, whose sweep D2 holds), the legs over the walk gait at every coxa angle
    (stow_leg_poses), and itself (links that don't share a joint). Measured up to cap (default CLEARANCE_CAP); D5 holds
    it to ARM_STOW_CLEAR (sweep_clears(report, ARM_STOW_CLEAR)). Needs the STEPs (FETCH)."""
    return _stow_sweep(_q_key(q_deg), P.CLEARANCE_CAP if cap is None else float(cap))


def stow_extents(q_deg: Sequence[float]) -> dict[str, tuple[float, str]]:
    """The arm's STEP solids at q_deg (their bounding boxes, torso frame): the lowest z, the largest x and the largest
    |y|, each with its solid ("<link> <mesh>"). Needs the STEPs (FETCH)."""
    _need_steps()
    locs = link_locations(np.radians(np.asarray(q_deg, dtype=float)))
    low, front, side = (math.inf, ""), (-math.inf, ""), (-math.inf, "")
    for link, items in link_solids().items():
        for mesh, s in items:
            bb, name = s.moved(locs[link]).bounding_box(), f"{link} {mesh}"
            low, front = min(low, (bb.min.Z, name)), max(front, (bb.max.X, name))
            side = max(side, (max(-bb.min.Y, bb.max.Y), name))
    return {"min_z": low, "max_x": front, "max_abs_y": side}


def stow_front_x() -> float:
    """mm: the front feet's x at the walk stance (hexapod.arm.front_feet_x), D5's box's front."""
    return shared.front_feet_x() * MM


def stow_box_problems(q_deg: Sequence[float]) -> list[str]:
    """What breaks D5's box at q_deg, if anything: an arm solid under the top plate (BODY_TOP_Z), ahead of the front
    feet (stow_front_x) or farther than ARM_STOW_HALF_Y from the centre line. Needs the STEPs (FETCH)."""
    e, out = stow_extents(q_deg), []
    if e["min_z"][0] < P.BODY_TOP_Z:
        out.append(f"{e['min_z'][1]} under the top plate: z {e['min_z'][0]:.2f} < {P.BODY_TOP_Z:g}")
    if e["max_x"][0] > (front := stow_front_x()):
        out.append(f"{e['max_x'][1]} ahead of the front feet: x {e['max_x'][0]:.2f} > {front:.2f}")
    if e["max_abs_y"][0] > P.ARM_STOW_HALF_Y:
        out.append(f"{e['max_abs_y'][1]} out to |y| {e['max_abs_y'][0]:.2f} > ARM_STOW_HALF_Y {P.ARM_STOW_HALF_Y:g}")
    return out


def stow_passes(q_deg: Sequence[float]) -> bool:
    """Whether the arm at q_deg meets every D5 rule exactly: the holding torque, the box (stow_box_problems) and the
    clearance (stow_report, measured up to ARM_STOW_CLEAR). Needs the STEPs (FETCH)."""
    return (stow_torque(q_deg)[0] <= stow_torque_limit() and not stow_box_problems(q_deg)
            and sweep_clears(stow_report(q_deg, P.ARM_STOW_CLEAR), P.ARM_STOW_CLEAR))


# --- the stow search's screen: the ARM_COLLISION boxes, vectorised over a grid of poses ---

_SIGNS = np.array(list(itertools.product((-1.0, 1.0), repeat=3)))      # a box's corners, in half-sizes


def _turns(axis: Sequence[float], q: np.ndarray) -> np.ndarray:
    """Turns by each angle of q (rad) about axis, (n, 4, 4) (hexapod.arm._turn, many at once)."""
    k = np.asarray(axis, dtype=float) / np.linalg.norm(axis)
    cross = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
    t = np.broadcast_to(np.eye(4), q.shape + (4, 4)).copy()
    t[..., :3, :3] = (np.eye(3) + np.sin(q)[..., None, None] * cross
                      + (1 - np.cos(q))[..., None, None] * (cross @ cross))
    return t


def _fk_many(q_rad: np.ndarray) -> dict[str, np.ndarray]:
    """hexapod.arm.link_transforms for each row of q_rad (n, 6): per link (n, 4, 4), m."""
    out: dict[str, np.ndarray] = {}
    for link, fixed, j in shared._chain():
        t = (np.broadcast_to(shared.mount_transform(), (len(q_rad), 4, 4)) if link.parent is None
             else out[link.parent]) @ fixed
        out[link.name] = t if j is None else t @ _turns(link.axis, q_rad[:, j])
    return out


def _torques_many(frames: dict[str, np.ndarray]) -> np.ndarray:
    """hexapod.arm.holding_torques (no item) for each pose of frames: (n, 6), N*m."""
    loads = {l.name: (l.inertial.mass, np.einsum("nij,j->ni", frames[l.name][:, :3, :3], np.asarray(l.inertial.com))
                      + frames[l.name][:, :3, 3]) for l, _, _ in shared._chain()}
    tau = np.zeros((len(next(iter(frames.values()))), len(shared.ARM_JOINTS)))
    for link, _, j in shared._chain():
        if j is None:
            continue
        f = frames[link.name]
        axis, anchor = f[:, :3, :3] @ np.asarray(link.axis, dtype=float), f[:, :3, 3]
        for name in shared._subtrees()[link.name]:
            m, c = loads[name]
            tau[:, j] += m * shared.GRAVITY * np.cross(axis, c - anchor)[:, 2]
    return tau


def _com_z_many(frames: dict[str, np.ndarray]) -> np.ndarray:
    """The turning links' CoM height (mm, torso frame) for each pose of frames (the official inertials)."""
    total, s = 0.0, 0.0
    for l, _, j in shared._chain():
        if j is None:
            continue
        f = frames[l.name]
        s = s + l.inertial.mass * (f[:, 2, :3] @ np.asarray(l.inertial.com) + f[:, 2, 3])
        total += l.inertial.mass
    return s / total * MM


@functools.cache
def _screen_boxes() -> tuple[tuple[str, np.ndarray, np.ndarray], ...]:
    """(link, centre, half sizes) of each ARM_COLLISION box, mm in its link's frame (every one square to it)."""
    out = []
    for link, prims in P.ARM_COLLISION.items():
        for kind, half, centre, quat in prims:
            if kind != "box" or tuple(quat) != (1.0, 0.0, 0.0, 0.0):
                raise ValueError(f"{link}: the stow screen takes boxes square to their link, not {kind} {quat}")
            out.append((link, np.asarray(centre, dtype=float), np.asarray(half, dtype=float)))
    return tuple(out)


def _placed_boxes(frames: dict[str, np.ndarray]):
    """The ARM_COLLISION boxes at each pose: centres (n, b, 3), axes as columns (n, b, 3, 3), corners (n, b, 8, 3)."""
    cs, axes, corners = [], [], []
    for link, centre, half in _screen_boxes():
        r, p = frames[link][:, :3, :3], frames[link][:, :3, 3] * MM
        cs.append(np.einsum("nij,j->ni", r, centre) + p)
        axes.append(r)
        corners.append(np.einsum("nij,kj->nki", r, _SIGNS * half + centre) + p[:, None, :])
    return np.stack(cs, 1), np.stack(axes, 1), np.stack(corners, 1)


def _sat_apart(ca, ra, ha, cb, rb, hb, margin: float) -> np.ndarray:
    """Whether oriented boxes (centres, axes as columns, half sizes; broadcast) lie more than margin apart along one
    of the 15 separating axes."""
    t = cb - ca
    axes = [ra[..., :, k] for k in range(3)] + [rb[..., :, k] for k in range(3)]
    axes += [np.cross(ra[..., :, k], rb[..., :, m]) for k in range(3) for m in range(3)]
    apart = np.zeros(t.shape[:-1], dtype=bool)
    for a in axes:
        n = np.linalg.norm(a, axis=-1)
        r_a = (ha * np.abs(np.einsum("...ik,...i->...k", ra, a))).sum(-1)
        r_b = (hb * np.abs(np.einsum("...ik,...i->...k", rb, a))).sum(-1)
        apart |= (n > 1e-6) & (np.abs((t * a).sum(-1)) > r_a + r_b + margin * n)
    return apart


_LOCAL_OBB: dict[int, tuple[np.ndarray, np.ndarray, np.ndarray]] = {}


def _item_obb(item) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """A sweep item's whole-shape oriented box placed: centre, axes as columns, half sizes."""
    from cad import checks
    key = id(item.prep)
    if key not in _LOCAL_OBB:
        c, axes, h = checks._obb(item.prep.topo)
        _LOCAL_OBB[key] = (np.asarray(c), np.asarray(axes).T, np.asarray(h))
    c, a, h = _LOCAL_OBB[key]
    r, t = item.m[:, :3], item.m[:, 3]
    return r @ c + t, r @ a, h


@functools.cache
def _screen_obstacles():
    """The robot's items (stow_report's, the base's) whose boxes come within ARM_STOW_CLEAR of D5's box: their
    axis-aligned boxes (lo, hi) and oriented ones (centres, axes, half sizes), stacked."""
    clear, front = P.ARM_STOW_CLEAR, stow_front_x()
    near = [it for it in _stow_robot() + _base_items()
            if it.box[1][2] > P.BODY_TOP_Z - clear and it.box[0][0] < front + clear
            and it.box[0][1] < P.ARM_STOW_HALF_Y + clear and it.box[1][1] > -P.ARM_STOW_HALF_Y - clear]
    obbs = [_item_obb(it) for it in near]
    return (np.array([it.box[0] for it in near]), np.array([it.box[1] for it in near]),
            np.array([o[0] for o in obbs]), np.array([o[1] for o in obbs]), np.array([o[2] for o in obbs]))


def _stow_grid() -> tuple[np.ndarray, ...]:
    """The search's angles (deg): the lift, the elbow and the wrist flex every STOW_STEP_DEG over their ranges."""
    lim = np.degrees(shared.joint_limits())
    return tuple(np.arange(math.ceil(lo / STOW_STEP_DEG - 1e-9), math.floor(hi / STOW_STEP_DEG + 1e-9) + 1)
                 * STOW_STEP_DEG for lo, hi in lim[1:4])


@functools.cache
def stow_screen() -> tuple[tuple[float, tuple[float, ...]], ...]:
    """The stow search's cheap screen (spec D5): (CoM z in mm, q in deg) of each grid pose whose ARM_COLLISION boxes
    (each round its link's meshes) keep D5's box, need at most ARM_STOW_TORQUE_FRAC of the sustained torque (exact:
    the statics need no solids) and come no nearer than ARM_STOW_CLEAR to the robot's items (their oriented boxes) or
    to each other (links that don't share a joint), by the separating axes. The boxes hold the solids, so a pose it
    keeps may still fail the exact rules (stow_passes), and one it drops breaks them or comes within the boxes' slack
    of breaking them. The pan at STOW_PAN_DEG, the gripper closed, the wrist roll at
    STOW_ROLLS_DEG; the shoulder's boxes aren't held to the robot (they don't move: the exact report has them). Sorted
    by the CoM's height."""
    lift, elbow, flex = _stow_grid()
    clear, front, limit = P.ARM_STOW_CLEAR, stow_front_x(), stow_torque_limit()
    olo, ohi, oc, oa, oh = _screen_obstacles()
    boxes = _screen_boxes()
    halves = np.array([h for _, _, h in boxes])
    pairs = [(i, j) for i in range(len(boxes)) for j in range(i + 1, len(boxes))
             if not _adjacent(boxes[i][0], boxes[j][0])]
    pi, pj = np.array([p[0] for p in pairs]), np.array([p[1] for p in pairs])
    e, w, r = np.meshgrid(elbow, flex, np.array(STOW_ROLLS_DEG), indexing="ij")
    rest = np.stack([e.ravel(), w.ravel(), r.ravel()], 1)
    out = []
    for a in lift:
        q = np.zeros((len(rest), len(shared.ARM_JOINTS)))
        q[:, 0], q[:, 1], q[:, 2:5], q[:, 5] = STOW_PAN_DEG, a, rest, closed_gripper_deg()
        frames = _fk_many(np.radians(q))
        c, ax, corners = _placed_boxes(frames)
        ok = ((corners[..., 2].min((1, 2)) >= P.BODY_TOP_Z) & (corners[..., 0].max((1, 2)) <= front)
              & (np.abs(corners[..., 1]).max((1, 2)) <= P.ARM_STOW_HALF_Y))
        ok &= np.abs(_torques_many(frames)).max(1) <= limit
        idx = np.flatnonzero(ok)
        if not len(idx):
            continue
        lo, hi = corners[idx].min(2), corners[idx].max(2)
        good = np.ones(len(idx), dtype=bool)
        for b, (link, _, half) in enumerate(boxes):
            if link == SHOULDER:
                continue
            d = np.maximum(0.0, np.maximum(lo[:, b, None, :] - ohi[None], olo[None] - hi[:, b, None, :]))
            near = np.argwhere(np.sqrt((d * d).sum(-1)) <= clear)
            if len(near):
                p, o = near[:, 0], near[:, 1]
                good[p[~_sat_apart(c[idx[p], b], ax[idx[p], b], half, oc[o], oa[o], oh[o], clear)]] = False
        idx = idx[good]
        if not len(idx):
            continue
        apart = _sat_apart(c[idx][:, pi], ax[idx][:, pi], halves[pi], c[idx][:, pj], ax[idx][:, pj], halves[pj], clear)
        idx = idx[apart.all(1)]
        z = _com_z_many({k: v[idx] for k, v in frames.items()})
        out += [(float(z[k]), tuple(float(v) for v in q[i])) for k, i in enumerate(idx)]
    return tuple(sorted(out))


@functools.cache
def stow_search() -> tuple[float, ...]:
    """Measures ARM_STOW_DEG (spec D5): of the screen's poses (stow_screen) that pass every D5 rule exactly
    (stow_passes), the one with the smallest lidar shadow (lidar_shadow_deg), then the lowest CoM. Shadows within
    STOW_SHADOW_TOL_DEG of the smallest count as equal: the shoulder-lift servo stands in the scan plane in every pose,
    so the shadows span under 2 deg over the whole screen, the CoM some 60 mm. The poses are tried in that order until
    one passes. Needs the STEPs (FETCH)."""
    _need_steps()
    cands = stow_screen()
    shadow = {q: lidar_shadow_deg(q) for _, q in cands}
    least = next((shadow[q] for _, q in sorted(cands, key=lambda c: (shadow[c[1]], c[0], c[1])) if stow_passes(q)),
                 None)
    if least is None:
        raise ValueError(f"no stowed pose of the {len(cands)} the screen passes meets D5")
    return next(q for _, q in cands if shadow[q] <= least + STOW_SHADOW_TOL_DEG and stow_passes(q))


# --- the lidar's shadow (spec D4) ---

@functools.cache
def _link_joints() -> dict[str, tuple[int, ...]]:
    """Each link's joints (ARM_JOINTS indices): its own and its ancestors', the angles its frame depends on."""
    out: dict[str, tuple[int, ...]] = {}
    for link, _, j in shared._chain():
        out[link.name] = (out[link.parent] if link.parent else ()) + (() if j is None else (j,))
    return out


@functools.cache
def _shadow_meshes() -> dict[str, tuple[tuple[str, np.ndarray, np.ndarray, np.ndarray], ...]]:
    """Per turning link, each STEP solid's tessellation (SHADOW_TESS) in the link's frame: (mesh, vertices (n, 3),
    edges (m, 2) as vertex indices, its vertices' bounding box's corners (8, 3)). A copy is tessellated: the cached
    solid keeps its own mesh."""
    out = {}
    for link, items in link_solids().items():
        rows = []
        for mesh, s in items:
            verts, tris = copy.deepcopy(s).tessellate(*SHADOW_TESS)
            v, t = np.array([(p.X, p.Y, p.Z) for p in verts]), np.array(tris)
            e = np.unique(np.sort(np.concatenate([t[:, [0, 1]], t[:, [1, 2]], t[:, [0, 2]]]), axis=1), axis=0)
            rows.append((mesh, v, e, _SIGNS * (v.max(0) - v.min(0)) / 2 + (v.max(0) + v.min(0)) / 2))
        out[link] = tuple(rows)
    return out


@functools.lru_cache(maxsize=None)
def _link_shadow(link: str, angles: tuple[tuple[int, float], ...]) -> tuple[tuple[float, float, str], ...]:
    """The azimuth intervals (deg) the link's solids cut in the scan slab, its joints at angles ((index, deg))."""
    q = np.zeros(len(shared.ARM_JOINTS))
    for j, deg in angles:
        q[j] = math.radians(deg)
    t = shared.link_transforms(q)[link]
    r, p = t[:3, :3], t[:3, 3] * MM
    z0, z1 = P.LIDAR_SCAN_Z - P.LIDAR_SHADOW_SLAB, P.LIDAR_SCAN_Z + P.LIDAR_SHADOW_SLAB
    lx, ly = P.LIDAR_XY
    out = []
    for mesh, v, e, corners in _shadow_meshes()[link]:
        cz = corners @ r[2] + p[2]
        if cz.max() < z0 or cz.min() > z1:
            continue
        w = v @ r.T + p
        pts = [w[(w[:, 2] >= z0) & (w[:, 2] <= z1)]]
        za, zb = w[e[:, 0], 2], w[e[:, 1], 2]
        for z in (z0, z1):                                     # the edges' crossings of the slab's faces
            k = (za - z) * (zb - z) < 0
            a, b = w[e[k, 0]], w[e[k, 1]]
            pts.append(a + ((z - a[:, 2]) / (b[:, 2] - a[:, 2]))[:, None] * (b - a))
        pts = np.concatenate(pts)
        if not len(pts):
            continue
        az = np.arctan2(pts[:, 1] - ly, pts[:, 0] - lx)
        mid = math.atan2(np.sin(az).mean(), np.cos(az).mean())
        d = (az - mid + math.pi) % (2 * math.pi) - math.pi       # about the solid's mean direction: no wrap at 180
        out.append((math.degrees(mid + d.min()), math.degrees(mid + d.max()), f"{link} {mesh}"))
    return tuple(out)


def shadow_intervals(q_deg: Sequence[float]) -> list[tuple[float, float, str]]:
    """(from, to, "<link> <mesh>"): the azimuths (deg, 0 = +x, counter-clockwise, seen from LIDAR_XY) each of the
    arm's STEP solids at q_deg cuts within LIDAR_SHADOW_SLAB of LIDAR_SCAN_Z: their tessellations' points in that
    slab and their edges' crossings of its faces. Needs the STEPs (FETCH)."""
    _need_steps()
    q, meshes = _q_key(q_deg), _shadow_meshes()
    return [iv for link, joints in _link_joints().items() if link in meshes
            for iv in _link_shadow(link, tuple((j, q[j]) for j in joints))]


def lidar_shadow_deg(q_deg: Sequence[float]) -> float:
    """The arm's lidar shadow at q_deg (spec D4): the azimuth span (deg) its solids cut in the scan slab, the union
    of shadow_intervals. Needs the STEPs (FETCH)."""
    total, cur = 0.0, None
    for lo, hi, _ in sorted(shadow_intervals(q_deg)):
        if cur is None or lo > cur[1]:
            total += 0.0 if cur is None else cur[1] - cur[0]
            cur = [lo, hi]
        else:
            cur[1] = max(cur[1], hi)
    return total + (0.0 if cur is None else cur[1] - cur[0])


# --- the pick (spec D6) ---

@functools.cache
def _pick_poses() -> tuple[tuple[np.ndarray, shared.IKResult], ...]:
    return tuple((t, shared.solve_ik(t)) for t in shared.pick_targets())


def pick_poses() -> list[tuple[np.ndarray, shared.IKResult]]:
    """(target, IK result) for each of hexapod.arm.pick_targets (torso frame, m): solve_ik's pose, the gripper at 0."""
    return list(_pick_poses())


def _target_text(target: np.ndarray) -> str:
    return f"({target[0] * MM:.0f}, {target[1] * MM:.0f}) mm"


def pick_sweep(qs: Sequence[Sequence[float]], labels: Sequence[str] | None = None) -> SweepReport:
    """The arm at each pose of qs (rad) against the robot at the walk stance (the body's solids and keep-outs, the arm
    base and the pan lead but for the shoulder, the legs at the stance with every coxa at 0), against itself (links
    that don't share a joint), and all but the jaws (JAW_MESHES) against the ground; measured up to CLEARANCE_CAP.
    Needs the STEPs (FETCH)."""
    from cad import checks
    _need_steps()
    sweep, ground = checks._Sweep(P.CLEARANCE_CAP), _ground_item()
    for k, q in enumerate(qs):
        items = _arm_items(q)
        label = labels[k] if labels is not None else f"pick q {_q_text(np.degrees(q).round(2))}"
        sweep.add(label, _arm_pairs(items, _pick_robot())
                  + [(a, ground) for a in items if _mesh(a.name) not in JAW_MESHES])
    return sweep.run()


@functools.cache
def pick_clearance_report() -> SweepReport:
    """pick_sweep over every pick pose (spec D6): it clears at ARM_SWEEP_CLEAR (sweep_clears). Needs the STEPs."""
    poses = pick_poses()
    return pick_sweep([r.q for _, r in poses], [f"pick at {_target_text(t)}" for t, _ in poses])


@functools.cache
def pick_shadow() -> tuple[float, np.ndarray]:
    """The largest lidar shadow (deg) over the pick poses, and its target (spec D4: the robot stands still while it
    picks). Needs the STEPs (FETCH)."""
    return max(((lidar_shadow_deg(np.degrees(r.q)), t) for t, r in pick_poses()), key=lambda s: s[0])


def held_item_point(q_rad: Sequence[float]) -> np.ndarray:
    """The held item's centre (torso frame, m): ARM_ITEM_SIZE[1] / 2 from the tool point along the tool frame's z, the
    jaws' closing axis (from the fixed jaw's inner face toward the moving jaw; the gripper body's +x)."""
    tool = shared.tool_transform(q_rad)
    return tool[:3, 3] + P.ARM_ITEM_SIZE[1] / 2 / MM * tool[:3, 2]


def item_torques(q_rad: Sequence[float], kg: float, point: Sequence[float]) -> np.ndarray:
    """The torque (N*m, hexapod.arm.holding_torques' sign) each joint holds for an item of kg at point (torso frame,
    m) carried by the gripper body (the joints whose links carry it)."""
    frames, body = shared.link_transforms(q_rad), shared._site()[0]
    tau = np.zeros(len(shared.ARM_JOINTS))
    for link, _, j in shared._chain():
        if j is None or body not in shared._subtrees()[link.name]:
            continue
        f = frames[link.name]
        axis = f[:3, :3] @ np.asarray(link.axis, dtype=float)
        tau[j] = kg * shared.GRAVITY * np.cross(axis, np.asarray(point, dtype=float) - f[:3, 3])[2]
    return tau


def item_kg() -> float:
    """The held item's mass, kg (ARM_ITEM_MASS_G)."""
    return P.ARM_ITEM_MASS_G / G_PER_KG


def held_torque(q_rad: Sequence[float], kg: float, at_centre: bool = False) -> tuple[float, str]:
    """The largest holding torque (N*m) at q_rad with an item of kg at the tool point (or at the held item's centre),
    and its joint."""
    point = held_item_point(q_rad) if at_centre else shared.tool_transform(q_rad)[:3, 3]
    tau = np.abs(shared.holding_torques(q_rad) + item_torques(q_rad, kg, point))
    return float(tau.max()), shared.ARM_JOINTS[int(tau.argmax())]


def far_corners() -> list[tuple[np.ndarray, shared.IKResult]]:
    """The pick poses at the zone's far corners: x at ARM_PICK_X's far end, y at either end of ARM_PICK_Y."""
    return [(t, r) for t, r in pick_poses() if math.isclose(t[0] * MM, P.ARM_PICK_X[1])
            and any(math.isclose(t[1] * MM, y) for y in P.ARM_PICK_Y)]


def heaviest_item(at_centre: bool = False) -> tuple[float, np.ndarray, str]:
    """The heaviest item (kg) the arm holds at the zone's far corners within every joint's sustained torque (the
    torque is linear in the item's mass), the item at the tool point or at the held item's centre: the corner that
    limits it and its joint at the limit."""
    limit, best = sustained_torque(), None
    for target, r in far_corners():
        point = held_item_point(r.q) if at_centre else shared.tool_transform(r.q)[:3, 3]
        a, b = shared.holding_torques(r.q), item_torques(r.q, 1.0, point)
        kg, j = min(((limit - math.copysign(1.0, b[k]) * a[k]) / abs(b[k]), k) for k in range(len(b)) if b[k] != 0.0)
        if best is None or kg < best[0]:
            best = (kg, target, shared.ARM_JOINTS[j])
    return best


@functools.cache
def pick_com_margin() -> tuple[float, np.ndarray]:
    """The smallest support margin (mm, cad.mass_report.support_margin: inside the six feet's polygon at the walk
    stance) over the pick poses of the robot (mass_report.robot_inertial) with the arm at the pose and
    ARM_ITEM_MASS_G at the tool point, and its target (spec D6)."""
    from cad import mass_report
    from hexapod.cad_props import Inertial
    robot, worst = mass_report.robot_inertial(), None
    for target, r in pick_poses():
        item = Inertial(item_kg(), tuple(shared.tool_transform(r.q)[:3, 3]), (0.0,) * 6)
        com = mass_report.combine([robot, arm_inertial(np.degrees(r.q)), item]).com
        m = mass_report.support_margin([v * MM for v in com])
        if worst is None or m < worst[0]:
            worst = (m, target)
    return worst


# --- the mass (spec D8) ---

def arm_inertial(q_deg: Sequence[float]):
    """The arm as one body at q_deg (torso frame, SI): its base from the geometry (cad.mass_report.arm_base_inertial)
    and the SO-101's turning links from the official inertials, posed by hexapod.arm.link_transforms."""
    from cad import mass_report
    from hexapod.cad_props import Inertial
    frames = shared.link_transforms(np.radians(np.asarray(q_deg, dtype=float)))
    items = [mass_report.arm_base_inertial()]
    for link in so101.links():
        if link.parent is None:
            continue
        r, p = frames[link.name][:3, :3], frames[link.name][:3, 3]
        items.append(Inertial(link.inertial.mass, tuple(r @ np.array(link.inertial.com) + p),
                              mass_report._terms(r @ mass_report._tensor(link.inertial.inertia) @ r.T)))
    return mass_report.combine(items)
