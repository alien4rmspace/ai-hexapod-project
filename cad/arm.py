"""The SO-101 arm in the CAD (spec D2): where it stands on the arm pad, its links' STEP solids, and the shoulder sweep.

Frames. The official model's `base` frame is level with +x the arm's direction at pan 0, so `mount_location` places
it in the torso frame by a translation only: the `shoulder` frame (the pan output, on the pan STS3215's horn face, its
z axis down along the pan axis) lands at (ARM_PAD_X, 0, BODY_TOP_Z + ARM_BASE_PAN_Z), `pan_output`. The model is in
metres; every Location here is in mm. A link's STEP solids sit in its frame by the official mesh poses (each STEP
shares its mesh's frame: test_step_alignment_matches_meshes measures it), so nothing is placed by hand.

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
"""
from __future__ import annotations

import functools
import math
from typing import TYPE_CHECKING, NamedTuple, Sequence

from build123d import Align, Compound, Cylinder, GeomType, Location, Part, Plane, Shape, Vector

from cad import params as P
from cad import so101, vendor_parts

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


def _turn(axis: Sequence[float], rad: float) -> Location:
    """A turn by rad about axis (a joint's, in its body's frame)."""
    s = math.sin(rad / 2)
    return frame((0.0, 0.0, 0.0), (math.cos(rad / 2), *(s * c for c in axis)))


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
    output) at (ARM_PAD_X, 0, BODY_TOP_Z + pan_z), pan_z defaulting to ARM_BASE_PAN_Z."""
    sx, sy, sz = (c * MM for c in _links()[SHOULDER].pos)
    return Location((P.ARM_PAD_X - sx, -sy, P.BODY_TOP_Z + _pan_z(pan_z) - sz))


def link_locations(q_rad: Sequence[float], pan_z: float | None = None) -> dict[str, Location]:
    """Each SO-101 link's frame in the torso frame (mm) at the joint angles q_rad (radians, so101.joint_names()
    order), the base at mount_location(pan_z). From so101.links() directly until Task 3's shared FK
    (hexapod/arm.py) takes over."""
    names = so101.joint_names()
    if len(q_rad) != len(names):
        raise ValueError(f"{len(q_rad)} joint angles for the {len(names)} joints {names}")
    q = dict(zip(names, (float(v) for v in q_rad)))
    out: dict[str, Location] = {}
    for link in so101.links():
        loc = frame(link.pos, link.quat)
        if link.joint is not None:
            loc = loc * _turn(link.axis, q[link.joint])
        out[link.name] = (mount_location(pan_z) if link.parent is None else out[link.parent]) * loc
    return out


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


def sweep_clears(report: SweepReport) -> bool:
    return not report.collisions and report.closest.mm >= P.ARM_SWEEP_CLEAR - MM_TOL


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
