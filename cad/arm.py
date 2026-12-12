"""The SO-101 arm in the CAD (spec D2, D4, D5, D6, D8): where it stands on the arm pad, its links' STEP solids, the
shoulder sweep, the stowed pose and its search, the pick poses against the robot and the arm's mass.

Frames. The official model's `base` frame is level with +x the arm's direction at pan 0, so `mount_location` places
it in the torso frame by a translation only: the `shoulder` frame (the pan output, on the pan STS3215's horn face, its
z axis down along the pan axis) lands at (ARM_PAD_X, 0, BODY_TOP_Z + ARM_BASE_PAN_Z), `pan_output`. The placement and
the links' frames (`link_locations`) are the sim's: hexapod.arm's forward kinematics, in metres; every Location here
is in mm. A link's STEP solids sit in its frame by the official mesh poses (each STEP shares its mesh's frame:
test_step_alignment_matches_meshes measures it), so nothing is placed by hand. The three gripper links carry the
twin-jaw gripper in place of the stock jaws (spec G8, G9 of the 2026-12-03 twin-jaw design): its palm and jaws as
solids built by cad.parts from the official STEPs and its claws (the 2026-12-06 claw design) from the params
(`mesh_solid`), where so101.links() puts them.

The stock base (Base_SO101, Base_motor_holder_SO101) is replaced by the hexapod's own: `arm_base` on the pad and
`arm_base_collar` round the pan servo's output end (cad.parts), with the pan STS3215 where the official model puts it
on the base body (`pan_servo_location`). cad.assembly.torso() carries the three. `link_solids` gives the links that
turn (shoulder to jaw B); `stock_base` places the stock base's parts for the checks that measure against them.
The base parts' crush ribs hold the pan servo (G1 of the 2026-12-02 grip and STS3250 design): `servo_fit_overlaps`
and `rib_crush_problems` measure their fit on its STEP, `grip_stresses` and `collar_slip` their load at the worst
pick's tipping (`pan_tipping_moments`), and `twist_stresses` at the pan servo's own stall twist (`pan_twist_couple`).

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

The whole arm (cad.checks' arm_stow_checks and arm_pick_checks). Its links' solids (`link_solids`) are sweep items
named "<link> <label>"; the arm's own pairs are the links that don't share a joint, as in the sim, and the shoulder
isn't held to the base (the shoulder sweep is). Joint angles are in degrees but where a function says rad (the IK's).
- The stow (D5 as the 2026-12-04 fold design's rules amend it, ARM_STOW_DEG), its rules in one ordered table
  (`stow_rules`): `stow_report` (the robot's solids and keep-outs, the base, the legs over the walk gait at every coxa
  angle, itself; ARM_STOW_CLEAR) with the fold clearance (cad.arm_rest.fold_clearance), `stow_box_problems` (above the
  top plate; the gripper links, so101.GRIPPER_LINKS, up to ARM_STOW_FRONT_REACH past the front feet, the others
  behind them; within ARM_STOW_HALF_Y, but the jaw links, so101.JAW_LINKS, within ARM_STOW_JAW_HALF_Y and past
  ARM_STOW_HALF_Y only above the legs' top), pointing forward (`forward_ok` of `approach_axis`), the holding torque
  with the rest (cad.arm_rest.rest_hold: ARM_STOW_TORQUE_FRAC of each joint's own servo's sustained torque), and the
  wrist camera's look-ahead (spec C4 of the 2026-12-03 wrist-camera design: `look_ahead`, `look_ahead_ok`; its RGB
  axis `look_axis` down and ahead, its pitch `look_pitch_deg`, the ground ahead, `look_ground_points`, in its view and
  hidden by nothing of the robot, `_look_blockers`). `stow_search` measures
  ARM_STOW_DEG: a grid (the elbow at the seat, ARM_REST_SEAT_DEG; STOW_STEP_DEG on the lift, STOW_FLEX_STEP_DEG on
  the wrist flex, the wrist rolls `stow_rolls_deg` (STOW_ROLLS_DEG from the level gripper), the pan ahead, the gripper fully open and closed, `stow_gripper_degs`) screened on the
  ARM_COLLISION boxes and the approach and camera axes, each pose flagged by rule 5's statics (`stow_screen`, its
  vectorised kernel in cad.arm_screen), then the exact rules on the solids (`stow_passes`) in the ranking's order
  (`_rank_key`: open first, the user's lift ARM_STOW_LIFT_DEG, the camera's pitch nearest ARM_STOW_LOOK_DEG, the
  lowest CoM). `stow_weight_gap` gives the
  grams off the gripper for the ARM_STOW_LOOK_DEG camera, or that no pose reaches it.
- The pick (D6): `pick_poses` (hexapod.arm.grasp_ik at each pick target: the poses PickScript holds an item in),
  `pick_clearance_report` (the robot at the walk stance, itself and, but for the jaws, the ground; ARM_SWEEP_CLEAR),
  the path out of the stow and back (`unfold_path`: stow, the unfold waypoint, "above"; `unfold_path_clears`: its
  ARM_COLLISION boxes touch nothing of the robot or of themselves), the item's torques (`item_torques`,
  `held_torque`, `heaviest_item` at the zone's far corners, each joint against its own servo's sustained torque, at
  the tool point or the held item's centre, `held_item_point`, which is the tool point: the twin jaws close on it) and
  the CoM's margin in the six feet's polygon (`pick_com_margin`).
- The mass (D8): `arm_inertial`, the base from its geometry (cad.mass_report) and the links from so101.links: the
  official model's, with the STS3250's extra 19.5 g on the shoulder (spec S1), the twin-jaw parts, the wrist camera
  and its hardware on the gripper link, and the rest pad on the upper arm.
"""
from __future__ import annotations

import copy
import functools
import importlib
import math
from dataclasses import dataclass
from typing import TYPE_CHECKING, Callable, NamedTuple, Sequence

import numpy as np
from build123d import Align, Box, Compound, Cylinder, GeomType, Location, Part, Plane, Shape, Solid, Vector
from OCP.BRepBuilderAPI import (BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon, BRepBuilderAPI_MakeSolid,
                                BRepBuilderAPI_Sewing)
from OCP.gp import gp_Pnt
from OCP.ShapeFix import ShapeFix_Solid
from OCP.TopAbs import TopAbs_SHELL
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS

from cad import params as P
from cad import arm_screen, so101, vendor_parts
from hexapod import arm as shared

if TYPE_CHECKING:
    from cad.checks import Collision, Gap, SweepReport
    from cad.parts.crush_rib import Rib

MM = 1000.0                  # mm per metre: the official model is in metres (not a part dimension)
PAN_STEP_DEG = 1.0           # the shoulder sweep's step over the pan range (spec D2)
PAN_SERVO = "sts3215_03a_v1"  # the pan STS3215's mesh on the official base body
SHOULDER = "shoulder"        # the link that turns on the pan joint
BASE_LABELS = ("arm_base", "arm_base_collar", "arm_pan_servo")   # the arm base's solids in cad.assembly.torso()
FETCH = so101.FETCH          # what writes the official meshes and STEPs
MM_TOL = 1e-6                # mm: a clearance this close under ARM_SWEEP_CLEAR meets it (the STEPs' float noise)
LEAD_PORTS = (0, 1)          # the pan servo's connector ports (cad.leg._plug_boxes' order): the base's lead uses either
RIB_CRUSH_TOL = 0.1          # G1: each crush rib's overlap with the pan servo within this fraction of its design
SLIVER_AREA = 1e-9           # mm^2: a mesh triangle under this (a zero-area sliver: the Fixed Jaw has one) makes no
                             # face
SEW_TOL = 1e-4               # mm: mesh_solid's sewing tolerance (the STLs' shared corners coincide; not a part
                             # dimension)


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


# --- the links' solids: the STEPs, and the twin gripper's parts (its claws among them) ---

def _step_path(mesh: str):
    return so101.STEP_DIR / so101.STEP_FOR_MESH[mesh]


@functools.cache
def step_solid(mesh: str) -> Shape:
    """A mesh's STEP as one solid in its own frame (mm), which is its mesh's frame (vendor_parts.step_solid)."""
    solid = vendor_parts.step_solid(_step_path(mesh))
    if solid is None:
        raise ValueError(f"{_step_path(mesh).name}: no solid with volume in the STEP")
    return solid


def _stl_triangles(path) -> np.ndarray:
    """A binary STL's triangles, (n, 3, 3) in its own units."""
    data = path.read_bytes()
    n = int.from_bytes(data[80:84], "little")
    rec = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    return np.frombuffer(data, dtype=rec, count=n, offset=84)["v"].astype(float)


def _signed_volume(tris) -> float:
    """A closed triangle mesh's volume (its units cubed), by the divergence theorem."""
    t = np.asarray(tris, dtype=float)
    return float(np.einsum("ij,ij->i", t[:, 0], np.cross(t[:, 1], t[:, 2])).sum() / 6)


def _polyhedron(tris) -> Solid:
    """A closed triangle mesh (mm) as a solid: one planar Face per triangle (but the slivers under SLIVER_AREA), sewn
    (SEW_TOL) into its shells, the outer one and any enclosed void's (the Moving Jaw has one), and made one Solid, its
    shells oriented (ShapeFix_Solid)."""
    t = np.asarray(tris, dtype=float)
    area = np.linalg.norm(np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]), axis=1) / 2
    sew = BRepBuilderAPI_Sewing(SEW_TOL)
    for tri in t[area >= SLIVER_AREA]:
        wire = BRepBuilderAPI_MakePolygon(*(gp_Pnt(*map(float, p)) for p in tri), True).Wire()
        sew.Add(BRepBuilderAPI_MakeFace(wire, True).Face())
    sew.Perform()
    make = BRepBuilderAPI_MakeSolid()
    shells = TopExp_Explorer(sew.SewedShape(), TopAbs_SHELL)
    while shells.More():
        make.Add(TopoDS.Shell(shells.Current()))
        shells.Next()
    fix = ShapeFix_Solid(make.Solid())
    fix.Perform()
    return Solid(fix.Solid())


@functools.cache
def mesh_solid(mesh: str) -> Shape:
    """A mesh's solid in its own frame (mm): a stock mesh's is its STEP (step_solid); a twin gripper part's
    (so101.TWIN_MESHES) is its cad.parts module's build().solid (built from the official STEPs, in its mesh's frame:
    the stock follower's for the palm, the stock moving jaw's for each jaw); the wrist camera's (so101.CAMERA_MESHES): the bracket's is
    cad.parts.wrist_cam_bracket's build().solid (in the gripper frame), the Gemini 336's the polyhedron of
    cad.wrist_camera.hull_tris() (ruling R2: the convex hull of its STL, in the camera frame); the rest pad's
    (so101.REST_MESHES) is cad.parts.arm_rest_pad's build().solid (its two solids, in P.ARM_REST_LINK's frame, cut from
    that link's STEPs)."""
    if mesh in so101.TWIN_MESHES or mesh in so101.REST_MESHES or mesh == "wrist_cam_bracket":
        return importlib.import_module(f"cad.parts.{mesh}").build().solid
    if mesh == "gemini_336":
        from cad import wrist_camera
        return _polyhedron(wrist_camera.hull_tris())
    return step_solid(mesh)


def _placements(link: so101.Link) -> list[tuple[str, so101.Mesh]]:
    """The link's meshes that have a solid (a STEP, a twin gripper part, the wrist camera's or
    the rest pad's: mesh_solid), one per placement (the XML lists most meshes twice at one pose, as visual and as
    collision geom), each with its label: the mesh's name, and "<mesh>_2", "<mesh>_3" ... for a mesh placed again on
    the link at another pose, so no two of a link's solids share a label."""
    out, seen, count = [], set(), {}
    for m in link.meshes:
        has_solid = (m.name in so101.STEP_FOR_MESH or m.name in so101.TWIN_MESHES or m.name in so101.CAMERA_MESHES
                     or m.name in so101.REST_MESHES)
        if has_solid and (m.name, m.pos, m.quat) not in seen:
            seen.add((m.name, m.pos, m.quat))
            count[m.name] = count.get(m.name, 0) + 1
            out.append((m.name if count[m.name] == 1 else f"{m.name}_{count[m.name]}", m))
    return out


def _placed(link: so101.Link) -> list[tuple[str, Shape]]:
    """The link's solids (_placements), each its mesh's solid at the mesh pose in the link's frame, by label."""
    return [(label, mesh_solid(m.name).moved(frame(m.pos, m.quat))) for label, m in _placements(link)]


@functools.cache
def _label_meshes() -> dict[tuple[str, str], str]:
    return {(link.name, label): m.name for link in so101.links() for label, m in _placements(link)}


def label_mesh(link: str, label: str) -> str:
    """The mesh (its so101 name, its STL's and STEP's key) that a solid's label on the link stands for: the label
    itself, or "<mesh>" for "<mesh>_2"."""
    return _label_meshes()[(link, label)]


@functools.cache
def _link_solids() -> tuple[tuple[str, tuple[tuple[str, Shape], ...]], ...] | None:
    if not so101.steps_present():
        return None
    return tuple((link.name, tuple(_placed(link))) for link in so101.links() if link.parent is not None)


def link_solids() -> dict[str, list[tuple[str, Shape]]] | None:
    """Per SO-101 link that turns (so101.links()' names, shoulder to jaw B): its solids in the link's frame (mm), each
    labelled by its mesh's name, a repeated mesh's later placements "<mesh>_2" ... (`label_mesh` gives the mesh back):
    the STEPs and the twin gripper's parts, its claws among them (mesh_solid). None when the STEPs aren't in cad/vendor
    (FETCH) or the camera's STLs aren't in its assets (so101.steps_present asks for both). The base link's stock parts are left out: the
    hexapod's arm base replaces them (`stock_base` places them)."""
    solids = _link_solids()
    return None if solids is None else {name: list(items) for name, items in solids}


def stock_base(pan_z: float | None = None) -> dict[str, Shape] | None:
    """The stock base link's STEP solids (Base_SO101, Base_motor_holder_SO101 and the pan STS3215, by mesh name) in
    the torso frame, where mount_location(pan_z) puts the base; None without the official STEPs
    (so101.official_steps_present)."""
    if not so101.official_steps_present():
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


def pan_bottom_chamfer() -> float:
    """Measured from the STS3215 STEP (servo frame): how far above the seat (the far end's underside, at the bottom
    case holes' mouths) the housing's flat sides and far end start, so where it is full width (ARM_PAN_BOTTOM_CHAMFER:
    below it the bottom edge is chamfered, and the tower's crush ribs stop there, G1)."""
    far, half = pan_housing_extent()
    seat = min(h[2] for h in P.STS3215_GEOM.case_holes)
    starts = []
    for f in vendor_parts.load("sts3215").solid.faces():
        if f.geom_type != GeomType.PLANE:
            continue
        n, vs = f.normal_at(), f.vertices()
        side = abs(abs(n.Y) - 1) < 1e-9 and all(abs(abs(v.Y) - half) < 1e-3 for v in vs)
        end = abs(n.X - 1) < 1e-9 and all(abs(v.X - far) < 1e-3 for v in vs)
        if side or end:
            starts.append(min(v.Z for v in vs))
    return max(starts) - seat


def _pan_servo_solid(pan_z: float | None) -> Shape:
    """The pan STS3215 (its STEP) at pan_servo_location(pan_z)."""
    return vendor_parts.load("sts3215").solid.moved(pan_servo_location(pan_z))


def servo_fit_overlaps(pan_z: float | None = None) -> list[tuple[str, float]]:
    """(part, mm^3) for each base part overlapping the pan STS3215 (its STEP, at pan_servo_location) by CLEAR_VOL or
    more, less its crush ribs' overlap (G1: rib_crush_problems holds each of those to its design): the servo seats on
    the tower and clears the collar and the tower's walls by SERVO_CLEAR but for the ribs."""
    from cad.parts import arm_base, arm_base_collar, crush_rib
    from cad.paths import hits
    servo = _pan_servo_solid(pan_z)
    out = []
    for mod in (arm_base, arm_base_collar):
        part = mod.make(_pan_z(pan_z))
        v = hits(part.solid, servo) - sum(hits(crush_rib.solid(r), servo) for r in mod.ribs(_pan_z(pan_z)))
        if v >= P.CLEAR_VOL:
            out.append((part.name, round(v, 3)))
    return out


def rib_crush_problems(pan_z: float | None = None) -> list[tuple[str, float, float]]:
    """(rib, measured mm^3, designed mm^3) for each crush rib of the base and the collar (G1) whose overlap with the
    pan STS3215 (its STEP, at pan_servo_location) is off its designed crush (cad.parts.crush_rib.designed_crush: what
    stands past the housing's nominal face) by more than RIB_CRUSH_TOL of it: a rib on a round or a chamfer of the
    housing, or off its end, crushes less."""
    from cad.parts import arm_base, arm_base_collar, crush_rib
    from cad.paths import hits
    servo, out = _pan_servo_solid(pan_z), []
    for r in arm_base.ribs(_pan_z(pan_z)) + arm_base_collar.ribs(_pan_z(pan_z)):
        v, want = hits(crush_rib.solid(r), servo), crush_rib.designed_crush(r)
        if abs(v - want) > RIB_CRUSH_TOL * want:
            out.append((r.label, round(v, 3), round(want, 3)))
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


# --- the pan servo's grip (G1 of the 2026-12-02 grip and STS3250 design) ---

def pan_tipping_moments() -> tuple[float, float]:
    """N*m: the largest |moment| over the pick poses (pick_poses) about the torso's x axis (roll) and about its y axis
    (pitch), through the pan output, of the weight on the pan servo's output: the links it turns (so101.links(), the
    shoulder lift's STS3250 included, posed by hexapod.arm.link_transforms) and ARM_ITEM_MASS_G at the held item's
    centre (held_item_point). The base link stands on the tower with the servo, so it isn't in it."""
    mx = my = 0.0
    for _, r in pick_poses():
        frames = shared.link_transforms(r.q)
        o = frames[SHOULDER][:3, 3]                     # the shoulder frame's origin: the pan output
        loads = [(l.inertial.mass, frames[l.name][:3, :3] @ np.asarray(l.inertial.com) + frames[l.name][:3, 3])
                 for l in _links().values() if l.parent is not None]
        loads.append((item_kg(), held_item_point(r.q)))
        m = sum(np.cross(p - o, (0.0, 0.0, -kg * shared.GRAVITY)) for kg, p in loads)
        mx, my = max(mx, abs(float(m[0]))), max(my, abs(float(m[1])))
    return mx, my


def _rib_groups() -> dict[str, list[Rib]]:
    """The crush ribs by the housing face they bear on, from their labels: "collar near end", "collar +y" and
    "collar -y" round the servo's output end, "tower rear", "tower +y" and "tower -y" round its far end."""
    from cad.parts import arm_base, arm_base_collar
    out: dict[str, list[Rib]] = {}
    for part, mod in (("collar", arm_base_collar), ("tower", arm_base)):
        for r in mod.ribs(P.ARM_BASE_PAN_Z):
            face = r.label.split()[1]                   # its wall: +y, -y, near (the collar's) or rear (the tower's)
            out.setdefault(f"{part} {'near end' if face == 'near' else face}", []).append(r)
    return out


def _mid_z(ribs: Sequence[Rib]) -> float:
    """The ribs' mean mid-height (torso z, mm)."""
    return sum(r.plane.origin.Z + r.plane.x_dir.Z * r.length / 2 for r in ribs) / len(ribs)


def _bearing_area(r: Rib) -> float:
    """mm^2: a crush rib's face on the housing once crushed, its section on the housing's nominal face (SERVO_CLEAR off
    its wall). Past the lead-in that section is CRUSH_RIB_W * FIT_CRUSH / CRUSH_RIB_H wide (the triangle FIT_CRUSH
    under its apex). Over the lead-in the apex rises linearly off the wall, so it passes the face x0 = CRUSH_RIB_LEAD *
    SERVO_CLEAR / CRUSH_RIB_H in, and at x the section is CRUSH_RIB_W * (1 - x0 / x) wide: that stretch adds its
    integral, CRUSH_RIB_W * (lead - x0 - x0 ln(lead / x0)), not the full width."""
    w, h, lead = P.CRUSH_RIB_W, P.CRUSH_RIB_H, P.CRUSH_RIB_LEAD
    x0 = lead * P.SERVO_CLEAR / h                       # where the lead-in's apex passes the housing's face
    return w * P.FIT_CRUSH / h * (r.length - lead) + w * (lead - x0 - x0 * math.log(lead / x0))


def _grip_forces() -> tuple[float, float]:
    """N: the side load on each end's crush ribs at SHOCK_FACTOR times the worst pick's pitch and roll
    (pan_tipping_moments): each moment is a couple between the collar's ribs and the tower's, their mid-heights
    apart."""
    from cad.parts import arm_base, arm_base_collar
    mx, my = pan_tipping_moments()
    dz = _mid_z(arm_base_collar.ribs(P.ARM_BASE_PAN_Z)) - _mid_z(arm_base.ribs(P.ARM_BASE_PAN_Z))
    return P.SHOCK_FACTOR * my * MM / dz, P.SHOCK_FACTOR * mx * MM / dz


def grip_stresses() -> dict[str, float]:
    """MPa per group of crush ribs (_rib_groups): the bearing stress on their crushed faces (_bearing_area) at
    SHOCK_FACTOR times the worst pick's tipping. The end faces (the collar's near end, the tower's rear) take the
    pitch's couple, each side the roll's (_grip_forces)."""
    pitch, roll = _grip_forces()
    return {g: (roll if g.split()[1] in ("+y", "-y") else pitch) / sum(map(_bearing_area, ribs))
            for g, ribs in _rib_groups().items()}


def pan_twist_couple() -> tuple[float, float, float]:
    """The pan servo's own twist about the pan axis on its crush ribs (G1: they hold it from twisting), as (N*m, mm,
    N): the pan STS3215's stall torque (hexapod.config.arm_servo), whose reaction its case pushes into the housing;
    the lever of the couple the side ribs hold it with, from the collar's side ribs' mean x to the tower's
    (_rib_groups); and the side load on each side group, torque over that lever. Stall is the servo's ceiling, so no
    SHOCK_FACTOR."""
    from hexapod.config import arm_servo
    groups = _rib_groups()
    x = {part: float(np.mean([r.plane.origin.X for s in ("+y", "-y") for r in groups[f"{part} {s}"]]))
         for part in ("collar", "tower")}
    torque, lever = arm_servo("shoulder_pan").stall_torque, x["collar"] - x["tower"]
    return torque, lever, torque * MM / lever


def twist_stresses() -> dict[str, float]:
    """MPa per side group of crush ribs (_rib_groups' +y and -y, the collar's and the tower's): the bearing stress on
    their crushed faces (_bearing_area) with each taking the whole side load of the pan's stall twist
    (pan_twist_couple). An upper bound: the end ribs and the case screws share that twist."""
    force = pan_twist_couple()[2]
    return {g: force / sum(map(_bearing_area, ribs)) for g, ribs in _rib_groups().items()
            if g.split()[1] in ("+y", "-y")}


def collar_slip() -> tuple[float, float]:
    """N: the larger side load on the collar's ribs (_grip_forces), which its bolts' clamp must hold by friction on
    the tower, and that friction: M3_CLAMP_N per bolt (cad.parts.arm_base.collar_bolts) times PETG_FRICTION."""
    from cad.parts import arm_base
    return max(_grip_forces()), len(arm_base.collar_bolts()) * P.M3_CLAMP_N * P.PETG_FRICTION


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


def _shoulder_solids() -> list[tuple[str, Shape]]:
    """The shoulder link's solids (link_solids' labels), from its STEPs alone: the shoulder's checks need no other."""
    return _placed(_links()[SHOULDER])


@functools.cache
def _shoulder_preps():
    from cad import checks
    return tuple((name, checks._prep(s)) for name, s in _shoulder_solids())


def _shoulder_items(deg: float, pan_z: float):
    from cad import checks
    q = [math.radians(deg)] + [0.0] * (len(so101.joint_names()) - 1)
    loc = link_locations(q, pan_z)[SHOULDER]
    return [checks._Item(f"{SHOULDER} {name}", prep, loc, "arm", SHOULDER, False) for name, prep in _shoulder_preps()]


def _lead_items(pan_z: float, from_corner: bool):
    from cad import checks
    return [checks._Item(f"arm_pan_servo lead (port {port})", checks._prep(_pan_lead(port, pan_z, from_corner)),
                         Location(), "arm", "base", False) for port in LEAD_PORTS]


def official_steps_missing() -> str:
    """'' with every STEP of so101.STEP_FOR_MESH in cad/vendor (so101.official_steps_present: what the checks on the
    stock parts alone need, the base's and the shoulder's), else what's missing and how to get it: the SO-101's STEPs
    from `FETCH`, the STS3215's (cad/vendor/STS3215_03a.step) per cad/vendor/MANIFEST.md."""
    missing = [rel for rel in so101.STEP_FOR_MESH.values() if not (so101.STEP_DIR / rel).is_file()]
    out = []
    if any(not rel.startswith("..") for rel in missing):
        out.append(f"the SO-101 STEPs aren't in cad/vendor/so101/step: {FETCH}")
    if any(rel.startswith("..") for rel in missing):
        out.append("cad/vendor/STS3215_03a.step is missing (cad/vendor/MANIFEST.md)")
    return "; ".join(out)


def steps_missing() -> str:
    """'' with every file the whole arm's solids need (so101.steps_present: the official STEPs, which the twin
    gripper's parts and their claws are built from, and the camera's STLs), else what's missing and how to get it:
    official_steps_missing(), and the camera's STLs (so101.CAMERA_FETCH)."""
    out = [official_steps_missing()]
    if not so101.camera_present():
        out.append(f"the wrist camera's STLs aren't in cad/vendor/so101/assets: {so101.CAMERA_FETCH}")
    return "; ".join(t for t in out if t)


def _need_steps() -> None:
    if (text := steps_missing()):
        raise FileNotFoundError(text)


def _need_official_steps() -> None:
    if (text := official_steps_missing()):
        raise FileNotFoundError(text)


@functools.lru_cache(maxsize=16)
def _sweep(pan_z: float, degs: tuple[float, ...], cap: float) -> ShoulderSweep:
    from cad import checks
    _need_official_steps()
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
    +-range_deg (default ARM_PAN_RANGE_DEG) every PAN_STEP_DEG, both ends. Needs the official STEPs (FETCH) alone."""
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
    _need_official_steps()
    leads, sweep = _lead_items(pan_z, from_corner), checks._Sweep(P.CLEARANCE_CAP)
    for deg in degs:
        sweep.add(_pose(deg), [(a, b) for a in _shoulder_items(deg, pan_z) for b in leads])
    return sweep.run().closest


def lead_gap(pan_z: float | None = None, range_deg: float | None = None, from_corner: bool = False) -> Gap:
    """The closest the shoulder link comes to the pan lead (pan_lead, either port) over +-range_deg (default
    ARM_PAN_RANGE_DEG) every PAN_STEP_DEG, up to CLEARANCE_CAP: the shoulder sweep holds it to ARM_SWEEP_CLEAR. Needs
    the official STEPs (FETCH)."""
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
    solid = dict(_shoulder_solids())[shoulder_item.removeprefix(f"{SHOULDER} ")]
    common = solid.moved(link_locations(q, pan_z)[SHOULDER]).intersect(plug)
    common = [] if common is None else list(common) if isinstance(common, list) else [common]
    if not common:
        return 0.0
    size = Compound(common).bounding_box().size
    return min(size.X, size.Y, size.Z)


@functools.lru_cache(maxsize=4)
def _plug_sweep(pan_z: float, degs: tuple[float, ...]) -> PlugSweep:
    from cad import checks, leg
    _need_official_steps()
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
    the official STEPs (FETCH)."""
    r = P.ARM_PAN_RANGE_DEG if range_deg is None else float(range_deg)
    return _plug_sweep(_pan_z(pan_z), _degs(r))


# --- the whole arm: its links' solids as sweep items, and the robot round it (spec D5, D6) ---

STOW_STEP_DEG = 5.0                  # the stow search's grid step on the lift (spec D5; ruling SR3)
STOW_FLEX_STEP_DEG = 1.0             # its grid step on the wrist flex (ruling SR3), so the camera's pitch can land
                                     # within half of it of the ranking's aim (ARM_STOW_LOOK_DEG); the elbow is the seat
STOW_ROLLS_DEG = (-90.0, 0.0, 90.0)  # the wrist roll angles it tries, measured from the level gripper (stow_rolls_deg):
                                     # it must hold +-90, the rolls at which the camera (its right-angle plug) keeps
                                     # D5's |y| band (rulings P14, SR3)
STOW_ROLL_DIGITS = 2                 # stow_rolls_deg rounds its rolls to this many decimals (ARM_STOW_DEG's are)
STOW_PAN_DEG = 0.0                   # the stowed pan: straight ahead
WEIGHT_GAP_MAX_G = 500.0             # g: stow_weight_gap takes up to this off the gripper's tool point (ruling SR5)
WEIGHT_GAP_STEP_G = 1.0              # g: it scans the grams up from 0 by this (ruling S5-4: too much off fails rule 5
                                     # again, so the pass set is bounded above and can't be bisected from the top)
WEIGHT_GAP_TOL_G = 0.1               # g: then it bisects the first passing step to this
RANK_DIGITS = 9                      # _rank_key rounds |pitch - ARM_STOW_LOOK_DEG| to this many decimals: poses with
                                     # one lift + seat + flex share a pitch to float noise (1e-14); the CoM ranks them
LOOK_TESS = (0.1, 0.1)               # the look-ahead's blockers' tessellation (spec C4): mm off the surface, rad
                                     # between facets
LOOK_LEGS = ("gait", "stance")       # the look-ahead's readings of the legs (spec C4): over the walk gait at every coxa
                                     # angle (stow_leg_poses, D5's), or at the walk stance alone (the looser one)
LOOK_CAMERA = "gemini_336"           # the camera's own solid: the look-ahead's rays start at its lens, so it hides none
GROUND_SLAB = (2000.0, 10.0)         # mm: the pick sweep's ground, a slab this wide and thick (not a part dimension)
JAW_MESHES = ("gripper_jaw_a", "gripper_jaw_b", "gripper_claw")   # the twin gripper's jaws and their claws: exempt
                                     # from the ground in the pick sweep (F7; their tips' height is G11's, spec F4)
UNFOLD_STEP_DEG = 1.0                # unfold_path's samples: no joint turns more than this from one to the next
G_PER_KG = 1000.0


def _mesh(item_name: str) -> str:
    """An arm item's mesh name (the item is "<link> <label>": label_mesh)."""
    return label_mesh(*item_name.split(" ", 1))


_adjacent = shared.adjacent     # links that share a joint (or one link): their contact isn't checked, as in the sim


@functools.cache
def _arm_preps():
    from cad import checks
    return tuple((link, label, checks._prep(s)) for link, items in link_solids().items() for label, s in items)


def _arm_items(q_rad: Sequence[float]):
    """Every turning link's solids (link_solids) at q_rad as sweep items, named "<link> <label>", part the link."""
    from cad import checks
    locs = link_locations(q_rad)
    return [checks._Item(f"{link} {label}", prep, locs[link], "arm", link, False) for link, label, prep in _arm_preps()]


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

def sustained_torques() -> np.ndarray:
    """N*m per arm joint, in ARM_JOINTS order: its own servo's sustained torque (hexapod.arm.sustained_torques)."""
    return shared.sustained_torques()


def stow_torque_limits() -> np.ndarray:
    """N*m per arm joint: what the stowed arm may need of each servo, ARM_STOW_TORQUE_FRAC of its sustained torque
    (hexapod.arm.stow_torque_limits)."""
    return shared.stow_torque_limits()


def closed_gripper_deg() -> float:
    """The stowed gripper (closed, spec D5): the gripper range's closed end (hexapod.arm.joint_limits:
    TWIN_GRIPPER_RANGE_DEG), rounded into the range to 0.1 deg."""
    return math.ceil(math.degrees(shared.joint_limits()[-1, 0]) * 10 - 1e-9) / 10


def open_gripper_deg() -> float:
    """The stowed gripper fully open (ruling SR10): the gripper range's open end, rounded into the range to 0.1 deg (as
    closed_gripper_deg rounds the closed end)."""
    return math.floor(math.degrees(shared.joint_limits()[-1, 1]) * 10 + 1e-9) / 10


@functools.lru_cache(maxsize=64)
def _stow_sweep(q: tuple[float, ...], cap: float) -> SweepReport:
    from cad import checks
    _need_steps()
    items = _arm_items(np.radians(q))
    sweep = checks._Sweep(cap)
    sweep.add(f"stow {_q_text(q)}", _arm_pairs(items, _stow_robot()))
    return sweep.run()


def stow_report(q_deg: Sequence[float], cap: float | None = None) -> SweepReport:
    """The arm's solids (link_solids) at q_deg against everything of the robot: the body's solids and keep-outs, the
    arm base and the pan lead (but the shoulder, whose sweep D2 holds), the legs over the walk gait at every coxa angle
    (stow_leg_poses), and itself (links that don't share a joint). Measured up to cap (default CLEARANCE_CAP); D5 holds
    it to ARM_STOW_CLEAR (sweep_clears(report, ARM_STOW_CLEAR)). Needs the STEPs (FETCH)."""
    return _stow_sweep(_q_key(q_deg), P.CLEARANCE_CAP if cap is None else float(cap))


@functools.lru_cache(maxsize=None)
def _stow_extents(q: tuple[float, ...]) -> tuple[tuple[str, tuple[float, str] | None], ...]:
    _need_steps()
    locs = link_locations(np.radians(np.asarray(q, dtype=float)))
    boxes = [(link, f"{link} {label}", s.moved(locs[link]).bounding_box())
             for link, items in link_solids().items() for label, s in items]

    def wide(bb) -> float:
        return max(-bb.min.Y, bb.max.Y)
    grip, jaw = so101.GRIPPER_LINKS, so101.JAW_LINKS
    return (("min_z", min((bb.min.Z, n) for _, n, bb in boxes)),
            ("max_x", max((bb.max.X, n) for link, n, bb in boxes if link not in grip)),
            ("gripper_max_x", max((bb.max.X, n) for link, n, bb in boxes if link in grip)),
            ("max_abs_y", max((wide(bb), n) for link, n, bb in boxes if link not in jaw)),
            ("jaw_max_abs_y", max((wide(bb), n) for link, n, bb in boxes if link in jaw)),
            ("jaw_wide_min_z", min(((bb.min.Z, n) for link, n, bb in boxes
                                    if link in jaw and wide(bb) > P.ARM_STOW_HALF_Y), default=None)))


def stow_extents(q_deg: Sequence[float]) -> dict[str, tuple[float, str] | None]:
    """The arm's solids (link_solids) at q_deg (their bounding boxes, torso frame), each extent with its solid
    ("<link> <label>"): "min_z" the lowest z; "max_x" the largest x of the links but so101.GRIPPER_LINKS,
    "gripper_max_x" theirs; "max_abs_y" the largest |y| of the links but so101.JAW_LINKS, "jaw_max_abs_y" theirs;
    "jaw_wide_min_z" the lowest z of the jaw links' solids that reach past +-ARM_STOW_HALF_Y, None where none does
    (rule 4, F1). Cached by the pose (_q_key): stow_search's failure (_no_stow) holds every screen pose to the box
    again. Needs the STEPs (FETCH)."""
    return dict(_stow_extents(_q_key(q_deg)))


def stow_front_x() -> float:
    """mm: the front feet's x at the walk stance (hexapod.arm.front_feet_x), D5's box's front."""
    return shared.front_feet_x() * MM


def stow_box_problems(q_deg: Sequence[float]) -> list[str]:
    """What breaks the stow's box (rule 4 of the 2026-12-04 fold design, with F1) at q_deg, if anything:
    - an arm solid under the top plate (BODY_TOP_Z);
    - one of the gripper links' (so101.GRIPPER_LINKS: the gripper and what rides on it) more than ARM_STOW_FRONT_REACH
      past the front feet (stow_front_x), or another link's ahead of them;
    - one but the jaw links' (so101.JAW_LINKS) farther than ARM_STOW_HALF_Y from the centre line, or a jaw link's
      farther than ARM_STOW_JAW_HALF_Y;
    - a jaw link's solid past +-ARM_STOW_HALF_Y with its lowest z under the legs' top (cad.body.leg_max_z) +
      ARM_STOW_CLEAR.
    Needs the STEPs (FETCH)."""
    e, out, front = stow_extents(q_deg), [], stow_front_x()
    (z, low), (x, ahead), (gx, grip) = e["min_z"], e["max_x"], e["gripper_max_x"]
    (y, side), (jy, jaw), wide = e["max_abs_y"], e["jaw_max_abs_y"], e["jaw_wide_min_z"]
    if z < P.BODY_TOP_Z:
        out.append(f"{low} under the top plate: z {z:.2f} < {P.BODY_TOP_Z:g}")
    if x > front:
        out.append(f"{ahead} ahead of the front feet: x {x:.2f} > {front:.2f}")
    if gx > front + P.ARM_STOW_FRONT_REACH:
        out.append(f"{grip} too far out: x {gx:.2f} > the front feet {front:.2f} + ARM_STOW_FRONT_REACH "
                   f"{P.ARM_STOW_FRONT_REACH:g}")
    if y > P.ARM_STOW_HALF_Y:
        out.append(f"{side} out to |y| {y:.2f} > ARM_STOW_HALF_Y {P.ARM_STOW_HALF_Y:g}")
    if jy > P.ARM_STOW_JAW_HALF_Y:
        out.append(f"{jaw} out to |y| {jy:.2f} > ARM_STOW_JAW_HALF_Y {P.ARM_STOW_JAW_HALF_Y:g}")
    if wide is not None:
        from cad import body
        legs = body.leg_max_z()
        if wide[0] < legs + P.ARM_STOW_CLEAR:
            out.append(f"{wide[1]} past |y| {P.ARM_STOW_HALF_Y:g} down to z {wide[0]:.2f} < the legs' top {legs:.2f} "
                       f"+ ARM_STOW_CLEAR {P.ARM_STOW_CLEAR:g}")
    return out


def stow_reach_mm(q_deg: Sequence[float]) -> float:
    """mm: how far the gripper links' solids reach past the front feet at q_deg (stow_extents' "gripper_max_x" less
    stow_front_x; rule 4 holds it to ARM_STOW_FRONT_REACH). Needs the STEPs (FETCH)."""
    return stow_extents(q_deg)["gripper_max_x"][0] - stow_front_x()


DOWN_TOL = 1e-9          # an axis points down only where its z is under -DOWN_TOL: the level pose's float noise (z
                         # -7.5e-16) isn't down (pre-flight F3)


def approach_axis(q_deg: Sequence[float]) -> np.ndarray:
    """The gripper's approach axis with the arm at q_deg (a unit vector, torso frame): the gripper link's -z, which is
    the tool site's x (hexapod.arm's approach axis, out of the jaws). Kinematics alone: no STEPs."""
    t = shared.link_transforms(np.radians(np.asarray(q_deg, dtype=float)))[arm_screen.APPROACH_LINK]
    return -t[:3, 2]


def forward_ok(axis: Sequence[float]) -> bool:
    """Rule 2 of the 2026-12-04 fold design (the stow points forward): the approach axis points down (z under
    -DOWN_TOL, F3) and, in plan view, lies within ARM_STOW_APPROACH_YAW_DEG of +x, at any pitch."""
    x, y, z = (float(v) for v in axis)
    return z < -DOWN_TOL and abs(math.degrees(math.atan2(y, x))) <= P.ARM_STOW_APPROACH_YAW_DEG


# --- the stowed camera's look-ahead (spec C4 of the 2026-12-03 wrist-camera design) ---

@dataclass(frozen=True)
class LookAhead:
    """The stowed camera's look-ahead view with the arm at a pose (spec C4; look_ahead)."""
    ok: bool           # the rule: the axis looks ahead (wrist_camera.look_axis_ok), every point in view, none blocked
    yaw_deg: float     # deg: the RGB optical axis's plan view from +x, counter-clockwise
    down: bool         # whether that axis points down
    points: int        # the ground points (look_ground_points)
    out_of_view: int   # of them, those outside the RGB lens's field of view (P.CAMERA_RGB_FOV_DEG)
    blocked: int       # of those in view, those whose ray something of the robot crosses (_look_blockers)
    worst: str         # the item that hides the most of them ("" where none is hidden): an arm solid "<link> <label>"
                       # or a robot item's name (a leg's solid at any of its poses)


def _look_frame(q_deg: Sequence[float]) -> tuple[np.ndarray, np.ndarray]:
    """The RGB lens's centre (mm) and the camera's axes as columns (z the optical axis), torso frame, with the arm at
    q_deg: so101.wrist_cam()'s lens frame on its link, placed by hexapod.arm.link_transforms."""
    link, pos, quat = so101.wrist_cam()
    t = shared.link_transforms(np.radians(np.asarray(q_deg, dtype=float)))[link]
    return (t[:3, :3] @ np.asarray(pos) + t[:3, 3]) * MM, t[:3, :3] @ shared._quat_matrix(quat)


def look_axis(q_deg: Sequence[float]) -> np.ndarray:
    """The RGB lens's optical axis (a unit vector, torso frame) with the arm at q_deg (spec C4)."""
    return _look_frame(q_deg)[1][:, 2]


def _down_deg(axis: Sequence[float]) -> float:
    """deg: a unit axis's angle below horizontal (down positive)."""
    return math.degrees(math.asin(float(np.clip(-axis[2], -1.0, 1.0))))


def look_pitch_deg(q_deg: Sequence[float]) -> float:
    """deg: the camera's pitch with the arm at q_deg, its RGB optical axis (look_axis) below horizontal (down
    positive). The stow search's ranking aims it at ARM_STOW_LOOK_DEG (rule 2)."""
    return _down_deg(look_axis(q_deg))


@functools.cache
def look_ground_points() -> np.ndarray:
    """The ground ahead that the stowed camera must see (spec C4): (n, 3), mm, torso frame, at the walk stance's ground
    (z = -WALK_HEIGHT), x from stow_front_x() + CAMERA_LOOK_X[0] to + CAMERA_LOOK_X[1] and y from -CAMERA_LOOK_HALF_Y to
    +CAMERA_LOOK_HALF_Y, every CAMERA_LOOK_GRID, ends included (16 x 7 = 112), x outermost. Cached, read-only."""
    grid = P.CAMERA_LOOK_GRID

    def steps(lo: float, hi: float) -> np.ndarray:
        return lo + grid * np.arange(math.floor((hi - lo) / grid + 1e-9) + 1)
    x, y = np.meshgrid(steps(*(stow_front_x() + v for v in P.CAMERA_LOOK_X)),
                       steps(-P.CAMERA_LOOK_HALF_Y, P.CAMERA_LOOK_HALF_Y), indexing="ij")
    pts = np.column_stack([x.ravel(), y.ravel(), np.full(x.size, -P.WALK_HEIGHT)])
    pts.setflags(write=False)
    return pts


def _look_rays(q_deg: Sequence[float]) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """The look-ahead's rays with the arm at q_deg, torso frame, mm: (the RGB optical axis, the rays' starts (n, 3) and
    ends (n, 3), whether each end is in the RGB lens's view (n,)). A ray runs from wrist_camera.RAY_START out along the
    axis from the lens, as the grasp view's do, to its ground point (look_ground_points); a point is in view by its
    direction from the lens in the camera's axes (wrist_camera.in_view, P.CAMERA_RGB_FOV_DEG)."""
    from cad import wrist_camera
    lens, axes = _look_frame(q_deg)
    pts = look_ground_points()
    view = wrist_camera.in_view((pts - lens) @ axes, P.CAMERA_RGB_FOV_DEG)
    return axes[:, 2], np.repeat([lens + wrist_camera.RAY_START * axes[:, 2]], len(pts), axis=0), pts, view


_LOOK_TRIS: dict[int, tuple[object, np.ndarray, np.ndarray]] = {}


def _prep_tris(prep) -> tuple[np.ndarray, np.ndarray]:
    """A sweep item's shape (its cad.checks._Prep) tessellated (LOOK_TESS) in its own frame, once per shape: its
    triangles (n, 3, 3), Z-ordered (wrist_camera._coherent: segments_hit's runs stay tight under any placement), and
    their box's corners (8, 3). A copy is tessellated: the cached shape keeps its own mesh."""
    hit = _LOOK_TRIS.get(id(prep))
    if hit is None:
        from cad import wrist_camera
        verts, tris = copy.deepcopy(Shape.cast(prep.topo)).tessellate(*LOOK_TESS)
        v = np.array([(p.X, p.Y, p.Z) for p in verts]).reshape(-1, 3)
        t = wrist_camera._coherent(v[np.array(tris, dtype=int).reshape(-1, 3)])
        lo, hi = (v.min(0), v.max(0)) if len(v) else (np.zeros(3), np.zeros(3))
        hit = _LOOK_TRIS[id(prep)] = (prep, t, arm_screen.CORNER_SIGNS * (hi - lo) / 2 + (hi + lo) / 2)
    return hit[1], hit[2]


def _by_matrix(points: np.ndarray, m: np.ndarray) -> np.ndarray:
    """Points or triangles moved by m (3x4, mm: a sweep item's matrix)."""
    return points @ m[:, :3].T + m[:, 3]


def _look_legs(legs: str) -> str:
    if legs not in LOOK_LEGS:
        raise ValueError(f"legs is one of {LOOK_LEGS}, not {legs!r}")
    return legs


@functools.cache
def _look_robot(legs: str) -> tuple[tuple, np.ndarray, np.ndarray]:
    """The robot's items that can hide the stowed camera's view (spec C4): the non-keep-out items of _stow_robot() for
    "gait" (the body's solids and the legs at every stow_leg_poses pose) or of _pick_robot() for "stance" (the legs at
    the walk stance alone), and the arm base's (_base_items: its solids and the pan lead, which stow_report also
    holds the arm to). (the items, their triangles' boxes' low corners (n, 3) and high ones (n, 3)), torso frame, mm."""
    robot = _stow_robot() if _look_legs(legs) == "gait" else _pick_robot()
    items = tuple(it for it in robot + _base_items() if not it.keep_out)
    corners = np.array([_by_matrix(_prep_tris(it.prep)[1], it.m) for it in items])
    return items, corners.min(1), corners.max(1)


def _boxes_crossed(starts: np.ndarray, ends: np.ndarray, lo: np.ndarray, hi: np.ndarray) -> np.ndarray:
    """(m,) bool: whether any segment starts[i] -> ends[i] meets each box [lo[j], hi[j]] (wrist_camera._crosses_box,
    the slab test), the boxes that miss the segments' own box dropped first."""
    from cad import wrist_camera
    out = ((lo <= np.maximum(starts.max(0), ends.max(0))) & (hi >= np.minimum(starts.min(0), ends.min(0)))).all(1)
    idx = np.flatnonzero(out)
    if len(idx):
        n = len(starts)
        met = wrist_camera._crosses_box(np.tile(starts, (len(idx), 1)), np.tile(ends - starts, (len(idx), 1)),
                                        np.repeat(lo[idx], n, axis=0), np.repeat(hi[idx], n, axis=0))
        out[idx] = met.reshape(len(idx), n).any(1)
    return out


def _look_parts(q_deg: Sequence[float], legs: str = "gait") -> tuple[tuple[str, np.ndarray], ...]:
    """(name, triangles (n, 3, 3), torso frame, mm) of each item that can hide the stowed camera's view with the arm at
    q_deg (spec C4): the arm's solids at q_deg but the camera's own (LOOK_CAMERA; its bracket stays), named
    "<link> <label>" and placed by their link's frame (hexapod.arm.link_transforms), and _look_robot(legs)'s, placed by
    their item's matrix; each its shape's tessellation (_prep_tris, once per shape). Only the items whose triangles'
    box one of the look-ahead's rays crosses (_look_rays, to every ground point, in view or not): no other can hide a
    point. Needs the STEPs (FETCH)."""
    _need_steps()
    _, starts, ends, _ = _look_rays(q_deg)
    t = shared.link_transforms(np.radians(np.asarray(q_deg, dtype=float)))
    own = []
    for link, label, prep in _arm_preps():
        if label_mesh(link, label) != LOOK_CAMERA:
            m = t[link][:3].copy()
            m[:, 3] *= MM
            own.append((f"{link} {label}", prep, m))
    items, lo, hi = _look_robot(legs)
    named = own + [(it.name, it.prep, it.m) for it in items]
    own_corners = np.array([_by_matrix(_prep_tris(prep)[1], m) for _, prep, m in own])
    keep = _boxes_crossed(starts, ends, np.vstack([own_corners.min(1), lo]), np.vstack([own_corners.max(1), hi]))
    return tuple((named[k][0], _by_matrix(_prep_tris(named[k][1])[0], named[k][2])) for k in np.flatnonzero(keep))


def _look_blockers(q_deg: Sequence[float], legs: str = "gait") -> np.ndarray:
    """(n, 3, 3) torso-frame mm triangles of everything that can hide the stowed camera's view with the arm at q_deg
    (spec C4): _look_parts' together (the arm's solids but the camera's own; the robot's non-keep-out items, the legs
    by `legs`: "gait" at every stow_leg_poses pose, "stance" at the walk stance alone; the arm base). Needs the STEPs
    (FETCH)."""
    parts = _look_parts(q_deg, legs)
    return np.concatenate([t for _, t in parts]) if parts else np.zeros((0, 3, 3))


def _most_hidden(parts: Sequence[tuple[str, np.ndarray]], starts: np.ndarray, ends: np.ndarray) -> str:
    """The name of the part of parts ((name, triangles (n, 3, 3)), _look_parts' form; the parts of one name counted as
    one) that crosses the most of the rays starts -> ends (wrist_camera.segments_hit), the first on a tie; "" where
    none crosses one. _hides_most's, and cad.carry.carry_look's with the held item among the parts."""
    from cad import wrist_camera
    hidden: dict[str, np.ndarray] = {}
    for name, tris in parts:
        hit = wrist_camera.segments_hit(starts, ends, tris)
        hidden[name] = hidden[name] | hit if name in hidden else hit
    name, most = max(((n, int(h.sum())) for n, h in hidden.items()), key=lambda c: c[1], default=("", 0))
    return name if most else ""


def _hides_most(q_deg: Sequence[float], legs: str, starts: np.ndarray, ends: np.ndarray) -> str:
    """The name of _look_parts' item (a leg's solid at any of its poses counted as one) that crosses the most of the
    rays starts -> ends (_most_hidden), the first on a tie; "" where none crosses one."""
    return _most_hidden(_look_parts(q_deg, legs), starts, ends)


def look_ahead(q_deg: Sequence[float], legs: str = "gait") -> LookAhead:
    """The stowed camera's look-ahead view with the arm at q_deg (spec C4): its RGB optical axis (look_axis) must look
    ahead (wrist_camera.look_axis_ok: down, and in plan view within CAMERA_LOOK_YAW_MAX_DEG of +x), every ground point
    (look_ground_points) must be inside the RGB lens's view, and no ray to one may cross anything of the robot
    (_look_blockers: the arm's solids but the camera's own, the body, the arm base and the legs, read by `legs`: "gait",
    D5's walk gait at every coxa angle, or "stance", the walk stance alone, the looser reading spec C4 offers the user).
    The rays (_look_rays) to the points in view are cast (wrist_camera.segments_hit); `worst` names the item that hides
    the most of them. Needs the STEPs (FETCH) where a point is in view."""
    from cad import wrist_camera
    _look_legs(legs)
    axis, starts, ends, view = _look_rays(q_deg)
    s, e = starts[view], ends[view]
    hit = wrist_camera.segments_hit(s, e, _look_blockers(q_deg, legs)) if len(s) else np.zeros(0, dtype=bool)
    return LookAhead(ok=wrist_camera.look_axis_ok(axis) and bool(view.all()) and not hit.any(),
                     yaw_deg=math.degrees(math.atan2(axis[1], axis[0])), down=bool(axis[2] < 0), points=len(ends),
                     out_of_view=int((~view).sum()), blocked=int(hit.sum()),
                     worst=_hides_most(q_deg, legs, s[hit], e[hit]) if hit.any() else "")


@functools.lru_cache(maxsize=None)
def _look_ok(q: tuple[float, ...], legs: str) -> bool:
    from cad import wrist_camera
    axis, starts, ends, view = _look_rays(q)
    if not (wrist_camera.look_axis_ok(axis) and view.all()):
        return False
    return not wrist_camera.segments_hit(starts, ends, _look_blockers(q, legs)).any()


def look_ahead_ok(q_deg: Sequence[float], legs: str = "gait") -> bool:
    """look_ahead(q_deg, legs).ok, cached by the pose (_q_key). It casts no ray where the axis or the view already
    fails, and names no worst item: stow_passes holds every candidate to it. Needs the STEPs (FETCH) where it casts."""
    return _look_ok(_q_key(q_deg), _look_legs(legs))


# --- the stow's rules and its search (the 2026-12-04 fold design's rules, with C4's look-ahead) ---

def stow_rules(look: Callable[[Sequence[float]], bool] | None = None
               ) -> tuple[tuple[str, Callable[[Sequence[float]], bool]], ...]:
    """The stow's rules, one ordered table of (name, check) (pre-flight F8): each check says whether the arm at q_deg
    meets its rule exactly. Everything that runs the rules goes through it, in its order, the dearest last:
    1. "rule 5 torque": the holding torque with the rest (cad.arm_rest.rest_hold);
    2. "rule 4 box": stow_box_problems finds nothing;
    3. "rule 2 forward": the approach axis points forward and down (forward_ok of approach_axis);
    4. "rule 3 look-ahead": `look`, the camera's look-ahead (spec C4) or a reading of it; None: look_ahead_ok (the
       legs over the walk gait at every coxa angle);
    5. "rule 1 fold clearance": the forearm's solids ARM_STOW_CLEAR or more from the upper arm's but the pad's
       (cad.arm_rest.fold_clearance, SR9);
    6. "rule 1 clearance": the robot and itself by ARM_STOW_CLEAR (stow_report measured up to it, sweep_clears).
    Each check looks its functions up when called, so a patched one holds. Rules 1, 3 and 4 need the STEPs (FETCH)."""
    from cad import arm_rest

    def ahead(q: Sequence[float]) -> bool:
        return (look_ahead_ok if look is None else look)(q)
    return (("rule 5 torque", lambda q: arm_rest.rest_hold(q).ok),
            ("rule 4 box", lambda q: not stow_box_problems(q)),
            ("rule 2 forward", lambda q: forward_ok(approach_axis(q))),
            ("rule 3 look-ahead", ahead),
            ("rule 1 fold clearance", lambda q: arm_rest.fold_clearance(q).mm >= P.ARM_STOW_CLEAR),
            ("rule 1 clearance", lambda q: sweep_clears(stow_report(q, P.ARM_STOW_CLEAR), P.ARM_STOW_CLEAR)))


def _stow_rules(q_deg: Sequence[float], look: Callable[[Sequence[float]], bool]) -> bool:
    """stow_passes with `look` for the look-ahead (stow_rules(look)): every rule in order, each tried only where the
    ones before it pass."""
    return all(check(q_deg) for _, check in stow_rules(look))


def stow_passes(q_deg: Sequence[float]) -> bool:
    """Whether the arm at q_deg meets every stow rule exactly: stow_rules()' checks in order, stopping at the first that
    fails (the look-ahead's legs over the walk gait at every coxa angle). Needs the STEPs (FETCH)."""
    return all(check(q_deg) for _, check in stow_rules())


# --- the stow search's screen: the ARM_COLLISION boxes over a grid of poses (the kernel: cad.arm_screen) ---

_LOCAL_OBB: dict[int, tuple[np.ndarray, np.ndarray, np.ndarray]] = {}


def _item_obb(item) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """A sweep item's whole-shape oriented box placed: centre, axes as columns, half sizes (cad.checks._obb in its
    shape's frame, once per shape)."""
    from cad import checks
    key = id(item.prep)
    if key not in _LOCAL_OBB:
        c, axes, h = checks._obb(item.prep.topo)
        _LOCAL_OBB[key] = (np.asarray(c), np.asarray(axes), np.asarray(h))
    return arm_screen.place_obb(*_LOCAL_OBB[key], item.m)


@functools.cache
def _screen_obstacles():
    """The robot's items (stow_report's, the base's) whose boxes come within ARM_STOW_CLEAR of the stow's box: above the
    top plate, behind the front feet and within ARM_STOW_JAW_HALF_Y of the centre line (the jaws' band, F1), so the
    screen holds the open jaws to the legs. An item that starts ARM_STOW_CLEAR or more ahead of the front feet is left
    to the exact rules (where the gripper reaches past them, rule 4). Their axis-aligned boxes (lo, hi) and oriented
    ones (centres, axes, half sizes), stacked."""
    clear, front, half_y = P.ARM_STOW_CLEAR, stow_front_x(), P.ARM_STOW_JAW_HALF_Y
    near = [it for it in _stow_robot() + _base_items()
            if it.box[1][2] > P.BODY_TOP_Z - clear and it.box[0][0] < front + clear
            and it.box[0][1] < half_y + clear and it.box[1][1] > -half_y - clear]
    obbs = [_item_obb(it) for it in near]
    return (np.array([it.box[0] for it in near]), np.array([it.box[1] for it in near]),
            np.array([o[0] for o in obbs]), np.array([o[1] for o in obbs]), np.array([o[2] for o in obbs]))


def _grid(lo: float, hi: float, step: float) -> np.ndarray:
    """Every multiple of step from lo to hi (deg), both ends included to 1e-9."""
    return np.arange(math.ceil(lo / step - 1e-9), math.floor(hi / step + 1e-9) + 1) * step


@functools.cache
def level_roll_move_deg() -> float:
    """deg: the roll that levels the gripper less a bare -90 (STOW_ROLLS_DEG[0]), about +2.79: what stow_rolls_deg
    and cad.carry.carry_rolls_deg add to their rolls. The level root nearest -90 (hexapod.arm._level_roll, with the pan
    ahead and the other joints at 0) less -90."""
    q = np.zeros(len(shared.ARM_JOINTS))
    q[shared.ARM_JOINTS.index("wrist_roll")] = math.radians(STOW_ROLLS_DEG[0])
    return math.degrees(shared._level_roll(q)) - STOW_ROLLS_DEG[0]


@functools.cache
def stow_rolls_deg() -> tuple[float, ...]:
    """The wrist rolls the stow search tries (deg, STOW_ROLL_DIGITS decimals): STOW_ROLLS_DEG, each moved by the roll
    that levels the gripper. The official SO-101's wrist_roll joint turns the gripper 2.79 deg about the roll axis at
    roll 0 (its URDF origin's 0.0487 rad), so at a bare -90 the jaws' closing axis and the camera sit rolled ~3 deg (the
    camera's frame tilted, its aim ~1 deg off ahead). The level root nearest -90 (hexapod.arm._level_roll, the picks'
    -87.2, with the pan ahead and the other joints at 0: the pan ahead keeps every flex axis along y, so the root is
    the same at any lift, elbow and wrist flex) less -90 is the move (level_roll_move_deg); the user's choice
    (2026-12-07)."""
    move = level_roll_move_deg()
    return tuple(round(r + move, STOW_ROLL_DIGITS) for r in STOW_ROLLS_DEG)


def stow_grid() -> tuple[np.ndarray, np.ndarray]:
    """The search's angles (deg): the lift every STOW_STEP_DEG and the wrist flex every STOW_FLEX_STEP_DEG over their
    ranges (ruling SR3). The elbow isn't gridded: the screen's is the seat."""
    lim = np.degrees(shared.joint_limits())
    return _grid(*lim[1], STOW_STEP_DEG), _grid(*lim[3], STOW_FLEX_STEP_DEG)


def stow_gripper_degs() -> tuple[float, float]:
    """The search's gripper openings in the ranking's order (ruling SR10): fully open (open_gripper_deg), so the fingers
    leave the camera's view, then closed (closed_gripper_deg), taken only when no open pose passes."""
    return open_gripper_deg(), closed_gripper_deg()


class ScreenPose(NamedTuple):
    """A pose the stow screen keeps (stow_screen)."""
    com_z: float               # mm: the turning links' CoM height (cad.arm_screen.com_z_many)
    q: tuple[float, ...]       # deg, ARM_JOINTS order
    pitch: float               # deg down: the camera's pitch (look_pitch_deg, by cad.arm_screen.look_pitch_many)
    rest_ok: bool              # rule 5 with the rest: cad.arm_rest.rest_hold(q).ok (by _rest_ok_many)


def _rank_key(pose: ScreenPose) -> tuple:
    """The search's ranking (the fold design's; F9): the opening's place in stow_gripper_degs (every open pose first,
    SR10), then the user's lift (P.ARM_STOW_LIFT_DEG, when set) before every other, then the camera's pitch nearest
    ARM_STOW_LOOK_DEG (|pitch - ARM_STOW_LOOK_DEG| to RANK_DIGITS decimals, so float noise doesn't rank), then the
    lowest CoM, then q."""
    other_lift = P.ARM_STOW_LIFT_DEG is not None and abs(pose.q[1] - P.ARM_STOW_LIFT_DEG) > 1e-9
    return (stow_gripper_degs().index(pose.q[-1]), other_lift, round(abs(pose.pitch - P.ARM_STOW_LOOK_DEG), RANK_DIGITS),
            pose.com_z, pose.q)


def _rest_ok_many(q_deg: np.ndarray, frames: dict[str, np.ndarray]) -> np.ndarray:
    """cad.arm_rest.rest_hold(q).ok (rule 5 with the rest, SR4) for each row of q_deg (n, 6), the elbow at the seat,
    frames its cad.arm_screen.link_transforms_many: (n,) bool. A joint with a lever keeps within its stow cap for the
    pad's force F in [(g - cap) / a, (g + cap) / a], one without needs |g| <= cap; some F >= 0 must do for every joint,
    and the elbow's gravity must push into the rest by ARM_STOW_SEAT_MIN_NM or more."""
    from cad import arm_rest
    g = arm_screen.holding_torques_many(frames)
    a = arm_screen.rest_levers_many(np.radians(q_deg))
    caps = stow_torque_limits()
    lever = np.abs(a) > arm_rest.LEVER_MIN
    safe = np.where(lever, a, 1.0)
    ends = np.stack([(g - caps) / safe, (g + caps) / safe])
    lo = np.maximum(0.0, np.where(lever, ends.min(0), -np.inf).max(1))
    hi = np.where(lever, ends.max(0), np.inf).min(1)
    held = (lever | (np.abs(g) <= caps)).all(1)
    push = g[:, arm_rest.ELBOW] * np.sign(a[:, arm_rest.ELBOW])
    return held & (lo <= hi) & (push >= P.ARM_STOW_SEAT_MIN_NM)


def _box_kinds(links: Sequence[str]) -> tuple[np.ndarray, np.ndarray]:
    """The box rule's kind of each of the links' boxes (_box_ok's reach and jaw): how far past the front feet it may
    reach, mm (ARM_STOW_FRONT_REACH for the gripper links', so101.GRIPPER_LINKS, else 0), and whether it is a jaw
    link's (so101.JAW_LINKS)."""
    reach = np.array([P.ARM_STOW_FRONT_REACH if link in so101.GRIPPER_LINKS else 0.0 for link in links])
    return reach, np.array([link in so101.JAW_LINKS for link in links], dtype=bool)


def _box_ok(corners: np.ndarray, reach: np.ndarray, jaw: np.ndarray) -> np.ndarray:
    """(n,) bool: the screen's box rule (rule 4 with F1, stow_box_problems' test on boxes) for each pose's boxes, their
    corners (n, boxes, 8, 3) in the torso frame, mm: every corner above the top plate (BODY_TOP_Z); each box up to its
    reach (mm, per box: _box_kinds) past the front feet (stow_front_x); a jaw box (jaw, per box) within
    ARM_STOW_JAW_HALF_Y of the centre line and past ARM_STOW_HALF_Y only with its lowest corner at the legs' top
    (cad.body.leg_max_z) + ARM_STOW_CLEAR or above, the others within ARM_STOW_HALF_Y. stow_screen's kernel, and
    cad.carry's with the held item counted as a jaw box."""
    from cad import body
    half_y, above_legs = np.where(jaw, P.ARM_STOW_JAW_HALF_Y, P.ARM_STOW_HALF_Y), body.leg_max_z() + P.ARM_STOW_CLEAR
    low, wide = corners[..., 2].min(2), np.abs(corners[..., 1]).max(2)          # (n, boxes)
    return ((low.min(1) >= P.BODY_TOP_Z) & (corners[..., 0].max(2) <= stow_front_x() + reach).all(1)
            & (wide <= half_y).all(1) & (~jaw | (wide <= P.ARM_STOW_HALF_Y) | (low >= above_legs)).all(1))


def _robot_clear(c: np.ndarray, ax: np.ndarray, half: np.ndarray, corners: np.ndarray) -> np.ndarray:
    """(n,) bool: whether each pose's oriented box (centres (n, 3), axes as columns (n, 3, 3), half sizes (3,), corners
    (n, 8, 3), torso frame, mm) lies more than ARM_STOW_CLEAR from every _screen_obstacles box: their axis-aligned
    boxes' gap first, then the separating axes (cad.arm_screen.obb_apart). stow_screen's kernel, and cad.carry's."""
    clear = P.ARM_STOW_CLEAR
    olo, ohi, oc, oa, oh = _screen_obstacles()
    lo, hi = corners.min(1), corners.max(1)
    d = np.maximum(0.0, np.maximum(lo[:, None, :] - ohi[None], olo[None] - hi[:, None, :]))
    near = np.argwhere(np.sqrt((d * d).sum(-1)) <= clear)
    good = np.ones(len(c), dtype=bool)
    if len(near):
        p, o = near[:, 0], near[:, 1]
        good[p[~arm_screen.obb_apart(c[p], ax[p], half, oc[o], oa[o], oh[o], clear)]] = False
    return good


@functools.cache
def stow_screen() -> tuple[ScreenPose, ...]:
    """The stow search's cheap screen (the 2026-12-04 fold design's search; spec D5). The poses: stow_grid's lift (and
    the user's, P.ARM_STOW_LIFT_DEG, when set) and wrist flex, the pan at STOW_PAN_DEG, the elbow at the seat
    (ARM_REST_SEAT_DEG itself: rest_hold counts the forearm seated only within 0.05 deg of it), the gripper at each of stow_gripper_degs (SR10) and the wrist roll at each of
    stow_rolls_deg. A ScreenPose is kept for each whose ARM_COLLISION boxes (each round its link's meshes) keep the box
    (_box_ok: rule 4, F1: above the top plate; the gripper links', so101.GRIPPER_LINKS, up to ARM_STOW_FRONT_REACH past
    the front feet, the others' behind them; the jaw links', so101.JAW_LINKS, within ARM_STOW_JAW_HALF_Y of the centre
    line and past ARM_STOW_HALF_Y only with their lowest corner at the legs' top, cad.body.leg_max_z, + ARM_STOW_CLEAR
    or above, the others' within ARM_STOW_HALF_Y); whose gripper points forward (rule 2: forward_ok of its approach
    axis) and whose camera looks ahead (spec C4: wrist_camera.look_axes_ok of the RGB optical axis), both exact (the
    kinematics); and whose boxes come no nearer than ARM_STOW_CLEAR to the robot's items (_robot_clear:
    _screen_obstacles' oriented boxes) or to each other (cad.arm_screen.self_clear: the sim's pairs, links that don't
    share a joint and aren't excluded), by the separating axes. The boxes hold the solids, so a pose it keeps may still
    fail the exact rules (stow_passes), and one it drops breaks them or comes within the boxes' slack of breaking them.
    The shoulder's boxes aren't held to the robot (they don't move: the exact report has them), and neither are the
    user's lift's (P.ARM_STOW_LIFT_DEG): the exact rule 1 (stow_report) alone holds its clearance to the robot, so the
    boxes' slack can't drop the lift the user chose (at -83 the upper arm's box comes 2.95 mm from the Jetson's air gap,
    its solids 3.05 mm). rest_ok is rule 5 exactly (_rest_ok_many: the statics need no solids), a flag, not a filter:
    stow_weight_gap reads the poses that fail it. Sorted by _rank_key."""
    from cad import wrist_camera
    lift, flex = stow_grid()
    if P.ARM_STOW_LIFT_DEG is not None:                  # the user's lift, screened beside the grid's (_rank_key)
        lift = np.union1d(lift, [P.ARM_STOW_LIFT_DEG])
    clear = P.ARM_STOW_CLEAR
    boxes = arm_screen.collision_boxes()
    reach, jaw = _box_kinds([b[0] for b in boxes])
    cam_link, _, cam_quat = so101.wrist_cam()
    cam_axis = shared._quat_matrix(cam_quat)[:, 2]          # the optical axis in its link's frame
    w, r, g = np.meshgrid(flex, np.array(stow_rolls_deg()), np.array(stow_gripper_degs()), indexing="ij")
    rest = np.stack([w.ravel(), r.ravel(), g.ravel()], 1)
    out = []
    for a in lift:
        q = np.zeros((len(rest), len(shared.ARM_JOINTS)))
        q[:, 0], q[:, 1], q[:, 2], q[:, 3:] = STOW_PAN_DEG, a, P.ARM_REST_SEAT_DEG, rest
        frames = arm_screen.link_transforms_many(np.radians(q))
        c, ax, corners = arm_screen.placed_boxes(frames)
        ok = _box_ok(corners, reach, jaw)
        ok &= wrist_camera.look_axes_ok(frames[cam_link][:, :3, :3] @ cam_axis)
        idx = np.flatnonzero(ok)
        axes = arm_screen.approach_axes_many(frames)
        idx = idx[np.array([forward_ok(axes[i]) for i in idx], dtype=bool)]
        if not len(idx):
            continue
        good = np.ones(len(idx), dtype=bool)
        users = P.ARM_STOW_LIFT_DEG is not None and abs(a - P.ARM_STOW_LIFT_DEG) < 1e-9   # left to the exact rule 1
        for b, (link, _, half, _) in enumerate(boxes):
            if link == SHOULDER or users:
                continue
            good &= _robot_clear(c[idx, b], ax[idx, b], half, corners[idx, b])
        idx = idx[good]
        if not len(idx):
            continue
        idx = idx[arm_screen.self_clear(c[idx], ax[idx], clear)]
        kept = {k: v[idx] for k, v in frames.items()}
        z, pitch = arm_screen.com_z_many(kept) * MM, arm_screen.look_pitch_many(kept)
        rest_ok = _rest_ok_many(q[idx], kept)
        out += [ScreenPose(float(z[k]), tuple(float(v) for v in q[i]), float(pitch[k]), bool(rest_ok[k]))
                for k, i in enumerate(idx)]
    return tuple(sorted(out, key=_rank_key))


def _stow_first(cands: Sequence[ScreenPose], passes: Callable[[tuple[float, ...]], bool]) -> tuple[float, ...] | None:
    """The search's pick: the q of the first of cands (ScreenPoses, in _rank_key's order) whose rest_ok holds and that
    passes. None where none does."""
    return next((p.q for p in cands if p.rest_ok and passes(p.q)), None)


def _rule_readings(q: tuple[float, ...]) -> dict[str, str]:
    """Each stow rule's numbers at q (_no_stow's), by its name in stow_rules: rest_hold's worst joint against its cap,
    the push into the rest and the pad's force; the box problems; the approach axis's yaw and pitch; the look-ahead's
    counts; the fold clearance; the clearance to the robot and itself. Needs the STEPs (FETCH)."""
    from cad import arm_rest, checks
    hold, caps = arm_rest.rest_hold(q), stow_torque_limits()
    worst = shared.ARM_JOINTS.index(hold.worst)
    force = ("no force of the pad holds every joint" if hold.f_range is None else
             f"the pad's force {hold.f_range[0]:.2f} to {hold.f_range[1]:.2f} N")
    axis, view, fold = approach_axis(q), look_ahead(q), arm_rest.fold_clearance(q)
    return {"rule 5 torque": f"worst {hold.worst} {abs(hold.at_seat[worst]):.3f} of its cap {caps[worst]:.3f} N*m with "
                             f"the pad's force at the seat, {hold.f_seat:.2f} N; the elbow pushes into the rest "
                             f"{hold.push_nm:.3f} N*m (at least {P.ARM_STOW_SEAT_MIN_NM:g}); {force}",
            "rule 4 box": "; ".join(stow_box_problems(q)) or "inside the box",
            "rule 2 forward": f"the approach axis yaw {math.degrees(math.atan2(axis[1], axis[0])):.1f} deg "
                              f"(ARM_STOW_APPROACH_YAW_DEG {P.ARM_STOW_APPROACH_YAW_DEG:g}), pitch "
                              f"{_down_deg(axis):.2f} deg down",
            "rule 3 look-ahead": f"RGB axis yaw {view.yaw_deg:.1f} deg; of the {view.points} ground points "
                                 f"{view.out_of_view} out of the RGB view, {view.blocked} of the rest blocked"
                                 + (f", the most by {view.worst}" if view.worst else ""),
            "rule 1 fold clearance": f"{fold.mm:.2f} mm, {fold.a} to {fold.b}" if fold.a else f"over {fold.mm:g} mm",
            "rule 1 clearance": checks._sweep_text(stow_report(q, P.ARM_STOW_CLEAR))}


def _no_stow(cands: Sequence[ScreenPose]) -> str:
    """stow_search's failure (the hard stop: the closest pose and its numbers). The first of cands by the ranking
    (_rank_key's order), its opening, camera pitch and CoM, and each stow rule's verdict there (stow_rules, each run on
    its own, F8) with its numbers (_rule_readings). Then, of cands, how many pass every rule but the look-ahead (spec
    C4: look_ahead_ok, the legs over the walk gait) and how many of those pass on the looser reading spec C4 offers the
    user, look_ahead_ok(q, legs="stance") (the legs at the walk stance alone), with the best of them by the search's
    ranking (_stow_first). The rules run in stow_rules' order."""
    if not cands:
        return "no stowed pose: the stow screen (stow_screen) keeps none of the grid's poses"
    first = cands[0]
    readings = _rule_readings(first.q)
    rules = "; ".join(f"{name} {'passes' if check(first.q) else 'fails'} ({readings[name]})"
                      for name, check in stow_rules())
    d5 = [p.q for p in cands if _stow_rules(p.q, lambda q: not look_ahead_ok(q))]
    stance = {q for q in d5 if look_ahead_ok(q, legs="stance")}
    best = _stow_first(cands, stance.__contains__)
    return (f"no stowed pose of the {len(cands)} the screen keeps passes every rule (stow_rules); the first by the "
            f"ranking, {_q_text(first.q)} (the gripper {'open' if first.q[-1] == open_gripper_deg() else 'closed'}, "
            f"the camera {first.pitch:.2f} deg down, CoM z {first.com_z:.1f} mm): {rules}. Of the {len(cands)}: "
            f"{len(d5)} pass every rule but the look-ahead (C4: look_ahead_ok, the legs over the walk gait at every "
            f"coxa angle); {len(stance)} of them pass on the stance reading, look_ahead_ok(q, legs=\"stance\") (the "
            f"legs at the walk stance alone, the looser reading spec C4 offers the user)"
            + ("" if best is None else f", the best {_q_text(best)}"))


@functools.cache
def stow_search() -> tuple[float, ...]:
    """Measures ARM_STOW_DEG (the 2026-12-04 fold design's search): the screen's poses (stow_screen) sorted by _rank_key
    again (a no-op on the real screen; a stubbed screen's order doesn't matter, F9), and the first whose rest_ok holds
    that passes every stow rule exactly (stow_passes), tried in that order (_stow_first). The ranking gives the
    fallbacks: the passing pose nearest ARM_STOW_LOOK_DEG, and the gripper closed only when no open pose passes (SR10).
    If none passes, ValueError naming the first pose by the ranking with each rule's verdict and numbers, and the
    stance reading's count (_no_stow). Needs the STEPs (FETCH)."""
    _need_steps()
    cands = tuple(sorted(stow_screen(), key=_rank_key))
    best = _stow_first(cands, stow_passes)
    if best is None:
        raise ValueError(_no_stow(cands))
    return best


# --- the gripper's weight gap (the fold design's "The gripper's weight"; rulings SR5, F2) ---

class WeightGap(NamedTuple):
    """stow_weight_gap's reading."""
    grams: float | None              # g off the gripper's tool point for the best 15 deg pose to pass rule 5: 0.0 with
                                     # the stow's camera at 15 deg itself; None where no 15 deg pose passes that way
    pose: tuple[float, ...] | None   # that pose (deg): ARM_STOW_DEG with 0.0; None with None
    least_pitch: float               # deg down: the least camera pitch among the screen's poses at ARM_STOW_DEG's
                                     # opening


def _grams_off(q: tuple[float, ...]) -> float | None:
    """g: the least taken off the gripper's tool point (a negative item at it, SR5) with which rule 5 passes at q
    (cad.arm_rest.rest_hold(q, item_kg=-g / 1000).ok). Rule 5's pass set over the grams is bounded above (too much off
    lifts the forearm off the rest and turns the wrist past its cap the other way; ruling S5-4), so the grams are
    scanned up from 0 by WEIGHT_GAP_STEP_G to WEIGHT_GAP_MAX_G, and the first step that passes is bisected against the
    one before to WEIGHT_GAP_TOL_G (the passing end). 0.0 if rule 5 passes as built; None if no step passes."""
    from cad import arm_rest

    def held(g: float) -> bool:
        return arm_rest.rest_hold(q, item_kg=-g / G_PER_KG).ok
    steps = _grid(0.0, WEIGHT_GAP_MAX_G, WEIGHT_GAP_STEP_G)
    k = next((k for k, g in enumerate(steps) if held(float(g))), None)
    if k is None:
        return None
    if k == 0:
        return 0.0
    lo, hi = float(steps[k - 1]), float(steps[k])
    while hi - lo > WEIGHT_GAP_TOL_G:
        mid = (lo + hi) / 2
        lo, hi = (lo, mid) if held(mid) else (mid, hi)
    return hi


def stow_weight_gap() -> WeightGap:
    """The gripper's weight gap at ARM_STOW_DEG (the fold design's "The gripper's weight"; rulings SR5, F2):
    - (0.0, ARM_STOW_DEG, least) when the stow's camera pitch (look_pitch_deg) is within STOW_FLEX_STEP_DEG / 2 of
      ARM_STOW_LOOK_DEG;
    - else, of the screen's poses at ARM_STOW_DEG's gripper opening with the camera that near ARM_STOW_LOOK_DEG and
      passing every stow rule but "rule 5 torque" (stow_rules, F8), the one that needs the least off the tool point
      (_grams_off): (grams, that pose, least);
    - (None, None, least) where there is no such pose, or none passes within WEIGHT_GAP_MAX_G: never an infinite gap.
    least is the least camera pitch among the screen's poses at ARM_STOW_DEG's opening (F2: at the roll near -90 the
    camera is about 20 deg down at the least, whatever the gripper weighs). The rules need the STEPs (FETCH) where a pose is that
    near ARM_STOW_LOOK_DEG."""
    stow = tuple(P.ARM_STOW_DEG)
    same = [p for p in stow_screen() if p.q[-1] == stow[-1]]
    if not same:
        raise ValueError(f"the stow screen holds no pose with ARM_STOW_DEG's gripper ({stow[-1]:g} deg)")
    least, half = min(p.pitch for p in same), STOW_FLEX_STEP_DEG / 2
    if abs(look_pitch_deg(stow) - P.ARM_STOW_LOOK_DEG) <= half:
        return WeightGap(0.0, stow, least)
    others = [check for name, check in stow_rules() if name != "rule 5 torque"]
    best = None
    for p in same:
        if abs(p.pitch - P.ARM_STOW_LOOK_DEG) <= half and all(check(p.q) for check in others):
            grams = _grams_off(p.q)
            if grams is not None and (best is None or grams < best[0]):
                best = (grams, p.q)
    return WeightGap(*best, least) if best else WeightGap(None, None, least)


@functools.cache
def _link_joints() -> dict[str, tuple[int, ...]]:
    """Each link's joints (ARM_JOINTS indices): its own (a mimic link's, the one it follows) and its ancestors', the
    angles its frame depends on."""
    out: dict[str, tuple[int, ...]] = {}
    for link, _, j, _ in shared._chain():
        out[link.name] = (out[link.parent] if link.parent else ()) + (() if j is None else (j,))
    return out


# --- the pick (spec D6) ---

@functools.cache
def _pick_poses() -> tuple[tuple[np.ndarray, shared.IKResult], ...]:
    return tuple((t, shared.grasp_ik(t)) for t in shared.pick_targets())


def pick_poses() -> list[tuple[np.ndarray, shared.IKResult]]:
    """(target, IK result) for each of hexapod.arm.pick_targets (torso frame, m): grasp_ik's pose, as PickScript holds
    an item there (the held item's centre, arm_grasp, which is the tool point, on the target; the closing axis level,
    the wrist roll inside its window: hexapod.arm._level_roll), the gripper at 0. The result's error is the held
    centre's."""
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


def _straight(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """a to b (deg) on a straight line in joint space, as PickScript._move goes: the samples after a, b the last, no
    joint turning more than UNFOLD_STEP_DEG from one to the next."""
    n = max(1, math.ceil(float(np.abs(b - a).max()) / UNFOLD_STEP_DEG - 1e-9))
    return a + (b - a) * (np.arange(1, n + 1) / n)[:, None]


def unfold_targets() -> list[tuple[float, float]]:
    """The targets (mm, torso frame) the unfold and "above" paths are held at: the pick zone's centre, then its four
    corners (params' ARM_PICK_X by ARM_PICK_Y; the zone is never relaxed to pass)."""
    (x0, x1), (y0, y1) = P.ARM_PICK_X, P.ARM_PICK_Y
    return [((x0 + x1) / 2, (y0 + y1) / 2), (x0, y0), (x0, y1), (x1, y0), (x1, y1)]


def unfold_path(target_xy: tuple[float, float] | None = None) -> np.ndarray:
    """The pick's joint path out of the stow (ruling SR7), deg, (n, 6) in ARM_JOINTS order: from ARM_STOW_DEG (the
    gripper at the stow's opening, SR10) to the unfold waypoint (hexapod.arm.unfold_pose: the elbow alone opened off the
    rest), then to "above" the item at target_xy (mm, torso frame; default the pick zone's centre, unfold_targets()[0])
    as PickScript reaches it: grasp_ik at the pick height (hexapod.arm.pick_targets'), then PICK_ABOVE up, seeded with
    that, the jaws at PICK_OPEN. Each leg is a straight line in joint space (_straight), no joint turning more than
    UNFOLD_STEP_DEG between samples. The pick comes back along it backwards (F7), the waypoint at the stow's opening
    included. ValueError if either pose has no IK."""
    target_xy = unfold_targets()[0] if target_xy is None else target_xy
    centre = np.array([target_xy[0] / MM, target_xy[1] / MM, shared.pick_targets()[0][2]])
    down = shared.grasp_ik(centre)
    above = shared.grasp_ik(centre + shared.PICK_ABOVE * shared._UP, down.q)
    for name, ik in (("down", down), ("above", above)):
        if not ik.ok:
            raise ValueError(f"no IK for the pick's {name} pose at {_target_text(centre)}: "
                             f"error {ik.error * MM:.1f} mm")
    stow, unfold, top = np.asarray(P.ARM_STOW_DEG, dtype=float), np.degrees(shared.unfold_pose()), np.degrees(above.q)
    top[-1] = math.degrees(shared.PICK_OPEN)
    return np.vstack([stow, _straight(stow, unfold), _straight(unfold, top)])


def _path_box_gaps(path: np.ndarray) -> tuple[np.ndarray, tuple[float, int, str]]:
    """The ARM_COLLISION boxes' closest gap (mm) at each sample of path (deg, (n, 6)) and the closest of all:
    (gap, sample, pair text). See unfold_path_clears for what is held against what."""
    c, ax, _ = arm_screen.placed_boxes(arm_screen.link_transforms_many(np.radians(path)))
    boxes, pick = arm_screen.collision_boxes(), _pick_robot()
    robot = pick + _base_items()
    lo, hi = np.array([it.box[0] for it in robot]), np.array([it.box[1] for it in robot])
    aligned = ((lo + hi) / 2, np.broadcast_to(np.eye(3), (len(robot), 3, 3)), (hi - lo) / 2)
    oriented = tuple(np.array(v) for v in zip(*(_item_obb(it) for it in robot)))
    names = [f"{link} box {k}" for link, prims in P.ARM_COLLISION.items() for k in range(len(prims))]
    per_sample, closest = np.full(len(path), math.inf), (math.inf, 0, "")
    for b, (link, _, half, _) in enumerate(boxes):
        counted = np.arange(len(robot)) < (len(pick) if link == SHOULDER else len(robot))
        gap = np.maximum(*(arm_screen.obb_gap(c[:, b, None], ax[:, b, None], half, *(v[None] for v in item))
                           for item in (aligned, oriented)))
        gap = np.where(counted, gap, np.inf)
        per_sample = np.minimum(per_sample, gap.min(1))
        s, o = np.unravel_index(gap.argmin(), gap.shape)
        closest = min(closest, (float(gap[s, o]), int(s), f"{names[b]} to {robot[o].name}"))
    pi, pj = arm_screen.self_pairs()
    halves = np.array([b[2] for b in boxes])
    gap = arm_screen.obb_gap(c[:, pi], ax[:, pi], halves[pi], c[:, pj], ax[:, pj], halves[pj])
    per_sample = np.minimum(per_sample, gap.min(1))
    s, k = np.unravel_index(gap.argmin(), gap.shape)
    closest = min(closest, (float(gap[s, k]), int(s), f"{names[pi[k]]} to {names[pj[k]]}"))
    return per_sample, closest


def path_clears(path: np.ndarray) -> tuple[bool, str]:
    """Whether the joint path (deg, (n, 6)) keeps the arm off the robot and itself at every sample, by either model
    (final review I2; the either-model rule of S7-1 carried to the exact solids): a sample passes where
    - the ARM_COLLISION boxes touch nothing (_path_box_gaps over 0), or
    - they do, but the exact solids (pick_sweep: the arm's own solids against the robot's at the walk stance and itself)
      clear (sweep_clears at margin 0: no collision), the boxes being the coarser model. Needs the STEPs (FETCH) for
      those samples only.
    The text names the closest box sample (its angles), pair and gap (mm), and the samples the exact solids passed
    (their closest gap) or failed."""
    gaps, (mm, s, pair) = _path_box_gaps(path)
    touching = [int(k) for k in np.flatnonzero(gaps <= 0.0)]
    head = f"closest box gap at sample {s} {_q_text(path[s].round(2))}: {pair}, {mm:.2f} mm apart"
    if not touching:
        return True, f"clears, {head}"
    report = pick_sweep([np.radians(path[k]) for k in touching], [f"sample {k}" for k in touching])
    ok = sweep_clears(report, 0.0)
    c = report.collisions[0] if report.collisions else None
    worst = (f"{c.a} to {c.b} collide at {c.pose}" if c else
             f"closest {report.closest.mm:.2f} mm, {report.closest.a} to {report.closest.b} at {report.closest.pose}")
    exact = (f"the boxes touch at {len(touching)} of {len(path)} samples (the first {touching[0]}, "
             f"{_q_text(path[touching[0]].round(2))}); the exact solids {'clear' if ok else 'do not clear'} them: "
             f"{worst}")
    return ok, f"{'clears' if ok else 'touches'}, {head}; {exact}"


def unfold_path_clears(target_xy: tuple[float, float] | None = None, path: np.ndarray | None = None) -> tuple[bool, str]:
    """Review Focus 2 (rulings SR7, S7-1; final review I2): whether unfold_path(target_xy)'s (default the pick zone's
    centre; the path itself where given) ARM_COLLISION boxes (cad.arm_screen.placed_boxes) touch nothing at any sample,
    and a text naming the closest sample (its angles), pair and their gap (mm). Where the boxes touch, those samples
    are re-checked on the exact solids (path_clears); a sample passes if either model clears.
    - The robot's items: at the walk stance (_pick_robot: the body's solids and keep-outs, the Jetson's among them, and
      the legs), and the arm base and its lead (_base_items), but not against the shoulder's boxes, which sit on it
      (_arm_pairs' exception: the shoulder sweep, D2, holds that).
    - An arm box is apart from an item where it is apart from either of the item's two bounding boxes: its
      axis-aligned box (item.box) or its whole-shape oriented one (_item_obb). The item lies inside both, and the stow
      screen takes the same two (_screen_obstacles). The pair's gap is the larger of the two cad.arm_screen.obb_gap.
    - The boxes against each other: cad.arm_screen.self_pairs' (links that don't share a joint, as self_clear holds
      them; the forearm on its rest at the first sample shares the elbow with the upper arm, as in the sim).
    It clears where every gap is over 0 (obb_apart at margin 0). The sim leaves the torso out of contacts, so only this
    holds the path to the body."""
    return path_clears(unfold_path(target_xy) if path is None else path)


def held_item_point(q_rad: Sequence[float]) -> np.ndarray:
    """The held item's centre (torso frame, m): the tool point, on the twin jaws' mirror plane between the fingertips
    (P.TWIN_TOOL_POS), where both jaws close on it (hexapod.arm.GRASP_OFFSET along the closing axis, which is 0; the
    sim's arm_grasp)."""
    tool = shared.tool_transform(q_rad)
    return tool[:3, 3] + shared.GRASP_OFFSET * tool[:3, 2]


def item_torques(q_rad: Sequence[float], kg: float, point: Sequence[float]) -> np.ndarray:
    """The torque (N*m, hexapod.arm.holding_torques' sign) each joint holds for an item of kg at point (torso frame,
    m) carried by the gripper body (the joints whose links carry it; a mimic link's into the joint it follows, times
    its multiplier, as holding_torques)."""
    frames, body = shared.link_transforms(q_rad), shared._site()[0]
    tau = np.zeros(len(shared.ARM_JOINTS))
    for link, _, j, mult in shared._chain():
        if j is None or body not in shared._subtrees()[link.name]:
            continue
        f = frames[link.name]
        axis = f[:3, :3] @ np.asarray(link.axis, dtype=float)
        tau[j] += mult * kg * shared.GRAVITY * np.cross(axis, np.asarray(point, dtype=float) - f[:3, 3])[2]
    return tau


def item_kg() -> float:
    """The held item's mass, kg (ARM_ITEM_MASS_G)."""
    return P.ARM_ITEM_MASS_G / G_PER_KG


def held_torque(q_rad: Sequence[float], kg: float, at_centre: bool = False) -> tuple[float, float, str]:
    """The holding torque (N*m) at q_rad with an item of kg at the tool point (or at the held item's centre) that is
    the largest against its own joint's sustained torque: (its |torque|, that sustained torque, its joint)."""
    point = held_item_point(q_rad) if at_centre else shared.tool_transform(q_rad)[:3, 3]
    tau = np.abs(shared.holding_torques(q_rad) + item_torques(q_rad, kg, point))
    sustained = sustained_torques()
    k = int((tau / sustained).argmax())
    return float(tau[k]), float(sustained[k]), shared.ARM_JOINTS[k]


def far_corners() -> list[tuple[np.ndarray, shared.IKResult]]:
    """The pick poses at the zone's far corners: x at ARM_PICK_X's far end, y at either end of ARM_PICK_Y."""
    return [(t, r) for t, r in pick_poses() if math.isclose(t[0] * MM, P.ARM_PICK_X[1])
            and any(math.isclose(t[1] * MM, y) for y in P.ARM_PICK_Y)]


def heaviest_item(at_centre: bool = False) -> tuple[float, np.ndarray, str]:
    """The heaviest item (kg) the arm holds at the zone's far corners within every joint's own sustained torque (the
    torque is linear in the item's mass), the item at the tool point or at the held item's centre: the corner that
    limits it and its joint at the limit."""
    limits, best = sustained_torques(), None
    for target, r in far_corners():
        point = held_item_point(r.q) if at_centre else shared.tool_transform(r.q)[:3, 3]
        a, b = shared.holding_torques(r.q), item_torques(r.q, 1.0, point)
        kg, j = min(((limits[k] - math.copysign(1.0, b[k]) * a[k]) / abs(b[k]), k) for k in range(len(b)) if b[k] != 0.0)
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
    and the SO-101's turning links (so101.links: the official model's, with the STS3250's extra 19.5 g on the
    shoulder, the twin-jaw parts, the camera and its hardware on the gripper link, the rest pad on the upper arm), posed by hexapod.arm.link_transforms."""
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
