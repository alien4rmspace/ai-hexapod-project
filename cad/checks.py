"""The robot's checks: ground clearance, the feet, adjacent legs and the legs against the body over their sweeps,
the R27 coupled pose against the body, and `run_all`, which gathers the build's checks as CheckResults: every
print, fit, assembly-path, cable, collision, clearance and placement check of Tasks 4-13, Task 14's mass and CoM
checks, Task 15's stiffness check and Task 16's URDF row (what stays in the tests, and why, is listed at the end of
this docstring).

    python -m cad.checks              prints the check table (the URDF row writes cad/urdf, gitignored)

Collision means intersection volume > COLLISION_VOL; clearance is the distance between two shapes (what
Shape.distance_to measures, BRepExtrema). Minimum clearances come with the pair of solids (or keep-outs) and the
pose that produced them. Names are the robot's labels (cad.assembly): "LF_femur", "body_top", and for keep-outs
"LF_knee_lead_femur" on a leg, the body's own names (cad.body) on the body.

Sweeps (the brief's, Task 13):
- adjacent legs (R34, R36), hard: (i) each leg sweeps its coxa over COXA_RANGE_DEG (`coxa_sweep`: equal steps of
  at most COXA_SWEEP_STEP_DEG, both ends) at the stance with its neighbours round the body (`neighbour_pairs`) at
  the stance; (ii) both legs at the gait's stride extremes (`stride_extremes`: +-max_stride / 2 along and across the
  leg at the stance reach, as hexapod.controller checks the gait's workspace; angles from leg_ik), each of one leg's
  four against each of its neighbour's four; (iii) the full coxa sweep against a neighbour at each of its stride
  extremes. Neighbours are always of the other tripod. Every solid and bus-cable keep-out of one leg against every
  one of the other: a neighbour's link in another leg's lead keep-out is a collision.
- adjacent legs, reported margin: how far past COXA_RANGE_DEG (up to COXA_MARGIN_SEARCH_DEG, the brief's +-45) a
  leg could swing before it touches a neighbour at a stride extreme. At the brief's +-45 a middle leg at the top of
  its range met a corner neighbour at its across-the-leg extreme (R34); R36 narrowed the range to +-42 below that.
- legs vs body: each leg over the same coxa sweep and at every pose the gait asks for at the stance's height
  (`gait_poses`: cad.body.gait_angles, the sim's and the brief's reaches, the stride's ends along and across the
  leg and the top of a step), against the whole body (`body_obstacles`): plates, walls and pads, the six coxa
  STS3215s, every Task 12 component and keep-out, the Task 11 per-hip cable keep-outs, the battery's parts at both
  ends of its rail and the latch open. A leg's cable keep-outs don't count against the body's keep-outs at its own
  hip (one cable running on).
- R27: the coupled boundary pose (femur FEMUR_RANGE_DEG[0], knee KNEE_MIN_AT_FEMUR_MIN, the foot folded under the
  yaw axis) at every leg and coxa angle against the body.
- femur and knee ranges vs body: each joint stepped over its range from the stance (the other at the stance, as
  cad.leg.rom_report does for the leg itself) at every leg, stance and coxa angle of the sweep, until the femur
  or tibia link (or a keep-out on it) meets the body: how far the full femur and knee ranges get.

Speed: each shape is prepared once in its own frame (its faces with their axis-aligned and oriented bounding
boxes); a placement moves those boxes (numpy) and, where needed, the faces (OCCT locations, no copies). A check
gathers its candidate pairs over all its poses and measures them in order of their boxes' gap, keeping its running
minimum from CLEARANCE_CAP down (branch and bound): a pair, then a face pair, is measured exactly only where its
boxes come closer than that minimum, and every pair whose boxes overlap is measured, so no collision is missed. A
shape inside another without their faces meeting is caught by a point-in-solid test. Results are remembered per
relative placement of two prepared shapes: a bracket on its own hip's servo at one coxa angle is measured once for
all six legs and stances (the body's repeated parts share one solid, cad.body.body_parts).

What run_all gathers (CHECKS, in order): part_checks (bed, nut walls, wall probes, support-free; the twin-jaw
gripper's parts' bed and nut walls), fit_checks (the leg parts' fits, and each rider against its holder over its
joint's range), leg_checks (FK, self-collision, range of motion, the bus keep-outs over the joint ranges, ties),
body_checks (BODY_FLOOR and Task 11's and Task 12's checks), assembly_checks (every assembly path: servos, plugs,
lay-ins, riders, insertions), robot_checks (the sweeps above), arm_checks (cad.arm: the SO-101's shoulder sweep over its
pan range on the pan turntable unit, the pan servo's lead among its obstacles, and its plugs reported, spec D2; it uses
this kernel), turntable_checks (the pan turntable unit, the 2026-12-10 arm turntable spec 5.3, 5.5, 5.10: its loads at
2x the worst pick on the bearings, seats, bolts and the new shoulder bracket, the coupling, the hanging servo's nose
against the body, the parts that turn inside it, and its flange bolts' reach with the arm on; cad.turntable,
cad.pan_coupling), arm_stow_checks (the stowed arm, spec D5, its camera's look-ahead, C4), arm_carry_checks (the
carry pose holding an item in the jaws, its six rules and what each item hides of the camera),
arm_pick_checks (the pick zone, spec D6: reach, clearance, the item's torque, the CoM and the heaviest item),
gripper_checks (the twin-jaw gripper, spec G6, G7, G10, K6: the hold's friction margin and the teeth's stress, and
its mass under the Fin-Ray gripper's on the slicer rule, hard; its range and its mass against the Fin-Ray parts it
replaces, reported; all from params and cad.twin_jaw's functions, no
files), camera_checks (the wrist camera, spec C3, C5, C8: its grasp view, its clearances to the jaws and over the
wrist roll, the STLs those read current), mass_checks (cad.mass_report: mass, CoM, tripod margins, the committed JSON),
stiffness_checks (cad.stiffness: the foot's deflection), body_stiffness_checks (cad.body_stiffness: the body's shell
model against today's body; the twist, hips, arm pad and battery floor rows are hard, the arm pad's only with the
arm's STEPs, and the rest reported) and urdf_checks (cad.urdf: the URDF and MJCF compile in MuJoCo). Each check is a
function of its part's module (cad.parts.*, cad.leg, cad.body, cad.arm, cad.mass_report, cad.stiffness, cad.urdf)
that the part tests call too, so a test and its run_all row can't drift apart.

What stays in the tests of Tasks 4-12, and why:
- Checks run_all makes another way, at least as strictly. "legs vs body" (every leg solid and keep-out over the
  coxa sweep and the gait poses against every body solid and keep-out): test_coxa_servo_clears_bracket,
  test_body_envelope_stays_free (Task 8's stand-in for the body, which Task 11 built), test_coxa_bracket_clears_body,
  test_legs_clear_body_over_the_coxa_range, test_bracket_clears_the_coxa_lead. "components don't overlap":
  test_body_keep_outs_are_clear_of_the_body. "leg self-collision over the gait" (leg.collisions counts every
  keep-out hit, its own link's too): test_holders_leave_room_for_plugs_and_leads. "battery slides out" (on the rail,
  against everything): test_battery_slides_out_the_back. "BODY_FLOOR": test_nothing_below_body_floor,
  test_above_body_floor, test_still_nothing_below_body_floor. "knee floor at the femur's floor (R27)":
  test_knee_fold_limit_at_the_femur_floor. "range of motion covers the gait": test_rom_covers_the_gait. "FK match
  over the gait and the range corners": test_foot_matches_sim_fk_off_stance.
- Tests of the checking code, not of the build: test_collisions_are_caught and
  test_collisions_match_a_brute_force_check (cad.leg's collision check against planted and brute-force cases),
  test_rom_is_capped_at_the_parameter_ranges (rom_report's contract), test_leg_max_z_covers_the_gait (the legs' highest
  point over the gait), test_lay_in_stations_cover_the_lead_paths, and the
  cad.fasteners and vendor-part unit tests.
- Construction tests, which pin how each part is modelled: its datums, frames and stack faces, registry entry,
  material, print pose and screw lengths, and probes that its own holes, seats, slots, grooves, ribs and chamfers
  are cut where the code means them to be. Every fit, path or clearance that depends on those features is a
  run_all check; a construction test failing means the model isn't the one the spec describes, which the test
  suite reports. They are test_axes, test_part_registry, test_femur_servo_is_the_femurs,
  test_yaw_stack_puts_idler_arm_on_body_floor, test_coxa_datums_follow_the_stack,
  test_bearing_datums_follow_the_stack, test_holders_centred_on_leg_plane, test_knee_frames_match_the_femur,
  test_knee_stack_faces, test_stack_assembly_play_and_nut_slot; the bearing seats, hubs, holes and slots
  (test_*bearing_seat*, test_idler_cheek_bearing_seat_and_lip, test_*horn_screw_holes_on_bolt_circle,
  test_hub_and_plate_hole_contract, test_hip_hub_centre_hole_runs_through, test_hub_centre_hole_runs_through,
  test_plate_hole_passes_the_femur_hub, test_hip_plate_slot_opens_toward_the_femur,
  test_knee_plate_slot_opens_toward_the_tibia, test_top_plate_hub_slot_opens_outward), the axles (test_femur_axle,
  test_knee_axle, test_cap_bolt: their screws' fits are run_all checks); the cable features (test_bus_cable_route,
  test_bus_lead_slot_lays_in_from_outside, test_knee_lead_tie_beside_the_slot_exit,
  test_bus_lead_tie_slots_through_the_top_flange, test_ribbed_channel, test_cable_clip: the lay-ins, ties and
  keep-outs are run_all checks); the print shapes (test_spine_buttress_spans_the_width,
  test_arm_round_ends_rise_at_45, test_round_ends_meet_the_bed_at_45, test_spigot_tip_chamfer_at_45,
  test_back_case_screw_pads_fill_the_gap, test_prints_on_its_plate_face, test_prints_on_its_top_face,
  test_prints_on_its_front_face, test_bed_plane_touches_hub_and_spigot_flat, test_cap_nut_slot_opens_upward_in_print,
  test_print_poses); the foot (test_cap_is_tpu_and_carries_no_fasteners, test_contact_point_on_cap_surface,
  test_cap_tip_is_hemispherical); the leg model (test_link_frames_sit_on_the_part_datums, test_link_solids,
  test_bus_keep_outs_at_both_pitch_joints, test_keep_outs_are_posed_with_their_links); and the body
  (test_coxa_servo_on_hip_axis, test_arm_pad_hole_pattern, test_plates_at_the_yaw_stack,
  test_plates_one_piece_each, test_body_solids_labels, test_coxa_lead_keep_outs_per_hip,
  test_coxa_axle_screws_are_the_bottom_plates, test_coxa_case_screws, test_walls_join_the_plates,
  test_wall_bolts_line_up, test_top_plate_lowers_into_place, test_wall_nut_channels_open_to_free_space,
  test_wall_bolts_clear_of_the_idler_arms, test_component_positions, test_heights_match_the_yaw_stack,
  test_battery_follows_battery_x, test_rail_fixing_slots_in_the_floor,
  test_latch_holds_the_pack_and_releases_from_the_rear, test_deck_on_posts_over_the_top_plate,
  test_deck_bridges_the_bay, test_urt2_stack, test_adapter_frame_holds_the_arm_board, test_no_strap_across_the_pdb_plug,
  test_top_plate_nuts_counted).
"""
from __future__ import annotations

import functools
import itertools
import math
from dataclasses import dataclass
from typing import Callable, Iterable, NamedTuple, Sequence

import numpy as np
from build123d import Location, Shape, Vector
from OCP.Bnd import Bnd_Box, Bnd_OBB
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepGProp import BRepGProp
from OCP.BRep import BRep_Tool
from OCP.GProp import GProp_GProps
from OCP.TopAbs import TopAbs_FACE, TopAbs_IN, TopAbs_SOLID, TopAbs_VERTEX
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS

from cad import (arm, assembly, body, body_stiffness, jetson_case, leg, loads, mass_report, pan_coupling, so101,
                 stiffness, turntable, twin_jaw, urdf, vendor_parts, wrist_camera)
from cad import params as P
from cad.stances import STANCES
from hexapod.config import LEG_NAMES, GaitParams, RobotConfig, arm_servo
from hexapod.kinematics import leg_ik

_TOUCH = 1e-6        # mm: a distance this small is contact (not a part dimension)
_OBB_PAD = 1e-3      # mm: oriented face boxes are grown this much for round-off (not a part dimension)
_AXIS_MIN = 1e-6     # a cross product of two box axes this short (parallel axes) separates nothing (not a dimension)
_MM_TOL = 1e-6       # mm: float tolerance where a measure meets its limit exactly (the idler arms on BODY_FLOOR)


@dataclass
class CheckResult:
    name: str
    ok: bool
    value: str
    hard: bool


class Gap(NamedTuple):
    """A minimum clearance (mm) and where it was found."""
    mm: float
    a: str
    b: str
    pose: str


class Collision(NamedTuple):
    a: str
    b: str
    volume: float        # mm^3
    pose: str


class SweepReport(NamedTuple):
    closest: Gap
    collisions: list[Collision]


# --- the sweep kernel ---

def _explore(topo, kind) -> list:
    out, ex = [], TopExp_Explorer(topo, kind)
    while ex.More():
        out.append(ex.Current())
        ex.Next()
    return out


def _corners(topo) -> list[tuple[float, float, float]]:
    b = Bnd_Box()
    BRepBndLib.AddOptimal_s(topo, b, False, False)
    lo, hi = b.CornerMin(), b.CornerMax()
    return [(x, y, z) for x in (lo.X(), hi.X()) for y in (lo.Y(), hi.Y()) for z in (lo.Z(), hi.Z())]


def _obb(topo) -> tuple[tuple[float, float, float], tuple[tuple[float, float, float], ...], tuple[float, ...]]:
    """A face's oriented bounding box: centre, unit axes (rows) and half sizes, grown by _OBB_PAD."""
    o = Bnd_OBB()
    BRepBndLib.AddOBB_s(topo, o, False, True, True)
    c = o.Center()
    axes = tuple((d.X(), d.Y(), d.Z()) for d in (o.XDirection(), o.YDirection(), o.ZDirection()))
    return (c.X(), c.Y(), c.Z()), axes, tuple(h + _OBB_PAD for h in (o.XHSize(), o.YHSize(), o.ZHSize()))


class _Prep:
    """A shape ready for the sweeps, in its own frame: its faces, the corners of their bounding boxes and their
    oriented bounding boxes."""

    def __init__(self, shape: Shape):
        self.topo = shape.wrapped
        self.faces = [TopoDS.Face(f) for f in _explore(self.topo, TopAbs_FACE)]
        self.face_corners = np.array([_corners(f) for f in self.faces])          # (n, 8, 3)
        obbs = [_obb(f) for f in self.faces]
        self.obb_c = np.array([o[0] for o in obbs])                              # (n, 3)
        self.obb_axes = np.array([o[1] for o in obbs])                           # (n, 3, 3), axes as rows
        self.obb_h = np.array([o[2] for o in obbs])                              # (n, 3)
        self.corners = np.array(_corners(self.topo))                             # (8, 3)
        self.solids = [TopoDS.Solid(s) for s in _explore(self.topo, TopAbs_SOLID)]
        v = _explore(self.topo, TopAbs_VERTEX)[0]
        p = BRep_Tool.Pnt_s(TopoDS.Vertex(v))
        self.vertex = np.array([p.X(), p.Y(), p.Z()])


_PREPS: dict[int, tuple[Shape, _Prep]] = {}


def _prep(shape: Shape) -> _Prep:
    """The shape's _Prep, made once (the shape is kept so its id stays its own)."""
    hit = _PREPS.get(id(shape))
    if hit is None:
        hit = _PREPS[id(shape)] = (shape, _Prep(shape))
    return hit[1]


def _matrix(loc: Location) -> np.ndarray:
    t = loc.wrapped.Transformation()
    return np.array([[t.Value(i, j) for j in (1, 2, 3, 4)] for i in (1, 2, 3)])


def _aabb(corners: np.ndarray, m: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    p = corners @ m[:, :3].T + m[:, 3]
    return p.min(axis=-2), p.max(axis=-2)


def _gap(a0, a1, b0, b1) -> np.ndarray:
    """Distance between axis-aligned boxes (0 where they overlap), broadcast over leading axes."""
    d = np.maximum(0.0, np.maximum(a0 - b1, b0 - a1))
    return np.sqrt((d * d).sum(axis=-1))


class _Item:
    """A prepared shape placed in the body frame. group: the leg it belongs to, or "torso"; part: the link
    ("coxa", "femur", "tibia") or "torso"; hip: the leg whose hip a body keep-out belongs to (Task 11's)."""

    def __init__(self, name: str, prep: _Prep, loc: Location, group: str, part: str, keep_out: bool,
                 mates: tuple[str, ...] = (), hip: str = ""):
        self.name, self.prep, self.loc = name, prep, loc
        self.group, self.part, self.keep_out, self.mates, self.hip = group, part, keep_out, mates, hip
        self.m = _matrix(loc)
        self.box = _aabb(prep.corners, self.m)
        self._face_boxes = self._obbs = None
        self._faces: dict[int, object] = {}

    @property
    def face_boxes(self):
        if self._face_boxes is None:
            self._face_boxes = _aabb(self.prep.face_corners, self.m)
        return self._face_boxes

    @property
    def obbs(self):
        """The faces' oriented boxes placed: centres (n, 3), axes (n, 3, 3) and half sizes (n, 3)."""
        if self._obbs is None:
            r = self.m[:, :3]
            self._obbs = (self.prep.obb_c @ r.T + self.m[:, 3], self.prep.obb_axes @ r.T, self.prep.obb_h)
        return self._obbs

    def face(self, i: int):
        f = self._faces.get(i)
        if f is None:
            f = self._faces[i] = self.prep.faces[i].Moved(self.loc.wrapped)
        return f

    def contains(self, point: np.ndarray) -> bool:
        from OCP.gp import gp_Pnt
        p = gp_Pnt(*map(float, point))
        for s in self.prep.solids:
            c = BRepClass3d_SolidClassifier(s.Moved(self.loc.wrapped), p, 1e-7)
            if c.State() == TopAbs_IN:
                return True
        return False

    def vertex(self) -> np.ndarray:
        return self.m[:, :3] @ self.prep.vertex + self.m[:, 3]


def _obbs_apart(a: _Item, i: np.ndarray, b: _Item, j: np.ndarray, bound: float) -> np.ndarray:
    """For face pairs (a's faces i, b's faces j): whether their oriented boxes lie more than `bound` apart along
    one of the 15 separating axes (so the faces do too)."""
    (ca, ra, ha), (cb, rb, hb) = a.obbs, b.obbs
    ca, ra, ha, cb, rb, hb = ca[i], ra[i], ha[i], cb[j], rb[j], hb[j]
    t = cb - ca
    axes = [ra[:, k] for k in range(3)] + [rb[:, k] for k in range(3)]
    axes += [np.cross(ra[:, k], rb[:, m]) for k in range(3) for m in range(3)]
    apart = np.zeros(len(i), dtype=bool)
    for ax in axes:
        n = np.linalg.norm(ax, axis=1)
        r_a = (ha * np.abs(np.einsum("nkd,nd->nk", ra, ax))).sum(axis=1)
        r_b = (hb * np.abs(np.einsum("nkd,nd->nk", rb, ax))).sum(axis=1)
        apart |= (n > _AXIS_MIN) & (np.abs((t * ax).sum(axis=1)) > r_a + r_b + bound * n)
    return apart


def _relative(a: _Item, b: _Item) -> tuple:
    """A key for b's placement relative to a's, with their shapes: pairs with the same key are the same geometry
    (a bracket on its own hip's servo at one coxa angle, whichever leg and stance)."""
    ra, rb = a.m[:, :3], b.m[:, :3]
    rel = np.hstack([ra.T @ rb, (ra.T @ (b.m[:, 3] - a.m[:, 3]))[:, None]])
    return id(a.prep), id(b.prep), tuple(np.round(rel, 6).ravel())


_MEMO: dict[tuple, tuple[float, float]] = {}       # _relative -> (distance, the bound it was measured to)
_VOLUMES: dict[tuple, float] = {}


def _distance(a: _Item, b: _Item, bound: float) -> float:
    """The distance between two items if it is at most `bound`, else inf (remembered per relative placement)."""
    key = _relative(a, b)
    hit = _MEMO.get(key)
    if hit is not None:
        d, measured_to = hit
        if d <= measured_to:                               # exact
            return d if d <= bound else math.inf
        if bound <= measured_to:                           # known to be farther than this bound
            return math.inf
    d = _measure(a, b, bound)
    _MEMO[key] = (d, bound)
    return d


def _measure(a: _Item, b: _Item, bound: float) -> float:
    """The distance between two items if it is at most `bound`, else inf: the face pairs whose boxes (axis-aligned,
    then oriented) come within `bound`, in order of their axis-aligned boxes' gap, measured until the next gap
    exceeds the best found; a shape inside the other counts as contact."""
    (a0, a1), (b0, b1) = a.face_boxes, b.face_boxes
    g = _gap(a0[:, None, :], a1[:, None, :], b0[None, :, :], b1[None, :, :])
    flat = g.ravel()
    near = np.flatnonzero(flat <= bound)
    if len(near) and math.isfinite(bound):
        near = near[~_obbs_apart(a, near // g.shape[1], b, near % g.shape[1], bound)]
    best = math.inf
    for k in near[np.argsort(flat[near], kind="stable")]:
        if flat[k] > min(best, bound):
            break
        i, j = divmod(int(k), g.shape[1])
        d = BRepExtrema_DistShapeShape(a.face(i), b.face(j)).Value()
        if d < best:
            best = d
            if best <= _TOUCH:
                return 0.0
    if _inside(a.box, b.box) and b.contains(a.vertex()) or _inside(b.box, a.box) and a.contains(b.vertex()):
        return 0.0
    return best if best <= bound else math.inf


def _inside(a, b) -> bool:
    """Whether box a lies inside box b (so its shape could lie inside b's without their faces meeting)."""
    return bool(np.all(a[0] >= b[0] - _TOUCH) and np.all(a[1] <= b[1] + _TOUCH))


def _volume(a: _Item, b: _Item) -> float:
    """mm^3 the two items' solids share (remembered per relative placement)."""
    key = _relative(a, b)
    if key not in _VOLUMES:
        _VOLUMES[key] = _common_volume(a, b)
    return _VOLUMES[key]


def _common_volume(a: _Item, b: _Item) -> float:
    total = 0.0
    for sa in a.prep.solids:
        for sb in b.prep.solids:
            common = BRepAlgoAPI_Common(sa.Moved(a.loc.wrapped), sb.Moved(b.loc.wrapped)).Shape()
            props = GProp_GProps()
            BRepGProp.VolumeProperties_s(common, props)
            total += props.Mass()
    return total


class _Sweep:
    """A check's candidate pairs, gathered over all its poses, then measured together in order of their boxes' gap:
    the running minimum (from `cap`: nothing farther is measured, the closest is then reported as the cap) prunes
    every pair whose boxes are farther apart, and every pair whose boxes overlap is measured for contact."""

    def __init__(self, cap: float = math.inf):
        self.cap = cap
        self.pairs: list[tuple[str, _Item, _Item]] = []

    def add(self, pose: str, pairs: Iterable[tuple[_Item, _Item]]) -> None:
        self.pairs += [(pose, a, b) for a, b in pairs]

    def run(self) -> SweepReport:
        best, collisions = Gap(self.cap, "", "", ""), []
        if not self.pairs:
            return SweepReport(best, collisions)
        a0, a1 = np.array([a.box[0] for _, a, _ in self.pairs]), np.array([a.box[1] for _, a, _ in self.pairs])
        b0, b1 = np.array([b.box[0] for _, _, b in self.pairs]), np.array([b.box[1] for _, _, b in self.pairs])
        gaps = _gap(a0, a1, b0, b1)
        for k in np.argsort(gaps, kind="stable"):
            if gaps[k] > best.mm:
                break
            pose, a, b = self.pairs[k]
            d = _distance(a, b, best.mm)
            if d < best.mm:
                best = Gap(d, a.name, b.name, pose)
            if d <= _TOUCH:
                v = _volume(a, b)
                if v > P.COLLISION_VOL:
                    collisions.append(Collision(a.name, b.name, round(v, 3), pose))
        return SweepReport(best, collisions)


# --- the robot's parts as sweep items ---

@functools.cache
def _leg_templates() -> tuple[tuple[str, str, _Prep, bool, tuple[str, ...]], ...]:
    """(name, link, prep, keep_out, mates) in the link frames: the leg's solids, its bus-cable keep-outs and the
    coxa lead's run off the bracket spine into the body's loop (cad.body.coxa_lead_exit, moving with the bracket)."""
    out = [(label, link, _prep(s), False, ()) for link, items in leg.link_solids().items() for label, s in items]
    out += [(k.name, k.link, _prep(k.shape), True, k.mates) for k in leg.keep_out_parts()]
    out.append(("coxa_lead_exit", "coxa", _prep(body.coxa_lead_exit()), True, ()))
    return tuple(out)


def _key(angles: Sequence[float]) -> tuple[float, float, float]:
    return tuple(round(float(a), 6) for a in angles)


@functools.lru_cache(maxsize=4096)
def _leg_items(leg_name: str, angles: tuple[float, float, float]) -> tuple[_Item, ...]:
    locs = leg.link_locations(angles)
    hip = body.hip_location(leg_name)
    return tuple(_Item(f"{leg_name}_{name}", prep, hip * locs[link], leg_name, link, ko,
                       tuple(f"{leg_name}_{m}" for m in mates))
                 for name, link, prep, ko, mates in _leg_templates())


def _pose(leg_name: str, angles: Sequence[float], tag: str = "") -> str:
    a = ", ".join(f"{v:.1f}" for v in angles)
    return f"{leg_name}{' ' + tag if tag else ''} ({a})"


@functools.cache
def _obstacles() -> tuple[tuple[str, Shape, Location, bool, str], ...]:
    """(name, solid in its own frame, placement, keep_out, hip) for everything of the body a leg must clear (see
    body_obstacles); hip is the leg a Task 11 keep-out belongs to."""
    from cad.parts import battery_latch
    latch = battery_latch.build().solid
    parts = body.body_parts()
    out = [(label, s, Location() if loc is None else loc, False, "") for label, s, loc, _ in parts]
    out.append(("battery_latch_open", latch, body.open_latch_location(), False, ""))
    at_x = {label: loc for label, _, loc, _ in parts}
    for x in sorted({P.BATT_X_MIN, P.BATT_X_MAX} - {P.BATT_X}):
        for label, s, loc, _ in body.body_parts(x):
            if loc is not None and not np.allclose(_matrix(loc), _matrix(at_x[label])):
                out.append((f"{label}_at_{x:g}", s, loc, False, ""))
        out.append((f"battery_latch_open_at_{x:g}", latch, body.open_latch_location(x), False, ""))
    out += [(k.name, k.shape, Location(), True, k.link) for k in body.keep_out_parts()]
    out += [(k.name, k.shape, Location(), True, "") for k in body.component_keep_outs()]
    return tuple(out)


@functools.cache
def body_obstacles() -> dict[str, Shape]:
    """Everything of the body a leg must clear (body frame): body_solids at BATT_X, the battery's moving parts
    also at the rail's other ends ("<label>_at_<x>"), the latch swung open at each end ("battery_latch_open",
    "battery_latch_open_at_<x>"), Task 11's per-hip keep-outs and Task 12's keep-outs."""
    return {name: s.moved(loc) for name, s, loc, _, _ in _obstacles()}


@functools.cache
def _body_items() -> tuple[_Item, ...]:
    return tuple(_Item(name, _prep(s), loc, "torso", "torso", keep_out, hip=hip)
                 for name, s, loc, keep_out, hip in _obstacles())


def _against_body(a: _Item, b: _Item) -> bool:
    """Whether a leg item counts against a body item: not a leg's cable against the body's cable at its own hip
    (one cable running on), nor mates."""
    if a.keep_out and b.keep_out and b.hip == a.group:
        return False
    return b.name not in a.mates and a.name not in b.mates


def _category(a: _Item) -> str:
    return "keep-outs" if a.keep_out else a.part


# --- stances, strides and neighbours ---

def stride_extremes(stance: str) -> dict[str, tuple[float, float, float]]:
    """A leg's joint angles (sim convention, deg) at the four stride extremes: the foot max_stride / 2 out and in
    along the leg ("along+", "along-") and to either side across it ("across+" toward the leg's +y), at the
    stance's reach and on the ground; angles from leg_ik, which must reach them."""
    st, cfg = STANCES[stance], RobotConfig(mass_props=None)
    h, r, z = GaitParams().max_stride * 1000.0 / 2, P.COXA_LEN + st.reach, -st.height + P.FOOT_R
    out = {}
    for label, (x, y) in (("along+", (r + h, 0.0)), ("along-", (r - h, 0.0)), ("across+", (r, h)),
                          ("across-", (r, -h))):
        a, ok = leg_ik(np.array([x, y, z]) / 1000.0, cfg)
        if not ok:
            raise ValueError(f"{stance}: the stride extreme {label} is out of the leg's reach")
        out[label] = tuple(math.degrees(v) for v in a)
    return out


def gait_poses(stance: str) -> list[tuple[float, float, float]]:
    """The gait's poses (cad.body.gait_angles) at the stance's height: the foot on the ground or at the top of a
    step there."""
    st, step = STANCES[stance], GaitParams().step_height * 1000.0
    ground = -st.height + P.FOOT_R
    return [a for a in body.gait_angles()
            if min(abs(leg.foot_centre(a).Z - z) for z in (ground, ground + step)) < 1e-6]


def coxa_sweep() -> list[float]:
    """The sweeps' coxa angles (cad.leg.coxa_sweep): COXA_RANGE_DEG, both ends, steps of at most COXA_SWEEP_STEP_DEG."""
    return leg.coxa_sweep()


def neighbour_pairs() -> list[tuple[str, str]]:
    """Each pair of legs next to each other round the body (by the hips' azimuth from the body centre)."""
    ring = sorted(LEG_NAMES, key=lambda n: math.atan2(body.hip_location(n).position.Y, body.hip_location(n).position.X))
    return [(ring[i], ring[(i + 1) % len(ring)]) for i in range(len(ring))]


# --- ground, feet, floor ---

def _lowest_under_body(stance: str, coxa_links: bool = True) -> tuple[float, str]:
    """The lowest point (body z, label) of the torso's solids (the latch closed) and, with coxa_links, the six coxa
    links at the stance (they only yaw, so their height is the same at every coxa angle)."""
    placed = list(assembly.torso())
    if coxa_links:
        for n in LEG_NAMES:
            placed += [p for p in assembly.leg_parts(n, assembly.leg_angles(stance)) if p.link == f"{n}_coxa"]
    low = min(placed, key=lambda p: p.solid.bounding_box().min.Z)
    return low.solid.bounding_box().min.Z, low.label


def ground_clearance(stance: str) -> float:
    """mm, the ground (z = -height) to the lowest point of everything under the body: the torso's solids (the latch
    closed) and the coxa links (R50: the brackets' idler arms sit lowest, on BODY_FLOOR)."""
    return STANCES[stance].height + _lowest_under_body(stance)[0]


def belly_clearance(stance: str) -> float:
    """mm, the ground to the torso's own lowest point (its solids, the latch closed; the coxa links left out)."""
    return STANCES[stance].height + _lowest_under_body(stance, coxa_links=False)[0]


def foot_contacts(stance: str) -> dict[str, Vector]:
    """Each foot's contact point (FOOT_R below its sphere centre) in the body frame at the stance."""
    return {n: assembly.foot_centre(n, assembly.leg_angles(stance)) - Vector(0, 0, P.FOOT_R) for n in LEG_NAMES}


def body_floor() -> tuple[float, str]:
    """The lowest point (z, label) of the body's solids, the coxa links (they only yaw) and the battery's parts at
    either end of the rail with the latch closed or open: nothing may go below BODY_FLOOR."""
    keep = {name for name, _, _, keep_out, _ in _obstacles() if keep_out}
    shapes = {name: s for name, s in body_obstacles().items() if name not in keep}
    for n in LEG_NAMES:
        shapes.update((p.label, p.solid) for p in assembly.leg_parts(n, assembly.leg_angles("walk"))
                      if p.link == f"{n}_coxa")
    label = min(shapes, key=lambda k: shapes[k].bounding_box().min.Z)
    return shapes[label].bounding_box().min.Z, label


# --- adjacent legs ---

def _cross(a_items: Iterable[_Item], b_items: Iterable[_Item]) -> list[tuple[_Item, _Item]]:
    b_items = list(b_items)
    return [(a, b) for a in a_items for b in b_items]


def leg_pair_report(a_leg: str, a_angles: Sequence[float], b_leg: str, b_angles: Sequence[float]) -> SweepReport:
    """Two legs at one pose each: their closest pair and collisions (every solid and keep-out of one against
    every one of the other)."""
    sweep = _Sweep()
    sweep.add(f"{_pose(a_leg, a_angles)} / {_pose(b_leg, b_angles)}",
              _cross(_leg_items(a_leg, _key(a_angles)), _leg_items(b_leg, _key(b_angles))))
    return sweep.run()


class _Posed(NamedTuple):
    """Which pose of a check a pose label stands for: the moving (or first) leg and its angles, the other leg and
    its angles."""
    mover: str
    a: tuple[float, float, float]
    other: str
    b: tuple[float, float, float]


def _coxa_sweep_against(stance: str, nb_poses: dict[str, tuple[float, float, float]]
                        ) -> tuple[SweepReport, dict[str, _Posed]]:
    """Each leg sweeping its coxa (coxa_sweep) at the stance, both ways round every neighbour pair, the neighbour at
    each of nb_poses: the closest pair and every collision, and what each pose label stands for."""
    sweep, posed = _Sweep(P.CLEARANCE_CAP), {}
    for p, q in neighbour_pairs():
        for mover, other in ((p, q), (q, p)):
            for coxa in coxa_sweep():
                a = assembly.leg_angles(stance, coxa)
                items = _leg_items(mover, _key(a))
                for tag, b in nb_poses.items():
                    pose = f"{_pose(mover, a)} / {_pose(other, b, tag)}"
                    posed[pose] = _Posed(mover, a, other, b)
                    sweep.add(pose, _cross(items, _leg_items(other, _key(b))))
    return sweep.run(), posed


@functools.cache
def adjacent_stance_report(stance: str) -> SweepReport:
    """R34 (i), the brief's sweep: each leg over its whole coxa range (COXA_RANGE_DEG every COXA_SWEEP_STEP_DEG) at the
    stance, its neighbours at the stance."""
    return _coxa_sweep_against(stance, {"stance": assembly.leg_angles(stance)})[0]


@functools.cache
def adjacent_extremes_report(stance: str) -> SweepReport:
    """R34 (ii), both legs at the tripod gait's stride extremes: each leg in each of its four (stride_extremes)
    against its neighbour in each of its four, every neighbour pair. The sixteen pairings of a neighbour pair are the
    same set whichever leg is taken first, so both ways round are covered once."""
    ext, sweep = stride_extremes(stance), _Sweep(P.CLEARANCE_CAP)
    for p, q in neighbour_pairs():
        for tp, a in ext.items():
            for tq, b in ext.items():
                sweep.add(f"{_pose(p, a, tp)} / {_pose(q, b, tq)}",
                          _cross(_leg_items(p, _key(a)), _leg_items(q, _key(b))))
    return sweep.run()


@functools.cache
def adjacent_leg_report(stance: str) -> SweepReport:
    """The hard adjacent-leg check (R34, R36): (i) adjacent_stance_report, (ii) adjacent_extremes_report and (iii)
    adjacent_sweep_report together, the closest pair of the three and every collision."""
    parts = (adjacent_stance_report(stance), adjacent_extremes_report(stance), adjacent_sweep_report(stance))
    return SweepReport(min((r.closest for r in parts), key=lambda g: g.mm), [c for r in parts for c in r.collisions])


def adjacent_leg_clearance(stance: str) -> float:
    """mm, the minimum of the three parts: each leg's coxa sweep against its neighbours at the stance, both legs at
    their stride extremes, and each leg's coxa sweep against its neighbours at their stride extremes. 0 when they
    touch, CLEARANCE_CAP when nothing comes that close."""
    return adjacent_leg_report(stance).closest.mm


@functools.cache
def _adjacent_sweep(stance: str) -> tuple[SweepReport, dict[str, _Posed]]:
    return _coxa_sweep_against(stance, stride_extremes(stance))


def adjacent_sweep_report(stance: str) -> SweepReport:
    """Part (iii) of the hard adjacent-leg check (R36): each leg sweeping its whole coxa range against its neighbours
    at each of their stride extremes. Under R34 (coxa +-45) it was reported: at walk and tall a middle leg at the top
    of its range met a neighbour at its across-the-leg extreme."""
    return _adjacent_sweep(stance)[0]


def _touching(mover: str, a: Sequence[float], other: str, b: Sequence[float]) -> bool:
    sweep = _Sweep(cap=_TOUCH)                            # contact only: nothing farther is measured
    sweep.add("", _cross(_leg_items(mover, _key(a)), _leg_items(other, _key(b))))
    r = sweep.run()
    return bool(r.closest.a or r.collisions)


@functools.cache
def adjacent_contact_coxa(stance: str) -> float | None:
    """The reported margin: the smallest coxa angle (magnitude, deg) past COXA_RANGE_DEG, stepping out from its ends
    by ROM_RESOLUTION_DEG up to COXA_MARGIN_SEARCH_DEG past them, at which a leg first touches a neighbour at one of
    its stride extremes; None when none does that far out. Within the range part (iii) of the hard check holds."""
    ext, lo, hi = stride_extremes(stance), *P.COXA_RANGE_DEG
    pairs = [pq for p, q in neighbour_pairs() for pq in ((p, q), (q, p))]
    for k in range(1, math.ceil(P.COXA_MARGIN_SEARCH_DEG / P.ROM_RESOLUTION_DEG - 1e-9) + 1):
        d = k * P.ROM_RESOLUTION_DEG
        for c in (lo - d, hi + d):
            a = assembly.leg_angles(stance, c)
            if any(_touching(mover, a, other, b) for mover, other in pairs for b in ext.values()):
                return abs(c)
    return None


# --- legs against the body ---

@functools.cache
def _arm_base_items() -> tuple[_Item, ...]:
    """The arm's base on the pad (the pan turntable unit's fixed parts and the pan servo; assembly.arm_base_parts),
    which the legs must clear too. Not part of _body_items: the arm's own checks (cad.arm) clear the turning links of
    the base separately, and the shoulder turns on the unit."""
    return tuple(_Item(p.label, _prep(p.solid), Location(), "torso", "torso", False) for p in assembly.arm_base_parts())


def _leg_body_pairs(leg_name: str, angles: Sequence[float]) -> list[tuple[_Item, _Item]]:
    """A leg's items against the body's and the arm base's."""
    return [(a, b) for a in _leg_items(leg_name, _key(angles)) for b in (*_body_items(), *_arm_base_items())
            if _against_body(a, b)]


def leg_body_collisions(leg_name: str, angles: Sequence[float]) -> list[Collision]:
    """A leg at one pose against the body: its collisions."""
    sweep = _Sweep(cap=0.0)                              # contact only
    sweep.add(_pose(leg_name, angles), _leg_body_pairs(leg_name, angles))
    return sweep.run().collisions


def _body_sweep(poses: Iterable[tuple[str, Sequence[float], str]]) -> dict[str, SweepReport]:
    """Legs at these poses against the body: per category (_category) the closest pair under CLEARANCE_CAP and
    every collision."""
    sweeps = {c: _Sweep(P.CLEARANCE_CAP) for c in ("coxa", "femur", "tibia", "keep-outs")}
    for leg_name, angles, tag in poses:
        pose = _pose(leg_name, angles, tag)
        by: dict[str, list] = {c: [] for c in sweeps}
        for a, b in _leg_body_pairs(leg_name, angles):
            by[_category(a)].append((a, b))
        for c, pairs in by.items():
            sweeps[c].add(pose, pairs)
    return {c: sw.run() for c, sw in sweeps.items()}


@functools.cache
def leg_body_report(stance: str) -> dict[str, SweepReport]:
    """Every leg over its coxa sweep at the stance and at every gait pose at its height (gait_poses: the stride's
    ends at the stance reach among them), against the whole body (body_obstacles): per category (the coxa, femur and
    tibia links' solids, and the leg's keep-outs) the closest pair and every collision."""
    poses = []
    for n in LEG_NAMES:
        poses += [(n, assembly.leg_angles(stance, c), "") for c in coxa_sweep()]
        poses += [(n, a, "gait") for a in gait_poses(stance)]
    return _body_sweep(poses)


# --- the femur's and the knee's ranges against the body ---

def _meets_body(leg_name: str, angles: Sequence[float]) -> list[Collision]:
    """The femur and tibia links' (and their keep-outs') collisions with the body at this pose."""
    sweep = _Sweep(cap=0.0)
    sweep.add(_pose(leg_name, angles),
              [(a, b) for a, b in _leg_body_pairs(leg_name, angles) if a.part in ("femur", "tibia")])
    return sweep.run().collisions


@functools.cache
def body_rom_report(step_deg: float = 10.0) -> dict[str, tuple[float, str]]:
    """How far each pitch joint gets before the leg meets the body (brief convention: femur from level, knee included
    angle): "femur_min", "femur_max", "knee_min", "knee_max" -> (limit, what stopped it, or "" at the range's end).
    Each joint steps from its stance angle toward each end of its range (every step_deg on cad.leg's grid, and the
    end), the other at the stance, at every leg, stance and coxa angle of the sweep; a limit is the last clear angle
    before the first collision, the most restrictive over all of them."""
    out = {"femur_min": (P.FEMUR_RANGE_DEG[0], ""), "femur_max": (P.FEMUR_RANGE_DEG[1], ""),
           "knee_min": (P.KNEE_RANGE_DEG[0], ""), "knee_max": (P.KNEE_RANGE_DEG[1], "")}
    for name, rng, idx, offset in (("femur", P.FEMUR_RANGE_DEG, 1, 0.0), ("knee", P.KNEE_RANGE_DEG, 2, 90.0)):
        grid = leg._grid(*rng, step_deg)
        for stance in STANCES:
            for n in LEG_NAMES:
                for c in coxa_sweep():
                    base = list(assembly.leg_angles(stance, c))
                    here = base[idx] + offset
                    runs = (("min", [v for v in grid if v < here][::-1]), ("max", [v for v in grid if v > here]))
                    for end, run in runs:
                        last = here
                        for v in run:
                            a = list(base)
                            a[idx] = v - offset
                            hits = _meets_body(n, a)
                            if hits:
                                key = f"{name}_{end}"
                                closer = last > out[key][0] if end == "min" else last < out[key][0]
                                if closer:
                                    h = hits[0]
                                    out[key] = (last, f"{h.a} into {h.b} at {h.pose}")
                                break
                            last = v
    return out


# --- R27: the coupled pose against the body ---

def _r27_poses(knee_deg: float) -> list[tuple[str, tuple[float, float, float], str]]:
    return [(n, (c, P.FEMUR_RANGE_DEG[0], knee_deg - 90.0), "R27") for n in LEG_NAMES for c in coxa_sweep()]


@functools.cache
def r27_body_report(knee_deg: float = P.KNEE_MIN_AT_FEMUR_MIN) -> SweepReport:
    """The R27 boundary pose (femur FEMUR_RANGE_DEG[0], knee knee_deg) at every leg and coxa angle against the
    body: the closest pair of the folded tibia (its foot under the yaw axis; the coxa and femur links stand as in
    the sweeps) and every collision of the leg's solids and keep-outs."""
    r = _body_sweep(_r27_poses(knee_deg))
    return SweepReport(r["tibia"].closest, [c for s in r.values() for c in s.collisions])


def r27_knee_floor() -> float:
    """The smallest knee angle at femur FEMUR_RANGE_DEG[0] that clears the leg itself (KNEE_MIN_AT_FEMUR_MIN, R27)
    and the body at every leg and coxa angle, to ROM_RESOLUTION_DEG."""
    k = P.KNEE_MIN_AT_FEMUR_MIN
    while r27_body_report(k).collisions:
        k += P.ROM_RESOLUTION_DEG
        if k > P.KNEE_RANGE_DEG[1]:
            raise ValueError("no knee angle clears the body at the femur's floor")
    return k


# --- run_all: the build's checks ---

def _gap_text(g: Gap) -> str:
    return f"over {g.mm:g} mm" if not g.a else f"{g.mm:.2f} mm, {g.a} to {g.b} at {g.pose}"


def _sweep_text(r: SweepReport) -> str:
    if not r.collisions:
        return f"clear, closest {_gap_text(r.closest)}"
    worst = max(r.collisions, key=lambda c: c.volume)
    return (f"{len(r.collisions)} collisions, worst {worst.a} into {worst.b} {worst.volume:.1f} mm^3 at {worst.pose}; "
            f"closest {_gap_text(r.closest)}")


def _listed(hits: Sequence) -> str:
    return "clear" if not hits else f"{len(hits)} in the way: " + ", ".join(map(str, hits[:4]))


def _path(hits: Sequence[tuple[float, int, float]]) -> str:
    """A path_overlaps result (cad.paths): clear, or its worst step."""
    if not hits:
        return "clear"
    t, i, v = max(hits, key=lambda h: h[2])
    return f"{len(hits)} steps in the way, worst {v:.2f} mm^3 into obstacle {i} {t:g} mm out"


def _each(found: dict, text: Callable[[Sequence], str] = _listed) -> tuple[bool, str]:
    """One check over several cases (legs, shifts, stations): ok when every case's list is empty; the value names the
    cases that fail, or how many came out clear."""
    bad = {k: v for k, v in found.items() if v}
    if not bad:
        return True, f"clear at all {len(found)}: " + ", ".join(map(str, found))
    return False, "; ".join(f"{k}: {text(v)}" for k, v in bad.items())


_SHIFTS = (-P.PITCH_ASSY_CLEAR / 2, P.PITCH_ASSY_CLEAR / 2)    # a rider anywhere in its axial play (R22)
BATT_PAST_LEGS_ROW = "battery slides out past the rear legs"
ARM_SWEEP_ROW = "arm shoulder sweep clears (D2)"
ARM_RANGE_ROW = "arm pan range (D2)"
ARM_PLUG_ROW = "arm pan servo plugs vs shoulder (BUS_PLUG estimate)"
ARM_STOW_CLEAR_ROW = "arm stowed clear (D5)"
ARM_STOW_BOX_ROW = "arm stowed inside its box (D5)"
ARM_STOW_FORWARD_ROW = "arm stowed points forward (D5)"
ARM_STOW_TORQUE_ROW = "arm stow holding torque (D5)"
ARM_STOW_LOOK_ROW = "arm stowed camera looks ahead (C4)"
ARM_STOW_WEIGHT_ROW = f"arm stow: grams off the gripper for a {P.ARM_STOW_LOOK_DEG:g} deg camera"
ARM_CARRY_CLEAR_ROW = "arm carry clear (carry rule 1)"
ARM_CARRY_LOOK_ROW = "arm carry camera looks ahead (carry rule 2)"
ARM_CARRY_BOX_ROW = "arm carry inside its box (carry rule 3)"
ARM_CARRY_TORQUE_ROW = "arm carry holding torque (carry rule 4)"
ARM_CARRY_GRIP_ROW = "arm carry grip (carry rule 5)"
ARM_CARRY_COM_ROW = "arm carry CoM margin (carry rule 6)"
ARM_CARRY_VIEW_ROW = "arm carry: what each item hides of the camera's view"
ARM_CARRY_STANDING_ROW = "arm carry: standing items"
CAMERA_VIEW_ROW = "wrist camera grasp view (C3)"
CAMERA_JAW_ROW = "wrist camera clears both jaws (C5)"
CAMERA_WRIST_ROW = "wrist camera clears the wrist at every roll (C5)"
CAMERA_STL_ROW = "wrist camera's gripper STLs are current (C5)"
PICK_REACH_ROW = "pick zone reachable (D6)"
PICK_CLEAR_ROW = "pick poses clear the robot (D6)"
PICK_UNFOLD_ROW = "pick unfold and above paths clear over the zone (D6)"
PICK_TORQUE_ROW = "150 g held within sustained torque (D6)"
PICK_COM_ROW = "pick CoM margin (D6)"
PICK_HEAVIEST_ROW = "heaviest item at the far corners (D6)"
TT_BEARING_ROW = "pan bearings: radial load vs the 6808's static rating (unverified)"
TT_SEAT_ROW = "pan bearing seats and ledges at 2x the worst pick"
TT_HUB_BOLT_ROW = "pan hub-to-bracket bolts stay clamped at 2x the worst pick"
TT_FLANGE_BOLT_ROW = "pan unit flange bolts stay clamped at 2x the worst pick"
TT_BRACKET_ROW = "shoulder bracket section at 2x the worst pick"
TT_TWIST_ROW = "pan coupling twist at the sustained torque"
TT_SIDE_ROW = "pan coupling sideways push at its offset"
TT_FLOAT_ROW = "pan coupling axial push over its float"
TT_STALL_ROW = "pan coupling discs at the pan servo's stall"
TT_CARRIER_ROW = "servo fits: arm_pan_carrier (crush ribs, SERVO_CLEAR)"
TT_NOSE_ROW = "pan servo, plugs and leads clear the body (TT_NOSE_CLEAR)"
TT_RUN_ROW = "pan unit: turning parts clear the fixed ones"
TT_REACH_ROW = "pan unit flange bolts reachable with the arm on (its other joints at zero)"
GRIPPER_PART_ROWS = tuple(f"{k}: {n}" for n in so101.TWIN_MESHES for k in ("bed fit", "nut walls"))
"""The twin-jaw gripper's printed parts' bed-fit and nut-wall rows (gripper_part_rows; spec G10, R11). The palm and the
two jaws are cut from the official STEPs; the claw is drawn from params, but its rows are read with theirs, so all of
them fail without the STEPs."""
ARM_STEP_ROWS = (ARM_SWEEP_ROW, ARM_STOW_CLEAR_ROW, ARM_STOW_BOX_ROW, ARM_STOW_LOOK_ROW,
                 ARM_CARRY_CLEAR_ROW, ARM_CARRY_LOOK_ROW, ARM_CARRY_BOX_ROW,
                 PICK_CLEAR_ROW, PICK_UNFOLD_ROW, *GRIPPER_PART_ROWS, TT_BRACKET_ROW, TT_REACH_ROW)
"""The hard rows that fail without the files the arm's solids come from, naming what's missing: the whole arm's
without the STEPs or the camera's STLs (arm.steps_missing); ARM_OFFICIAL_STEP_ROWS only without the official STEPs."""
ARM_OFFICIAL_STEP_ROWS = (ARM_SWEEP_ROW, *GRIPPER_PART_ROWS, TT_BRACKET_ROW)
"""Of ARM_STEP_ROWS, those on the stock parts alone (the shoulder, and the new shoulder bracket cut from its stock
one) and the gripper's parts (the palm and jaws cut from them, the claw read with them): they need the official STEPs
(arm.official_steps_missing), not the camera's STLs."""
STEP_SHAPED_ROW = "print STEPs trimmed to the vendor STEPs (R47)"


def part_checks() -> list[CheckResult]:
    """Every printed part: in its print pose inside the bed and standing on a flat face (cad.part), its nut pockets
    walled (cad.fasteners); the leg parts' wall probes (MIN_WALL round the case-screw counterbores and in the idler
    cheeks' lips, round the belly plate's heat-set insert in the femur, FOOT_CAP_WALL_MIN round the foot cap; the
    wrist camera bracket's round its four holes) and the bottom plate's tie slots and both plates' small through-cuts
    MIN_WALL off the edge, its coxa plug windows BODY_PLUG_WINDOW_WALL off it; the support-free scan for the parts
    printed without supports or long bridges (the tibia's yoke and its cap, the belly plate; the tibia's shank, its
    idler face's bridges up to PRINT_BRIDGE_MAX; the other parts carry short bridges the part tests accept); reported
    (R47), whether the parts trimmed to a vendor STEP's solid (cad.vendor_parts.STEP_SHAPED_PRINTS) were, or to its
    datasheet box because the STEP isn't in cad/vendor/; and the twin-jaw gripper's parts' bed-fit and nut-wall rows
    (gripper_part_rows)."""
    from cad.part import overhangs, probe_misses
    from cad.parts import body_bottom, body_top, build_all, coxa_bracket, foot_cap, wrist_cam_bracket
    from cad.parts import femur as femur_mod
    from cad.parts import tibia as tibia_mod
    out = []
    parts = build_all()
    for name, part in parts.items():
        out += _print_rows(name, part)
    for mod in (femur_mod, coxa_bracket, tibia_mod, foot_cap, wrist_cam_bracket):    # walls round holes, lips
        probes, part = mod.wall_probes(), mod.build()
        miss = probe_misses(part, probes)
        out.append(CheckResult(f"walls: {part.name}", not miss, f"{len(probes)} wall probes, " + _listed(miss), True))
    walls = {n: body_bottom.tie_slot_edge_wall(n) for n in LEG_NAMES}
    n = min(walls, key=walls.get)
    out.append(CheckResult("walls: body_bottom tie slots", walls[n] >= P.MIN_WALL,
                           f"{walls[n]:.2f} mm to the plate's edge at {n} (MIN_WALL {P.MIN_WALL:g})", True))
    windows = {n: body_bottom.plug_window_edge_wall(n) for n in LEG_NAMES}
    n = min(windows, key=windows.get)
    out.append(CheckResult("walls: body_bottom plug windows", windows[n] >= P.BODY_PLUG_WINDOW_WALL - 1e-6,
                           f"{windows[n]:.2f} mm to the plate's edge at {n} "
                           f"(BODY_PLUG_WINDOW_WALL {P.BODY_PLUG_WINDOW_WALL:g})", True))
    near =[msg for plate in (body_bottom, body_top) for msg in body.edge_wall_problems(plate.build())]
    out.append(CheckResult("walls: plate holes to the edge", not near,
                           "none" if not near else "; ".join(near) + f" (MIN_WALL {P.MIN_WALL:g})", True))
    for name, bridge in (("tibia", P.PRINT_TEARDROP_MIN_D), ("tibia_shank", P.PRINT_BRIDGE_MAX),
                         ("foot_cap", P.PRINT_TEARDROP_MIN_D), ("belly_plate", P.PRINT_TEARDROP_MIN_D)):
        bad = overhangs(parts[name], bridge=bridge)
        out.append(CheckResult(f"support-free: {name}", not bad, f"{len(bad)} faces overhang", False))
    out.append(CheckResult(STEP_SHAPED_ROW, not vendor_parts.step_shaped_prints_missing(),
                           vendor_parts.step_shaped_text(), False))
    return out + gripper_part_rows()


def _print_rows(name: str, part) -> list[CheckResult]:
    """A printed part's bed-fit row (in its print pose inside the bed, standing on PRINT_FIRST_LAYER_MIN of a flat
    face: cad.part) and nut-wall row (its pockets walled, cad.fasteners, and one nut to each), both hard."""
    from cad.fasteners import nut_wall_violations
    from cad.part import first_layer_area, fits_bed, print_bbox
    bb, area = print_bbox(part), first_layer_area(part)
    bad = nut_wall_violations(part.solid, part.nut_pockets)
    return [CheckResult(f"bed fit: {name}", fits_bed(part) and area >= P.PRINT_FIRST_LAYER_MIN,
                        f"{bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f} mm, lowest z {bb.min.Z:.2f}, "
                        f"{area:.0f} mm^2 on the bed", True),
            CheckResult(f"nut walls: {name}", not bad and part.nuts == len(part.nut_pockets),
                        f"{len(part.nut_pockets)} pockets, {len(bad)} under M3_NUT_WALL, {part.nuts} nuts", True)]


def gripper_part_rows() -> list[CheckResult]:
    """The twin-jaw gripper's parts (cad.twin_jaw.parts: the palm, the two jaws and the claw), each's bed-fit and
    nut-wall rows as part_checks' (R11, spec G10): GRIPPER_PART_ROWS. The palm and the jaws are cut from the official
    STEPs; the claw is drawn from params and builds without them, but its rows are read with theirs: without the STEPs
    each row, the claw's too, fails hard, naming what's missing (arm.official_steps_missing)."""
    if not so101.official_steps_present():
        missing = arm.official_steps_missing()
        return [CheckResult(name, False, missing, True) for name in GRIPPER_PART_ROWS]
    from cad import twin_jaw
    return [row for name, part in twin_jaw.parts().items() for row in _print_rows(name, part)]


def rear_boss_row() -> CheckResult:
    """Minor 6, hard: the room behind the STS3250 for its rear boss (cad.parts.coxa_bracket.rear_boss_room), so its
    measured idler_boss_h reaches a check while the servo is a placeholder box with no boss."""
    from cad.parts import coxa_bracket
    room, need, modelled = coxa_bracket.rear_boss_room()
    return CheckResult("STS3250 rear boss clears the holder arm", room >= need - _MM_TOL,
                       f"PITCH_BACK_GAP {room:g} mm behind the housing, the boss needs {need:g}: idler_boss_h "
                       f"{P.STS3250_GEOM.idler_boss_h:g} (UNVERIFIED, taken as proud of the housing's back) + "
                       f"PITCH_AXIAL_GAP {P.PITCH_AXIAL_GAP:g}" + (
                           "" if modelled else "; the placeholder STS3250 models no boss, so this row is the only "
                           "check its idler_boss_h reaches"), True)


KNEE_RIB_ROW = "crush ribs: knee STS3215 (R48)"


def knee_rib_row() -> CheckResult:
    """R48, hard (the leg redesign's Task 7): the knee STS3215's crush ribs in the femur (femur.rib_problems): each
    crushes as designed against the servo's STEP, and the femur less its ribs clears the servo. The ribs are set
    against the STEP's measured housing (femur.knee_ribs), so without it (the datasheet box stands in) the row fails
    naming the file."""
    from cad.parts import crush_rib
    from cad.parts import femur as femur_mod
    if not vendor_parts.load("sts3215").from_step:
        return CheckResult(KNEE_RIB_ROW, False, f"cad/vendor/{P.VENDOR['sts3215'].file} is missing "
                           "(cad/vendor/MANIFEST.md): the ribs are set against its measured housing", True)
    n, h = len(femur_mod.knee_ribs()), femur_mod.rib_problems()
    return CheckResult(KNEE_RIB_ROW, not h,
                       f"{n} ribs, FIT_CRUSH {P.FIT_CRUSH:g} mm, within {crush_rib.CRUSH_TOL:.0%} of their designed "
                       f"crush: {_listed(h)}", True)


BRACKET_RIB_ROW = "crush ribs: STS3250 in the bracket (R48)"


def bracket_rib_row() -> CheckResult:
    """R48, hard (the leg redesign's Task 8): the STS3250's crush ribs in the coxa bracket (coxa_bracket.rib_problems):
    each crushes as designed against the servo, and the bracket less its ribs clears it. The STS3250 has no STEP, so
    the ribs are set against its placeholder housing (STS3250_GEOM), and the row says so."""
    from cad.parts import coxa_bracket, crush_rib
    n, h = len(coxa_bracket.sts3250_ribs()), coxa_bracket.rib_problems()
    return CheckResult(BRACKET_RIB_ROW, not h,
                       f"{n} ribs, FIT_CRUSH {P.FIT_CRUSH:g} mm, within {crush_rib.CRUSH_TOL:.0%} of their designed "
                       f"crush, set against the UNVERIFIED STS3250 placeholders (STS3250_GEOM): {_listed(h)}", True)


CRADLE_ROW = "crush ribs: coxa STS3215 cradle (R48)"


def cradle_row() -> CheckResult:
    """R48, hard (the leg redesign's Task 9): the coxa STS3215s' crush ribs in the top plate's cradles
    (body_top.cradle_problems): at every hip each crushes as designed against the servo's STEP, and the plate less its
    ribs clears the servo. The ribs are set against the STEP's measured housing (body_top.cradle_ribs), so without it
    (the datasheet box stands in) the row fails naming the file, as knee_rib_row does."""
    from cad.parts import body_top, crush_rib
    if not vendor_parts.load("sts3215").from_step:
        return CheckResult(CRADLE_ROW, False, f"cad/vendor/{P.VENDOR['sts3215'].file} is missing "
                           "(cad/vendor/MANIFEST.md): the ribs are set against its measured housing", True)
    n, h = sum(len(body_top.cradle_ribs(leg)) for leg in LEG_NAMES), body_top.cradle_problems()
    return CheckResult(CRADLE_ROW, not h,
                       f"{n} ribs at {len(LEG_NAMES)} hips, FIT_CRUSH {P.FIT_CRUSH:g} mm, within "
                       f"{crush_rib.CRUSH_TOL:.0%} of their designed crush: {_listed(h)}", True)


BELLY_FIT_ROW = "belly plate: seat, swing, ribs and screw (R48)"


def belly_fit_row() -> CheckResult:
    """R48, hard (the leg redesign's Task 10): the belly plate in the femur (belly_plate.fit_problems). Seated, it
    clears the femur; the crush ribs on the arm's rebate crush the ear's ends as designed; it goes on lip first and
    swings up clear of it and, the knee at BELLY_FIT_KNEE_DEG, of the tibia; its own crush ribs crush as designed
    against the knee servo's STEP; its screw is reached from below with the tibia on and its head clears the tibia.
    Its ribs are set against the STEP's measured housing, so without it the row fails naming the file, as
    knee_rib_row does."""
    from cad.parts import belly_plate, femur
    if not vendor_parts.load("sts3215").from_step:
        return CheckResult(BELLY_FIT_ROW, False, f"cad/vendor/{P.VENDOR['sts3215'].file} is missing "
                           "(cad/vendor/MANIFEST.md): the plate's ribs are set against its measured housing", True)
    n, e, h = len(belly_plate.ribs()), len(femur.belly_ribs()), belly_plate.fit_problems()
    d, k = belly_plate.head_clearance()
    return CheckResult(BELLY_FIT_ROW, not h,
                       f"{n} ribs under the servo, FIT_CRUSH {P.FIT_CRUSH:g} mm, and {e} on the ear's ends, "
                       f"BELLY_EAR_CRUSH {P.BELLY_EAR_CRUSH:g} mm; lip first, "
                       f"tilted {P.BELLY_SWING_DEG:g} deg, clear of the femur and, at knee "
                       f"{P.BELLY_FIT_KNEE_DEG:g} deg, of the tibia; one M3 x {belly_plate.screw_length()} into a "
                       f"heat-set insert, its head {d:.1f} mm off the tibia at nearest (knee {k:g} deg): "
                       f"{_listed(h)}", True)


def fit_checks() -> list[CheckResult]:
    """The leg parts' fits (cad.parts): each servo in its seat (and the STEP stand-ins), the axle screws clear of the
    servos, the bracket's case-screw pads out of the housing's clearance, the nut slots (R21), the femur's knee-lead
    groove (R25, R28), the crush ribs on the knee servo and the STS3250 and, in the top plate's cradles, on the coxa
    servos (R48, `knee_rib_row`, `bracket_rib_row`, `cradle_row`), the belly plate in the femur (`belly_fit_row`), the
    cap on the tibia; each rider against its holder over its joint's range (the femur in the bracket, every
    JOINT_SWEEP_STEP_DEG[0]; the tibia and cap at the femur's end, every JOINT_SWEEP_STEP_DEG[1]), the clevis room and
    the tibia off the femur's flank; the room behind the STS3250 for its rear boss (coxa_bracket.rear_boss_room:
    idler_boss_h reaches no geometry while the servo is a placeholder box)."""
    from cad.part import probe_misses
    from cad.parts import coxa_bracket, foot_cap
    from cad.parts import femur as femur_mod
    from cad.parts import tibia as tibia_mod
    bracket, femur, tibia = coxa_bracket.build(), femur_mod.build(), tibia_mod.build()
    out = []
    for name, mod in (("coxa_bracket", coxa_bracket), ("femur", femur_mod)):
        out.append(CheckResult(f"servo fits: {name}", not (h := mod.servo_fit_overlaps()), _listed(h), True))
    v = coxa_bracket.servo_path_overlap()
    out.append(CheckResult("STS3250 slides into the bracket", v <= P.COLLISION_VOL,
                           f"{v:.3f} mm^3 of bracket in its path out of the seat", True))
    for name, mod in (("coxa_bracket", coxa_bracket), ("femur", femur_mod)):
        v = mod.axle_screw_overlap()
        out.append(CheckResult(f"axle screw clear of the servo: {name}", v < P.CLEAR_VOL,
                               f"{v:.3f} mm^3 (M3_D {P.M3_D:g} full length)", True))
    v = coxa_bracket.case_pad_overlap()
    out.append(CheckResult("case-screw pads clear the STS3250's housing", v < P.CLEAR_VOL,
                           f"{v:.3f} mm^3 of bracket within SERVO_CLEAR of it", True))
    out.append(rear_boss_row())
    for name, mod in (("coxa_bracket", coxa_bracket), ("femur", femur_mod)):
        out.append(CheckResult(f"nut slot captured and reachable (R21): {name}", not (h := mod.nut_slot_problems()),
                               _listed(h), True))
    out.append(CheckResult("knee lead groove (R25, R28)", not (h := femur_mod.knee_groove_problems()), _listed(h),
                           True))
    out.append(knee_rib_row())
    out.append(bracket_rib_row())
    out.append(cradle_row())
    out.append(belly_fit_row())
    v, h = foot_cap.tibia_overlap(), foot_cap.fit_problems()
    out.append(CheckResult("foot cap on the tibia", v <= P.COLLISION_VOL and not h,
                           f"{v:.3f} mm^3 shared; press fit, bolt head and nut: {_listed(h)}", True))
    femur_degs = leg._even(*P.FEMUR_RANGE_DEG, P.JOINT_SWEEP_STEP_DEG[0])
    ok, text = _each({f"{round(d, 1):g}": coxa_bracket.femur_range_overlaps(d) for d in femur_degs})
    out.append(CheckResult("femur range vs bracket and STS3250", ok, f"femur deg {text}", True))
    knee_degs = leg._even(*P.KNEE_RANGE_DEG, P.JOINT_SWEEP_STEP_DEG[1])
    ok, text = _each({f"{round(d, 1):g}": tibia_mod.femur_end_overlaps(d) for d in knee_degs})
    out.append(CheckResult("knee range: tibia and cap vs femur end and STS3215 (R26)", ok, f"knee deg {text}", True))
    for name, part, probes in (("bracket inside the femur's clevis", bracket, coxa_bracket.clevis_probes()),
                               ("tibia off the femur's flank", tibia, tibia_mod.flank_probes()),
                               ("knee cavity open below", femur, femur_mod.knee_cavity_probes())):
        miss = probe_misses(part, probes)
        out.append(CheckResult(name, not miss, f"{len(probes)} probes, " + _listed(miss), True))
    return out


def assembly_checks() -> list[CheckResult]:
    """The assembly order (R19, R22, R25, R28), each step a path from clear to seated (cad.paths.path_overlaps),
    every rider anywhere in its axial play (shifted half of PITCH_ASSY_CLEAR either way): the servos slide into their
    holders, then the plugs go on (before the servo they would ride into the arm), the knee lead lays into its
    groove before the knee servo, every lead lays in at each lay-in station, the riders slide on past the plugged
    leads, the femur onto the bracket, the tibia onto the femur, the bracket onto the stand-ins and onto the body at
    every hip, and the coxa plugs go on through the bottom plate's window."""
    from cad.parts import coxa_bracket
    from cad.parts import tibia as tibia_mod
    out = []
    for joint in ("hip", "knee"):
        h, before = leg.plug_on_overlaps(joint), leg.plugs_before_servo_overlap(joint)
        out.append(CheckResult(f"plugs go on after the servo: {joint}", not h and before > P.COLLISION_VOL,
                               f"seated: {_path(h)}; plugged first they'd cut {before:.1f} mm^3 of the holder", True))
    h = leg.knee_lead_lay_in_overlaps()
    out.append(CheckResult("knee lead lays in before the knee servo", not h, _path(h), True))
    ok, text = _each({st.name: leg.lay_in_problems(st.name) for st in leg.lay_in_stations()})
    out.append(CheckResult("leads lay in from outside (R28)", ok, text, True))
    for joint in ("hip", "knee"):
        ok, text = _each({f"{t:+g}": leg.rider_overlaps(joint, t) for t in _SHIFTS}, _path)
        out.append(CheckResult(f"rider slides on past the plugged leads: {joint}", ok, f"shift {text}", True))
    for name, f in (("femur onto the bracket", coxa_bracket.femur_insertion_overlaps),
                    ("tibia onto the femur", tibia_mod.insertion_overlaps),
                    ("bracket onto the yaw-stack stand-ins", coxa_bracket.insertion_overlaps)):
        ok, text = _each({f"{t:+g}": f(t) for t in _SHIFTS}, _path)
        out.append(CheckResult(f"insertion path: {name}", ok, f"shift {text}", True))
    ok, text = _each({f"{n} {t:+g}": body.bracket_insertion_overlaps(n, t) for n in LEG_NAMES for t in _SHIFTS}, _path)
    out.append(CheckResult("insertion path: bracket onto the body", ok, text, True))
    ok, text = _each({n: body.coxa_plug_overlaps(n) for n in LEG_NAMES}, _path)
    out.append(CheckResult("coxa plugs go on through the window", ok, text, True))
    return out


def leg_checks() -> list[CheckResult]:
    """The leg (cad.leg): its foot where the sim puts it at each stance, no self-collision at any pose the gait asks
    for (cad.body.gait_angles), its range of motion (rom_report) covering what the gait uses, and the R27 floor."""
    out = []
    for name, st in STANCES.items():
        e = leg.fk_error(st.sim_angles_deg())
        out.append(CheckResult(f"FK match: {name}", e <= P.FK_MATCH_TOL, f"{e:.1e} mm off the sim's leg_fk", True))
    gait = body.gait_angles()
    corners = list(itertools.product(P.COXA_RANGE_DEG, P.FEMUR_RANGE_DEG, (k - 90.0 for k in P.KNEE_RANGE_DEG)))
    e, a = max((leg.fk_error(a), a) for a in list(gait) + corners)
    out.append(CheckResult("FK match over the gait and the range corners", e <= P.FK_MATCH_TOL,
                           f"{len(gait)} gait poses and {len(corners)} corners, worst {e:.1e} mm at "
                           f"{tuple(round(v, 1) for v in a)}", True))
    bad = [(a, h) for a in gait if (h := leg.collisions(a))]
    out.append(CheckResult("leg self-collision over the gait", not bad, f"{len(gait)} poses, " + _listed(bad), True))
    rom = leg.rom_report()
    femur_need, knee_need = max(a[1] for a in gait), min(a[2] + 90.0 for a in gait)
    out.append(CheckResult("range of motion covers the gait",
                           rom["femur_max"] >= femur_need and rom["knee_min"] <= knee_need,
                           f"femur {rom['femur_min']:g}..{rom['femur_max']:g} deg (the gait up to {femur_need:.1f}), "
                           f"knee {rom['knee_min']:g}..{rom['knee_max']:g} (the gait down to {knee_need:.1f})", True))
    out.append(knee_floor_row(rom["knee_min_at_femur_min"]))
    for joint, step in zip(("femur", "knee"), P.CABLE_SWEEP_STEP_DEG):
        h = leg.keep_out_sweep_hits(joint)
        out.append(CheckResult(f"bus keep-outs clear over the {joint} range", not h,
                               f"every {step:g} deg: " + ("clear" if not h else
                                                         f"{len(h)} poses, first {_listed(next(iter(h.values())))}"),
                               True))
    out.append(CheckResult("knee lead inside the femur arm (R25)", not (h := leg.knee_lead_arm_problems()), _listed(h),
                           True))
    ok, text = _each({link: leg.tie_problems(link) for link in ("coxa", "femur")})
    out.append(CheckResult("ties close round their leads", ok, text, True))
    out.append(CheckResult("knee lead tied both sides of the hip", not (h := leg.knee_lead_tie_problems()), _listed(h),
                           True))
    return out


def knee_floor_row(k: float) -> CheckResult:
    """The reported R27 row: the knee's floor at the femur's floor as cad.leg.rom_report measures it, the leg alone
    (k), against KNEE_MIN_AT_FEMUR_MIN. ok when k is at most the param: the body may set it higher (R67; the "R27
    boundary pose vs body" row, r27_knee_floor), and the value says which governs. Above it, the value to set."""
    param = P.KNEE_MIN_AT_FEMUR_MIN
    if k > param:
        why = f"; measured: set KNEE_MIN_AT_FEMUR_MIN = {k:g}"
    elif k == param:
        why = ", the leg governs"
    else:
        why = ", set by the body (the R27 boundary pose vs body row)"
    return CheckResult("knee floor at the femur's floor (R27)", k <= param,
                       f"the leg alone from knee {k:g} deg at femur {P.FEMUR_RANGE_DEG[0]:g}; KNEE_MIN_AT_FEMUR_MIN "
                       f"{param:g}{why}", False)


# --- the Jetson case's cover lifted off ---

_LIFT_STEP = 0.1     # mm: the cover's lift steps (not a part dimension); between two steps a clearance falls at most
                     # half a step under the nearer step's, as it changes no faster than the lift
_LIFT_SKIP = ("jetson", "deck", "jetson_cover")   # what the lifting cover may touch: the kit (its mate), the deck it
                                                  # sits on, and the cover itself where it sits


class CoverLift(NamedTuple):
    """The cover lifted straight off (cover_lift): the sweep's report (its closest pair, at a step, and every
    collision), how far up it goes (mm: from its seat until its underside is level with the top of the highest body
    solid within its plan; the last step is past it) and the step (mm)."""
    report: SweepReport
    lift: float
    step: float

    @property
    def least(self) -> float:
        """mm: the least clearance on the way up, between the steps too: the closest at a step less half a step."""
        return max(0.0, self.report.closest.mm - self.step / 2)

    @property
    def clears(self) -> bool:
        """No collision, and `least` is CASE_LIFT_CLEAR or more."""
        return not self.report.collisions and self.least >= P.CASE_LIFT_CLEAR - _MM_TOL


def cover_lift(cover: Shape | None = None) -> CoverLift:
    """The Jetson case's cover lifted straight up off its magnets, from its seat (cad.jetson_case.cover_location)
    every _LIFT_STEP until its underside is above the top of every body solid within its plan (their bounding boxes,
    the kit's the highest), against every body solid the legs clear (`_obstacles`: the body's solids, the battery's
    moving parts at the rail's ends and the latch open; not the keep-outs) but _LIFT_SKIP's, measured up to
    CLEARANCE_CAP. `cover`, in the case frame, defaults to the body's (cad.jetson_case.cover_or_box: the user's mesh or
    its stand-in). Steps, not a swept solid: the cover is the user's mesh of planar triangles, and the half-step bound
    (CoverLift.least) makes the steps' minimum a bound for the whole lift."""
    shape = jetson_case.cover_or_box()[0] if cover is None else cover
    seat = jetson_case.cover_location()
    solids = [it for it in _body_items() if not it.keep_out and it.name != "jetson_cover"]
    seated = _Item("jetson_cover", _prep(shape), seat, "torso", "torso", False)
    (x0, y0, z0), (x1, y1, _) = seated.box
    tops = [b.box[1][2] for b in solids
            if b.box[0][0] < x1 and b.box[1][0] > x0 and b.box[0][1] < y1 and b.box[1][1] > y0]
    lift = float(max([0.0] + [z - z0 for z in tops]))
    obstacles = [b for b in solids if b.name not in _LIFT_SKIP]
    sweep = _Sweep(P.CLEARANCE_CAP)
    for k in range(math.floor(lift / _LIFT_STEP) + 2):
        h = k * _LIFT_STEP
        moved = _Item("jetson_cover", seated.prep, Location((0.0, 0.0, h)) * seat, "torso", "torso", False)
        sweep.add(f"lifted {h:.1f} mm", [(moved, b) for b in obstacles])
    return CoverLift(sweep.run(), lift, _LIFT_STEP)


def cover_lift_row() -> CheckResult:
    """Hard: the cover comes off its magnets without touching anything (cover_lift): the least clearance on the way
    up against CASE_LIFT_CLEAR, the closest step's pair and lift, and every collision."""
    lift = cover_lift()
    r, c = lift.report, lift.report.closest
    text = (f"at least {lift.least:.3f} mm (CASE_LIFT_CLEAR {P.CASE_LIFT_CLEAR:g}): {c.mm:.3f} at the closest step, "
            f"{c.a} to {c.b} {c.pose}, less half the {lift.step:g} mm step; lifted straight up to {lift.lift:.2f} mm, "
            "its rim over the kit's top, every body solid but the kit and the deck")
    if r.collisions:
        text += f"; {len(r.collisions)} collisions: " + ", ".join(f"{k.a} into {k.b} {k.volume:g} mm^3 {k.pose}"
                                                                  for k in r.collisions[:4])
    return CheckResult("Jetson case cover lifts off", lift.clears, text, True)


def body_checks() -> list[CheckResult]:
    """The body floor (the body, the coxa brackets, the battery's parts) and Task 12's component checks (cad.body),
    the battery's way out past the rear legs (Important 6), the Jetson case's cover lifted off (`cover_lift_row`), and
    what is reported: the battery's travel against its first target and how far the rear legs may swing for it to
    slide out. A placement row that fails adds the COMPONENT_POS values its comments work out to today
    (cad.body.component_pos_hint)."""
    out = []
    hint = body.component_pos_hint()
    z, label = body_floor()
    out.append(CheckResult("BODY_FLOOR", z >= P.BODY_FLOOR - 1e-6,
                           f"lowest point z {z:.2f} ({label}), BODY_FLOOR {P.BODY_FLOOR:g}", True))
    out.append(CheckResult("components don't overlap", not (ov := body.component_overlaps()),
                           _listed(ov) + (hint if ov else ""), True))
    out.append(CheckResult("body parts only touch", not (ov := body.body_solid_overlaps()),
                           _listed(ov) + (hint if ov else ""), True))
    out.append(CheckResult("battery rail travel and limits (R29)", not (h := body.battery_travel_problems()),
                           _listed(h), True))
    for x in (P.BATT_X_MIN, P.BATT_X_MAX):
        out.append(CheckResult(f"battery slides out: x {x:g}", not (h := body.battery_slide_hits(x)), _listed(h), True))
        out.append(CheckResult(f"{BATT_PAST_LEGS_ROW}: x {x:g}", not (h := body.battery_leg_slide_hits(x)),
                               "the legs at the walk stance, every coxa 0 (the README's removal), the pack and its "
                               "XT60 slid out behind them: " + _listed(h), True))
        out.append(CheckResult(f"battery at the rail's end: x {x:g}", not (h := body.battery_end_problems(x)),
                               _listed(h), True))
        out.append(CheckResult(f"latch key turns: x {x:g}", not (h := body.latch_key_hits(x)), _listed(h), True))
    top = min(abs(a) for a in P.COXA_RANGE_DEG)
    ends = {x: body.battery_leg_slide_limit(x) for x in (P.BATT_X_MIN, P.BATT_X_MAX)}
    lim = None if None in ends.values() else min(ends.values())
    out.append(CheckResult("battery slides out: rear coxa limit", lim is not None,
                           "blocked by the rear legs even at coxa 0" if lim is None else
                           f"slides out with both rear legs swung up to {lim:g} deg rearward"
                           + (f", every swing of COXA_RANGE_DEG ({top:g})" if lim >= top else
                              f", not further (COXA_RANGE_DEG to {top:g})")
                           + " (rail ends: " + ", ".join(f"x {x:g} {v:g}" for x, v in ends.items()) + ")", False))
    for x in (P.BATT_X_MIN, (P.BATT_X_MIN + P.BATT_X_MAX) / 2, P.BATT_X_MAX):
        out.append(CheckResult(f"XT60 unplugs from below: x {x:g}", not (h := body.xt60_reach_hits(x)), _listed(h),
                               True))
    out.append(CheckResult("hips match the sim's leg mounts", not (h := body.hip_problems()), _listed(h), True))
    ok, text = _each({n: body.coxa_axle_problems(n) for n in LEG_NAMES})
    out.append(CheckResult("coxa axle and its nut slot (R21)", ok, text, True))
    out.append(CheckResult("nothing on the top plate under a horn arm", not (h := body.horn_arm_problems()),
                           _listed(h), True))
    ok, text = _each({n: body.coxa_lead_tie_problems(n) for n in LEG_NAMES})
    out.append(CheckResult("coxa lead ties", ok, text, True))
    out.append(CheckResult("coxa lead reaches its loop over the coxa range", not (h := body.coxa_lead_loop_problems()),
                           _listed(h), True))
    ok, text = _each({n: body.deck_lead_problems(n) for n in LEG_NAMES})
    out.append(CheckResult("bus leads reach the adapter", ok, text, True))
    out.append(CheckResult("adapter ports have room", not (h := body.adapter_port_problems()), _listed(h), True))
    pre = ", ".join(f"({x:g}, {y:g})" for x, y in P.DECK_POST_PRELOAD)
    out.append(CheckResult("deck post screws go in", not (h := body.post_screw_problems()),
                           _listed(h) if h else "from above, a hex driver to each head, with "
                           + ", ".join(P.DECK_AFTER_POSTS) + " not on yet (DECK_AFTER_POSTS)"
                           + (f"; dropped in first: {pre} (DECK_POST_PRELOAD)" if pre else ""), True))
    gap = body.urt2_case_gap()
    out.append(CheckResult("URT-2s beside the case", gap > 0,
                           f"{gap:.1f} mm off the case ({body._PLACEMENT_GAP:g} wanted; the deck's edge less MIN_WALL "
                           "round its bolts)", False))
    r = body.imu_centre_offset()
    out.append(CheckResult("IMU near the centre", r <= P.IMU_CENTRE_MAX,
                           f"{r:.1f} mm off in plan (IMU_CENTRE_MAX {P.IMU_CENTRE_MAX:g})" + (
                               "" if r <= P.IMU_CENTRE_MAX else
                               "; set COMPONENT_POS['bno085'] x, y within it of (0, 0)"), True))
    out.append(CheckResult("airflow over the Jetson", not (h := body.airflow_hits()), _listed(h) + (hint if h else ""),
                           True))
    out.append(CheckResult("Jetson case cover", True, "the user's mesh" if jetson_case.cover_or_box()[1] else
                           f"stand-in box (no case 3MF: {jetson_case.FETCH})", False))
    out.append(cover_lift_row())
    out.append(CheckResult("arm keep-out empty", not (h := body.arm_keepout_hits() + body.arm_pad_problems()),
                           _listed(h) + (hint if h else ""), True))
    travel = P.BATT_X_MAX - P.BATT_X_MIN
    out.append(CheckResult("battery travel vs target", travel >= P.BATT_RAIL_TRAVEL_TARGET,
                           f"{travel:g} mm (target {P.BATT_RAIL_TRAVEL_TARGET:g}, R29)", False))
    return out


def robot_checks() -> list[CheckResult]:
    """The robot at each stance (cad.assembly): ground clearance (R50: the lowest point under the body, the coxa
    links' idler arms; hard walking; the torso's own belly in the text), the feet on the ground, adjacent
    legs and the legs against the body over their sweeps, and the R27 pose against the body."""
    out = []
    for name in STANCES:
        z, label = _lowest_under_body(name)
        c, belly = STANCES[name].height + z, belly_clearance(name)
        out.append(CheckResult(f"ground clearance: {name}", c >= P.GROUND_CLEARANCE_MIN - _MM_TOL,
                               f"{c:.2f} mm to the lowest point under the body ({label}; GROUND_CLEARANCE_MIN "
                               f"{P.GROUND_CLEARANCE_MIN:g}); the torso's belly {belly:.2f} mm", name == "walk"))
    for name, st in STANCES.items():
        off = max(abs(p.Z + st.height) for p in foot_contacts(name).values())
        lowest = min(p.solid.bounding_box().min.Z for p in assembly.robot(name))
        out.append(CheckResult(f"feet on the ground: {name}",
                               off <= P.FOOT_GROUND_TOL and abs(lowest + st.height) <= P.FOOT_GROUND_TOL,
                               f"contacts within {off:.1e} mm of z {-st.height:g}, robot's lowest point {lowest:.2f}",
                               True))
    for name in STANCES:
        r, parts = adjacent_leg_report(name), (adjacent_stance_report(name), adjacent_extremes_report(name),
                                               adjacent_sweep_report(name))
        out.append(CheckResult(f"adjacent legs: {name}", r.closest.mm > 0 and not r.collisions,
                               "; ".join(f"{what}: {_sweep_text(p)}" for what, p in zip(
                                   ("coxa sweep, neighbours at the stance", "both at stride extremes",
                                    "coxa sweep, neighbours at stride extremes"), parts)), True))
        c, hi = adjacent_contact_coxa(name), P.COXA_RANGE_DEG[1]
        far = hi + P.COXA_MARGIN_SEARCH_DEG
        out.append(CheckResult(f"adjacent legs, coxa margin: {name}", True,
                               f"no contact out to coxa {far:g} deg" if c is None else
                               f"contact would start at coxa {c:g} deg ({c - hi:g} past the range)", False))
    for name in STANCES:
        rep = leg_body_report(name)
        out.append(CheckResult(f"legs vs body: {name}", all(not r.collisions for r in rep.values()),
                               "; ".join(f"{c} {_sweep_text(r)}" for c, r in rep.items()), True))
    rom = body_rom_report()
    full = all(not why for _, why in rom.values())
    out.append(CheckResult("femur and knee ranges vs body", full,
                           "; ".join(f"{k} {v:g}" + (f" ({why})" if why else "") for k, (v, why) in rom.items()),
                           False))
    r = r27_body_report()
    floor = "" if not r.collisions else (f"; the body clears from knee {(k := r27_knee_floor()):g}: measured, set "
                                         f"KNEE_MIN_AT_FEMUR_MIN = {k:g}")
    out.append(CheckResult("R27 boundary pose vs body", not r.collisions,
                           f"femur {P.FEMUR_RANGE_DEG[0]:g}, knee {P.KNEE_MIN_AT_FEMUR_MIN:g}, every leg and coxa "
                           f"angle: {_sweep_text(r)}{floor}", False))
    return out


def arm_checks() -> list[CheckResult]:
    """Spec D2 and the 2026-12-10 arm turntable spec 5.9. Hard: the shoulder sweep (cad.arm.shoulder_sweep: the
    shoulder link over +-ARM_PAN_RANGE_DEG every degree, ARM_SWEEP_CLEAR from the pan turntable unit's fixed parts, the
    pan servo's bus lead up the unit's channel, the body's solids and every coxa link), its closest pair and pose, and
    the lead's closest. Reported: the pan range, ARM_PAN_RANGE_DEG, a design value kept from the stock base, passing
    when the sweep clears at it, with how far the sweep would clear (cad.arm.pan_range_that_clears, at most the
    official range); and the pan servo's plugs (BUS_PLUG, an unmeasured estimate, under the servo where the unit hangs
    it) with the lead's bend off them against the shoulder (cad.arm.plug_sweep). All need the official STEPs, not the
    camera's STLs: without them the sweep row fails, naming them (arm.official_steps_missing)."""
    missing = arm.official_steps_missing()
    if missing:
        return [CheckResult(ARM_SWEEP_ROW, False, missing, True), CheckResult(ARM_RANGE_ROW, False, missing, False),
                CheckResult(ARM_PLUG_ROW, False, missing, False)]
    sw, lead = arm.shoulder_sweep(), arm.lead_gap()
    r, c = sw.report, sw.report.closest
    text = (f"{c.mm:.3f} mm ({c.a} to {c.b} at {c.pose}; ARM_SWEEP_CLEAR {P.ARM_SWEEP_CLEAR:g}) over "
            f"+-{P.ARM_PAN_RANGE_DEG:g} deg every {arm.PAN_STEP_DEG:g}, the pan output {P.ARM_BASE_PAN_Z:g} over the "
            "pad; the pan lead up the unit's channel: " +
            (f"{lead.mm:.3f} mm ({lead.b} at {lead.pose})" if lead.a else f"over CLEARANCE_CAP {P.CLEARANCE_CAP:g} mm") +
            ("" if not r.collisions else f"; {len(r.collisions)} collisions: " + ", ".join(
                f"{k.a} into {k.b} {k.volume:g} mm^3 at {k.pose}" for k in r.collisions[:4])))
    clears = arm.sweep_clears(r)
    out = [CheckResult(ARM_SWEEP_ROW, clears, text, True)]
    official = arm.official_pan_range_deg()
    out.append(CheckResult(ARM_RANGE_ROW, clears,
                           f"+-{P.ARM_PAN_RANGE_DEG:g} deg, a design value kept from the stock base; the sweep would "
                           f"clear +-{arm.pan_range_that_clears()} of the official +-{official:.0f} "
                           "(cad.arm.pan_range_that_clears)", False))
    out.append(arm_plug_row())
    return out


def arm_plug_row() -> CheckResult:
    """Reported (BUS_PLUG is an estimate): the shoulder against the pan servo's plugs, under the servo where the unit
    hangs it, and the lead's bend off them, cad.arm.plug_sweep. The STEPs must be there."""
    ps = arm.plug_sweep()
    n = len(ps.degs)
    est = "BUS_PLUG ({:g} x {:g} x {:g} mm) is an unmeasured estimate (a Feetech lead to measure)".format(*P.BUS_PLUG)
    if ps.worst is None:
        text = f"{est}; on the pan servo where the unit hangs it the shoulder touches neither plug"
    else:
        touch = ", ".join(f"plug {i} at {k} of {n} pan angles" for i, k in enumerate(ps.touching))
        text = (f"{est}; on the pan servo where the unit hangs it the shoulder touches {touch}: worst "
                f"{ps.worst.volume:g} mm^3, {ps.depth:.2f} mm deep (the overlap's thinnest side), {ps.worst.a} into "
                f"{ps.worst.b} at {ps.worst.pose}")
    b = ps.bend
    text += ("; the lead's bend off its plug (BUS_LEAD_BEND_R, before its route up the unit's channel): " +
             (f"{b.mm:.3f} mm ({b.a} to {b.b} at {b.pose}; ARM_SWEEP_CLEAR {P.ARM_SWEEP_CLEAR:g})" if b.a else
              f"clears ARM_SWEEP_CLEAR {P.ARM_SWEEP_CLEAR:g}"))
    return CheckResult(ARM_PLUG_ROW, ps.worst is None and b.mm >= P.ARM_SWEEP_CLEAR - arm.MM_TOL, text, False)


# --- the pan turntable unit (the 2026-12-10 arm turntable spec 5.3, 5.5, 5.10; cad.turntable, cad.pan_coupling) ---

def _tipping_text(l: turntable.Loads) -> str:
    return f"at {P.SHOCK_FACTOR:g}x the worst pick's tipping, {l.moment_nm:.2f} N*m (cad.arm.pan_tipping_moment)"


def _bolt_text(l: turntable.Loads, tension: float, bolts: Sequence[tuple[float, float]], where: str) -> str:
    cx, cy = (sum(c) / len(bolts) for c in zip(*bolts))
    return (f"{tension:.0f} N in the worst of the {len(bolts)} {where}, measured from their centroid ({cx:.2f}, "
            f"{cy:.2f}), against M3_CLAMP_N {P.M3_CLAMP_N:g} (an estimate), tipping every 1 deg round "
            f"(cad.turntable.bolt_tension), {_tipping_text(l)}")


def load_rows(l: turntable.Loads) -> list[CheckResult]:
    """Spec 5.10's loads (cad.turntable.loads): the bearings' radial load against the 6808's static rating, reported
    (BEARING_6808_C0_N stands in for the AXK listing's: unverified); hard, the seats' and the upper ledge's bearing
    stress against ARM_LAYER_MPA (R8: the weight bears on the flat upper ledge), and the hub's and the flange's
    worst bolts against M3_CLAMP_N."""
    spacing = P.BEARING_6808[2] + P.TT_BEARING_GAP
    hub = ", ".join(f"{a:g}" for a in P.TT_HUB_BOLT_DEG)
    return [
        CheckResult(TT_BEARING_ROW, l.radial_n <= P.BEARING_6808_C0_N,
                    f"{l.radial_n:.0f} N on each 6808 (the moment over their centres {spacing:g} mm apart) against "
                    f"its static rating {P.BEARING_6808_C0_N:g} N (BEARING_6808_C0_N: SKF 61808's, standing in for "
                    f"the AXK listing; unverified), {P.BEARING_6808_C0_N / l.radial_n:.0f}x; axially "
                    f"{l.axial_n:.1f} N ({P.SHOCK_FACTOR:g}x the turning weight); {_tipping_text(l)}", False),
        CheckResult(TT_SEAT_ROW, max(l.seat_mpa, l.ledge_mpa) <= P.ARM_LAYER_MPA,
                    f"each seat {l.seat_mpa:.2f} MPa ({l.radial_n:.0f} N over {P.BEARING_6808[1]:g} x "
                    f"{P.BEARING_6808[2]:g}); the upper ledge, flat under the upper race where the weight bears (R8), "
                    f"{l.ledge_mpa:.3f} MPa ({l.axial_n:.1f} N over {turntable.upper_ledge_area():.0f} mm^2, "
                    f"TT_LEDGE_D {P.TT_LEDGE_D:g} to the race's OD); against ARM_LAYER_MPA "
                    f"{P.ARM_LAYER_MPA:g}, {_tipping_text(l)}", True),
        CheckResult(TT_HUB_BOLT_ROW, l.hub_bolt_n <= P.M3_CLAMP_N,
                    _bolt_text(l, l.hub_bolt_n, turntable.hub_bolts(),
                               f"hub bolts, arm frame r {P.TT_BORE_BOLT_R:g} at {hub} deg"), True),
        CheckResult(TT_FLANGE_BOLT_ROW, l.flange_bolt_n <= P.M3_CLAMP_N,
                    _bolt_text(l, l.flange_bolt_n, turntable.flange_bolts(), "flange bolts, torso TT_FLANGE_BOLTS"),
                    True)]


def tt_bracket_row(l: turntable.Loads) -> CheckResult:
    """TT_BRACKET_ROW (spec 5.6, 5.10, hard): the new bracket's section where its top arm meets the flange
    (cad.turntable.bracket_section), M c / I about the worse of the arm frame's x and y plus the axial load over its
    skin, against its print pose's limit. Without the official STEPs it fails naming them."""
    missing = arm.official_steps_missing()
    if missing:
        return CheckResult(TT_BRACKET_ROW, False, missing, True)
    s, nmm = turntable.bracket_section(), l.moment_nm * arm.MM
    limit = "ARM_LAYER_MPA" if s.limit_mpa == P.ARM_LAYER_MPA else "ASA_STRENGTH_ALONG_MPA"
    return CheckResult(TT_BRACKET_ROW, l.bracket_mpa <= l.bracket_limit_mpa,
                       f"{l.bracket_mpa:.2f} MPa against {limit} {l.bracket_limit_mpa:g} (the section's normal "
                       f"{s.layer_angle_deg:.0f} deg off the print's z, so "
                       f"{'across' if s.limit_mpa == P.ARM_LAYER_MPA else 'along'} the layers) at arm z {s.z:g}, "
                       f"its skin alone: M c / I {nmm * s.cx / s.ix:.2f} about x (I {s.ix:.0f} mm^4, c {s.cx:.1f} mm) "
                       f"and {nmm * s.cy / s.iy:.2f} about y (I {s.iy:.0f}, c {s.cy:.1f}), the worse plus "
                       f"{l.axial_n:.1f} N over {s.area:.0f} mm^2; {_tipping_text(l)}", True)


def coupling_rows() -> list[CheckResult]:
    """Spec 5.5 (R9), from cad.pan_coupling.design() at TT_DISCS: hard, its twist at the sustained torque, the spacer's
    counted, and its sideways push at its offset; reported, its axial push over its float; hard, the discs at the pan
    servo's whole stall within PETG_YIELD_MPA, and the offset's cyclic bend within PETG_YIELD_MPA / FATIGUE_FACTOR
    (Review Focus 1): a printed part that could fail, as the gripper's teeth."""
    r, d = pan_coupling.design(), pan_coupling.Discs(*P.TT_DISCS)
    discs, spacer = pan_coupling.twist_split(d)
    fatigue = P.PETG_YIELD_MPA / P.FATIGUE_FACTOR
    sizes = f"TT_DISCS R {d.R:g}, b {d.b:g}, t {d.t:g}, L {d.L:g} mm"
    return [
        CheckResult(TT_TWIST_ROW, r.twist_deg <= P.TT_COUPLING_TWIST_DEG,
                    f"{r.twist_deg:.3f} deg (TT_COUPLING_TWIST_DEG {P.TT_COUPLING_TWIST_DEG:g}) at the sustained "
                    f"{pan_coupling.sustained_nm():.4f} N*m: the discs {discs:.3f}, the spacer {spacer:.3f} (R9; the "
                    f"bolted joints, the hub's web and the horn adapter taken as rigid; calculated, unverified); "
                    f"{sizes}", True),
        CheckResult(TT_SIDE_ROW, r.side_n <= P.TT_COUPLING_SIDE_N,
                    f"{r.side_n:.2f} N (TT_COUPLING_SIDE_N {P.TT_COUPLING_SIDE_N:g}) on the servo's output at "
                    f"TT_COUPLING_OFFSET {P.TT_COUPLING_OFFSET:g} mm off the bearings' axis; {sizes}", True),
        CheckResult(TT_FLOAT_ROW, r.float_n <= P.TT_COUPLING_FLOAT_N,
                    f"{r.float_n:.2f} N (TT_COUPLING_FLOAT_N {P.TT_COUPLING_FLOAT_N:g}, the user's call) over "
                    f"TT_COUPLING_FLOAT +-{P.TT_COUPLING_FLOAT:g} mm; {sizes}", False),
        CheckResult(TT_STALL_ROW, r.stall_mpa <= P.PETG_YIELD_MPA and r.fatigue_mpa <= fatigue,
                    f"{r.stall_mpa:.1f} MPa in the tension links at the stall {pan_coupling.stall_nm():.2f} N*m "
                    f"(PETG_YIELD_MPA {P.PETG_YIELD_MPA:g}), of it the offset's cyclic bend {r.fatigue_mpa:.2f} MPa "
                    f"(PETG_YIELD_MPA / FATIGUE_FACTOR {fatigue:.2f}); {sizes}", True)]


def tt_carrier_row() -> CheckResult:
    """TT_CARRIER_ROW (spec 5.3, R5; the final review's F2, hard): the pan servo in its carrier
    (cad.parts.arm_pan_carrier.fit_problems), as every other servo holder's fit row: its crush ribs crush it as
    designed, the carrier less its ribs and its far case screws' pads stands SERVO_CLEAR off it, and the pads bear on
    its top's shoulders. The ribs and pads are set against the STS3215 STEP's measured housing, so without it (the
    datasheet box stands in) the row fails naming the file, as knee_rib_row does."""
    from cad.parts import arm_pan_carrier, crush_rib
    if not vendor_parts.load("sts3215").from_step:
        return CheckResult(TT_CARRIER_ROW, False, f"cad/vendor/{P.VENDOR['sts3215'].file} is missing "
                           "(cad/vendor/MANIFEST.md): the ribs are set against its measured housing", True)
    n, h = len(arm_pan_carrier.ribs()), arm_pan_carrier.fit_problems()
    return CheckResult(TT_CARRIER_ROW, not h,
                       f"{n} ribs, FIT_CRUSH {P.FIT_CRUSH:g} mm, within {crush_rib.CRUSH_TOL:.0%} of their designed "
                       f"crush; the rest {arm_pan_carrier.servo_gap():.3f} mm off the servo at the closest (SERVO_CLEAR "
                       f"{P.SERVO_CLEAR:g}) but the far case screws' pads, which bear on its shoulders (R5): "
                       f"{_listed(h)}", True)


def tt_nose_row() -> CheckResult:
    """TT_NOSE_ROW (spec 5.3, Review Focus 2, R22, hard): cad.turntable.nose_gaps, the servo's housing to SERVO_CLEAR
    from body_top's window walls and everything else to TT_NOSE_CLEAR from every body solid, and nothing under
    BODY_FLOOR (cad.turntable.nose_problems)."""
    gaps = turntable.nose_gaps()
    walls = min((g for g in gaps if g.limit_name == "SERVO_CLEAR"), key=lambda g: g.mm)
    near = min((g for g in gaps if g.limit_name == "TT_NOSE_CLEAR"), key=lambda g: g.mm)
    under = min((g for g in gaps if g.piece == "the servo's housing under the plate"), key=lambda g: g.mm)
    z, low = turntable.nose_lowest()
    bad = turntable.nose_problems(gaps)
    return CheckResult(TT_NOSE_ROW, not bad,
                       "; ".join(bad + [
                           f"the servo's housing {walls.mm:.3f} mm from {walls.body}'s window walls (SERVO_CLEAR "
                           f"{P.SERVO_CLEAR:g}: its fit through the window)",
                           f"the rest TT_NOSE_CLEAR {P.TT_NOSE_CLEAR:g} or more (to cad.turntable.NOSE_TOL "
                           f"{turntable.NOSE_TOL:g}) from every body solid: the closest {near.piece} to {near.body}, "
                           f"{near.mm:.3f} mm; the housing from TT_NOSE_CLEAR under the window walls' foot (z "
                           f"{turntable.window_foot_z():g}) down {under.mm:.3f} mm from {under.body}, its closest",
                           f"the lowest point z {z:.2f} ({low}; BODY_FLOOR {P.BODY_FLOOR:g})"]), True)


def tt_run_row() -> CheckResult:
    """TT_RUN_ROW (Review Focus 5, hard): every part that turns inside the unit, swept a full turn, clears every fixed
    one by TT_RUN_CLEAR but at the designed contacts (cad.turntable.running_gaps)."""
    gaps = turntable.running_gaps()
    bad = turntable.running_gap_problems(gaps)
    (t, f), mm = min(gaps.items(), key=lambda kv: kv[1])
    turning = len({t for t, _ in gaps})
    fixed = len({f for _, f in gaps})
    closest = (f"the closest {t} to {f}, {mm:.3f} mm" if math.isfinite(mm) else
               "every pair's boxes over TT_RUN_CLEAR apart")
    return CheckResult(TT_RUN_ROW, not bad,
                       "; ".join(bad + [f"{turning} turning parts swept a full turn against {fixed} fixed ones, each "
                                        f"inner ring on its own outer ring left out (TT_RUN_CLEAR "
                                        f"{P.TT_RUN_CLEAR:g}): {closest}"]), True)


def tt_reach_row() -> CheckResult:
    """TT_REACH_ROW (spec 5.3, Review Focus 4, hard): each flange bolt's key's way clear of the whole arm at some pan
    angle in range, the other joints at zero (R23: cad.turntable.REACH_REST_DEG; the stow folds the arm over the pad,
    so before a swap the arm is set to zero), with the pan angle nearest straight ahead that reaches each
    (cad.turntable.bolt_reach). It poses every link, the wrist camera's too, so it needs the official STEPs and the
    camera's STLs both: without either it fails naming arm.steps_missing(), not only arm.official_steps_missing()."""
    missing = arm.steps_missing()
    if missing:
        return CheckResult(TT_REACH_ROW, False, missing, True)
    reach = turntable.bolt_reach()
    bad = turntable.bolt_reach_problems(reach)
    z0, z1 = P.BODY_TOP_Z + P.TT_HOUSING_FLANGE_T, P.BODY_TOP_Z + P.ARM_KEEPOUT[2]
    found = ", ".join(f"({r.bolt[0]:g}, {r.bolt[1]:g}) at pan {r.pan_deg:+g}" for r in reach if r.pan_deg is not None)
    return CheckResult(TT_REACH_ROW, not bad,
                       "; ".join(bad + ([f"reached: {found}"] if found else [])
                                 + [f"a {turntable.KEY_D:g} mm key's way from each head (z {z0:g}) up to "
                                    f"ARM_KEEPOUT's top (z {z1:g}), clear of every arm solid, its other joints at "
                                    f"zero (R23, the arm set there before a swap), the pan every "
                                    f"{arm.PAN_STEP_DEG:g} deg over +-{P.ARM_PAN_RANGE_DEG:g}, nearest straight "
                                    f"ahead first"]), True)


def turntable_checks() -> list[CheckResult]:
    """The pan turntable unit's rows (the 2026-12-10 arm turntable spec 5.3, 5.5, 5.10), each with its numbers and its
    limit: the loads at SHOCK_FACTOR times the worst pick (load_rows; the bracket's section, tt_bracket_row), the
    coupling (coupling_rows), the pan servo in its carrier (tt_carrier_row), the servo's nose under the pad
    (tt_nose_row), the parts that turn inside it (tt_run_row) and the flange bolts' reach with the arm on
    (tt_reach_row). Hard where a printed part or a screw could fail, or a part could hit; the bearings' rating and the
    coupling's float are reported. The bracket's row needs the official STEPs, the carrier's the STS3215's and the
    reach's the whole arm's files: without them each fails, naming them."""
    l = turntable.loads()
    return [*load_rows(l), tt_bracket_row(l), *coupling_rows(), tt_carrier_row(), tt_nose_row(), tt_run_row(),
            tt_reach_row()]


def _look_row(view: arm.LookAhead, pose: str) -> CheckResult:
    """ARM_STOW_LOOK_ROW (spec C4, hard) from the look-ahead at the pose named `pose`: the axis's yaw and whether it
    points down, the ground points out of the RGB view and blocked, and the item that hides the most."""
    x0, x1 = P.CAMERA_LOOK_X
    text = (f"RGB axis yaw {view.yaw_deg:.1f} deg (CAMERA_LOOK_YAW_MAX_DEG {P.CAMERA_LOOK_YAW_MAX_DEG:g}), "
            f"{'pointing down' if view.down else 'not pointing down'}; of the {view.points} ground points ({x0:g} to "
            f"{x1:g} mm past the front feet, |y| <= {P.CAMERA_LOOK_HALF_Y:g}, every {P.CAMERA_LOOK_GRID:g}): "
            f"{view.out_of_view} out of the RGB view, {view.blocked} of the rest blocked (the legs over the walk gait "
            f"at every coxa angle){f', the most by {view.worst}' if view.worst else ''}; at {pose}")
    return CheckResult(ARM_STOW_LOOK_ROW, view.ok, text, True)


def _stow_pose(q: Sequence[float]) -> str:
    return f"ARM_STOW_DEG ({', '.join(f'{v:g}' for v in q)})"


def arm_stow_forward_row() -> CheckResult:
    """ARM_STOW_FORWARD_ROW (rule 2 of the 2026-12-04 fold design, hard) at ARM_STOW_DEG: the gripper's approach axis
    (cad.arm.approach_axis) points down and, in plan view, within ARM_STOW_APPROACH_YAW_DEG of +x (cad.arm.forward_ok).
    Its value gives the approach's yaw and pitch, the camera's pitch (cad.arm.look_pitch_deg) against the ranking's aim
    ARM_STOW_LOOK_DEG, and the gripper's opening (ruling SR10): open when ARM_STOW_DEG's gripper is
    cad.arm.open_gripper_deg(), else closed, no open pose passing. Kinematics alone: it needs no STEPs."""
    q = P.ARM_STOW_DEG
    axis = arm.approach_axis(q)
    yaw, pitch = math.degrees(math.atan2(axis[1], axis[0])), math.degrees(math.asin(float(np.clip(-axis[2], -1, 1))))
    opening = ("gripper open" if abs(q[-1] - arm.open_gripper_deg()) < 1e-9 else
               "gripper closed (no open pose passes)")
    text = (f"approach axis yaw {yaw:.1f} deg (ARM_STOW_APPROACH_YAW_DEG {P.ARM_STOW_APPROACH_YAW_DEG:g}), pitch "
            f"{pitch:.2f} deg down; the camera {arm.look_pitch_deg(q):.1f} deg down (ARM_STOW_LOOK_DEG "
            f"{P.ARM_STOW_LOOK_DEG:g}, the ranking's aim); {opening}; at {_stow_pose(q)}")
    return CheckResult(ARM_STOW_FORWARD_ROW, arm.forward_ok(axis), text, True)


def arm_stow_weight_row() -> CheckResult:
    """ARM_STOW_WEIGHT_ROW (reported; the fold design's "The gripper's weight", rulings SR5, F2) from
    cad.arm.stow_weight_gap at ARM_STOW_DEG: the grams off the gripper's tool point for the best pose with the camera at
    ARM_STOW_LOOK_DEG, and that pose; with no grams, that no screen pose has the camera that near (its least pitch, the
    stow's wrist roll and CAMERA_TILT_DEG) or that none passes by weight alone; then the stow's own camera pitch. It
    passes when the stow's camera is there itself (0 g). Where the screen holds no pose at ARM_STOW_DEG's gripper
    (cad.arm.stow_weight_gap raises ValueError: TWIN_GRIPPER_RANGE_DEG re-measured before ARM_STOW_DEG is searched
    again), it is not OK and carries that message, so the hard stow rows still show (final review I1)."""
    q = P.ARM_STOW_DEG
    try:
        gap = arm.stow_weight_gap()
    except ValueError as e:      # the screen holds no pose at the stow's gripper: reported, the hard rows still show
        return CheckResult(ARM_STOW_WEIGHT_ROW, False, f"{e}; the stow's camera {arm.look_pitch_deg(q):.1f} deg "
                           f"down at {_stow_pose(q)}", False)
    look = f"{P.ARM_STOW_LOOK_DEG:g} deg"
    if gap.grams is not None:
        head = (f"{gap.grams:.1f} g off the gripper's tool point for the {look} camera pose {arm._q_text(gap.pose)} to "
                f"pass rule 5")
    elif gap.least_pitch > P.ARM_STOW_LOOK_DEG + arm.STOW_FLEX_STEP_DEG / 2:
        roll = q[arm.shared.ARM_JOINTS.index("wrist_roll")]
        head = (f"no {look} pose: the camera is >= {gap.least_pitch:.1f} deg down at roll {roll:g} (CAMERA_TILT_DEG "
                f"{P.CAMERA_TILT_DEG:g})")
    else:
        head = f"no {look} pose passes by weight alone (up to {arm.WEIGHT_GAP_MAX_G:g} g)"
    return CheckResult(ARM_STOW_WEIGHT_ROW, gap.grams == 0.0,
                       f"{head}; the stow's camera {arm.look_pitch_deg(q):.1f} deg down at {_stow_pose(q)}", False)


def _stow_box_text(q: Sequence[float]) -> str:
    """ARM_STOW_BOX_ROW's extents at q (cad.arm.stow_extents), each against its bound (rule 4, F1)."""
    e, front = arm.stow_extents(q), arm.stow_front_x()
    wide = e["jaw_wide_min_z"]
    jaws = (f"the jaws' |y| {e['jaw_max_abs_y'][0]:.2f} ({e['jaw_max_abs_y'][1]}; ARM_STOW_JAW_HALF_Y "
            f"{P.ARM_STOW_JAW_HALF_Y:g}), " +
            (f"none past |y| {P.ARM_STOW_HALF_Y:g}" if wide is None else
             f"the lowest past |y| {P.ARM_STOW_HALF_Y:g} at z {wide[0]:.2f} ({wide[1]}; the legs' top "
             f"{body.leg_max_z():.2f} + ARM_STOW_CLEAR {P.ARM_STOW_CLEAR:g})"))
    return (f"lowest z {e['min_z'][0]:.2f} ({e['min_z'][1]}; the top plate {P.BODY_TOP_Z:g}), foremost x "
            f"{e['max_x'][0]:.2f} ({e['max_x'][1]}; the front feet {front:.2f}), gripper "
            f"{arm.stow_reach_mm(q):.2f} mm past the front feet ({e['gripper_max_x'][1]}; ARM_STOW_FRONT_REACH "
            f"{P.ARM_STOW_FRONT_REACH:g}), widest |y| but the jaws {e['max_abs_y'][0]:.2f} ({e['max_abs_y'][1]}; "
            f"ARM_STOW_HALF_Y {P.ARM_STOW_HALF_Y:g}), {jaws}")


def arm_stow_checks() -> list[CheckResult]:
    """Spec D5, as the 2026-12-04 fold design's rules amend it, at ARM_STOW_DEG (measured: cad.arm.stow_search). Hard:
    the stowed arm clears the robot (cad.arm.stow_report: the body's solids and keep-outs, the arm base but for the
    shoulder, the legs over the walk gait at every coxa angle, itself) and its forearm the upper arm but on the pad
    (cad.arm_rest.fold_clearance, SR9) by ARM_STOW_CLEAR; its solids keep the box (cad.arm.stow_box_problems: above
    the top plate, behind the front feet but the gripper's reach, within ARM_STOW_HALF_Y of the centre line but the
    jaws' band); it points forward (arm_stow_forward_row); it holds itself on ARM_STOW_TORQUE_FRAC of each joint's own
    servo's sustained torque with the rest's force (cad.arm_rest.rest_hold, rule 5); and its wrist camera looks
    ahead (spec C4 of the 2026-12-03 wrist-camera design: cad.arm.look_ahead, the legs over the walk gait at every coxa
    angle). Reported: the grams off the gripper for a 15 deg camera (arm_stow_weight_row). The rows that need the STEPs
    fail without them, naming them (the weight row too)."""
    q = P.ARM_STOW_DEG
    from cad import arm_rest
    hold, caps = arm_rest.rest_hold(q), arm.stow_torque_limits()
    pose = _stow_pose(q)
    held = ", ".join(f"{j} {abs(t):.3f}/{c:.3f}" for j, t, c in zip(arm.shared.ARM_JOINTS, hold.at_seat, caps))
    force = ("off the seat: the forearm isn't on the pad" if hold.f_range is None and not hold.seated else
             "no force of the pad holds every joint" if hold.f_range is None else
             f"the pad's force {hold.f_range[0]:.2f} to {hold.f_range[1]:.2f} N, {hold.f_seat:.2f} N at the seat")
    torque = CheckResult(ARM_STOW_TORQUE_ROW, hold.ok,
                         f"each joint's |torque| over its cap (ARM_STOW_TORQUE_FRAC {P.ARM_STOW_TORQUE_FRAC:g} of its "
                         f"servo's sustained, N*m) with the rest's force {hold.f_seat:.2f} N: {held}; the elbow pushes "
                         f"into the rest {hold.push_nm:.3f} N*m (at least {P.ARM_STOW_SEAT_MIN_NM:g}); {force}; "
                         f"worst {hold.worst}; at {pose}", True)
    missing = arm.steps_missing()
    if missing:
        return [CheckResult(ARM_STOW_CLEAR_ROW, False, missing, True),
                CheckResult(ARM_STOW_BOX_ROW, False, missing, True), arm_stow_forward_row(), torque,
                CheckResult(ARM_STOW_LOOK_ROW, False, missing, True),
                CheckResult(ARM_STOW_WEIGHT_ROW, False, missing, False)]
    r, fold, problems = arm.stow_report(q), arm_rest.fold_clearance(q), arm.stow_box_problems(q)
    folded = f"{fold.mm:.2f} mm, {fold.a} to {fold.b}" if fold.a else f"over {fold.mm:g} mm"
    return [CheckResult(ARM_STOW_CLEAR_ROW, arm.sweep_clears(r, P.ARM_STOW_CLEAR) and fold.mm >= P.ARM_STOW_CLEAR,
                        f"{_sweep_text(r)}; the fold (the forearm to the upper arm but the pad and the joint pairs, "
                        f"SR9): {folded} (ARM_STOW_CLEAR {P.ARM_STOW_CLEAR:g}) at {pose}", True),
            CheckResult(ARM_STOW_BOX_ROW, not problems, "; ".join([*problems, _stow_box_text(q)]), True),
            arm_stow_forward_row(),
            torque,
            _look_row(arm.look_ahead(q), pose),
            arm_stow_weight_row()]


def _carry_pose() -> str:
    return f"ARM_CARRY_DEG ({', '.join(f'{v:g}' for v in P.ARM_CARRY_DEG)})"


def _carry_torque_row(q: Sequence[float]) -> CheckResult:
    """ARM_CARRY_TORQUE_ROW (rule 4, hard): each required item's holding torque (cad.carry.carry_hold, 150 g at its
    centre, off the seat so no rest force) against the carry caps; the text gives each joint's |torque| over its cap for
    the item that loads a joint most, and every item's worst. Needs no STEPs."""
    from cad import carry
    items = carry.required_items()
    holds = {it.name: carry.carry_hold(q, it) for it in items}
    caps = arm.shared.carry_torque_limits()
    ratio = {n: max(abs(t) / c for t, c in zip(h.at_seat, caps)) for n, h in holds.items()}
    top = max(ratio, key=ratio.get)
    held = ", ".join(f"{j} {abs(t):.3f}/{c:.3f}" for j, t, c in zip(arm.shared.ARM_JOINTS, holds[top].at_seat, caps))
    each = ", ".join(f"the {n} {holds[n].worst} {ratio[n]:.1%}" for n in ratio)
    return CheckResult(ARM_CARRY_TORQUE_ROW, all(h.ok for h in holds.values()),
                       f"each joint's |torque| over its carry cap (N*m) for the {top}, the worst item, with "
                       f"{P.ARM_ITEM_MASS_G:g} g at its centre and no rest force (off the seat): {held}; the worst "
                       f"joint of each item over its cap: {each}; at {_carry_pose()}", True)


def _footprint_text(fp: tuple[float, float, float, float]) -> str:
    if math.isnan(fp[0]):
        return "nothing in the RGB view"
    return f"across {fp[0]:.1f} to {fp[1]:.1f} deg, up/down {fp[2]:.1f} to {fp[3]:.1f} deg"


def _carry_standing_row(q: Sequence[float]) -> CheckResult:
    """ARM_CARRY_STANDING_ROW (reported): each standing item's verdict per carry rule at ARM_CARRY_DEG
    (cad.carry.carry_rules), with the numbers (cad.carry._carry_readings) of the rules it fails; OK only when every
    standing item passes every rule. Needs the STEPs."""
    from cad import carry
    parts, ok = [], True
    for it in (i for i in carry.ITEMS if i.standing):
        verdicts = [(name, check(q)) for name, check in carry.carry_rules(it)]
        ok &= all(v for _, v in verdicts)
        reading = carry._carry_readings(tuple(q), it) if not all(v for _, v in verdicts) else {}
        parts.append(f"the {it.name}: " + ", ".join(
            f"{name} {'passes' if v else f'FAILS ({reading[name]})'}" for name, v in verdicts))
    return CheckResult(ARM_CARRY_STANDING_ROW, ok, "; ".join(parts) + f"; at {_carry_pose()}", False)


def arm_carry_checks() -> list[CheckResult]:
    """The carry pose's rows (cad.carry; the spec 2026-12-11-arm-carry-pose-design.md's "The rules" and "What the build
    reports") at ARM_CARRY_DEG, for every required item (box, can, bottle) with the jaws at its contact angle. Hard:
    the arm and the item clear the robot and the arm itself by ARM_STOW_CLEAR, the forearm the upper arm and the rest's
    pad too (ARM_CARRY_CLEAR_ROW, rule 1); the camera looks ahead with only the item and the jaws hiding any of it
    (ARM_CARRY_LOOK_ROW, rule 2; the text gives the camera's pitch and each item's hidden share); the arm and the item
    keep the box (ARM_CARRY_BOX_ROW, rule 3; the reach past the front feet); the holding torque within the carry caps
    (_carry_torque_row, rule 4); the grip (ARM_CARRY_GRIP_ROW, rule 5); the CoM margin (ARM_CARRY_COM_ROW, rule 6).
    Reported: what each item, the standing ones too, hides of the camera's view and where it sits in the image
    (ARM_CARRY_VIEW_ROW; cad.carry.carry_footprint), and each standing item's verdict per rule
    (ARM_CARRY_STANDING_ROW). The rows that need the STEPs fail without them, naming them; the torque, grip and CoM
    rows need none."""
    from cad import carry
    q, items = P.ARM_CARRY_DEG, carry.required_items()
    pose = _carry_pose()
    margins = {it.name: carry.carry_com_margin(q, it) for it in items}
    com = CheckResult(ARM_CARRY_COM_ROW, all(m >= P.ARM_PICK_MARGIN for m in margins.values()),
                      "inside the six feet's polygon: " + ", ".join(f"the {n} {m:.1f} mm" for n, m in margins.items())
                      + f" (ARM_PICK_MARGIN {P.ARM_PICK_MARGIN:g}), {P.ARM_ITEM_MASS_G:g} g at the item's centre; "
                      f"at {pose}", True)
    squeezes, need, cap = carry.grip_reading()
    grip = CheckResult(ARM_CARRY_GRIP_ROW, squeezes,
                       f"the squeeze needs {need:.3f} N*m (ARM_ITEM_MASS_G {P.ARM_ITEM_MASS_G:g} g at "
                       f"ARM_CARRY_GRIP_G {P.ARM_CARRY_GRIP_G:g}, friction ARM_CARRY_GRIP_MU {P.ARM_CARRY_GRIP_MU:g}, "
                       f"lever ARM_CARRY_GRIP_LEVER_MM {P.ARM_CARRY_GRIP_LEVER_MM:g} mm); the gripper's carry cap "
                       f"gives {cap:.3f} N*m", True)
    torque = _carry_torque_row(q)
    missing = arm.steps_missing()
    if missing:
        return [CheckResult(ARM_CARRY_CLEAR_ROW, False, missing, True),
                CheckResult(ARM_CARRY_LOOK_ROW, False, missing, True),
                CheckResult(ARM_CARRY_BOX_ROW, False, missing, True), torque, grip, com,
                CheckResult(ARM_CARRY_VIEW_ROW, False, missing, False),
                CheckResult(ARM_CARRY_STANDING_ROW, False, missing, False)]
    clear, bad = [], False
    for it in items:
        r, fold = carry.carry_report(q, it, P.ARM_STOW_CLEAR), carry.carry_fold_clearance(carry.item_q(q, it))
        bad |= not (arm.sweep_clears(r, P.ARM_STOW_CLEAR) and fold.mm >= P.ARM_STOW_CLEAR)
        folded = f"{fold.mm:.2f} mm, {fold.a} to {fold.b}" if fold.a else f"over {fold.mm:g} mm"
        clear.append(f"the {it.name}: {_sweep_text(r)}; the fold (the forearm to the upper arm, the rest's pad too off "
                     f"the seat): {folded}")
    clear_row = CheckResult(ARM_CARRY_CLEAR_ROW, not bad,
                            " | ".join(clear) + f" (ARM_STOW_CLEAR {P.ARM_STOW_CLEAR:g}) at {pose}", True)
    looks = {it.name: carry.carry_look(q, it) for it in items}
    pitch = arm.look_pitch_deg(carry.item_q(q, items[0]))
    look_row = CheckResult(
        ARM_CARRY_LOOK_ROW, all(v.ok for v in looks.values()),
        f"the camera {pitch:.1f} deg down; hidden share of the {next(iter(looks.values())).points} ground points "
        f"(by the item and the jaws): " + ", ".join(
            f"the {n} {v.hidden:.1%} ({v.out_of_view} out of the RGB view, {v.robot_blocked} blocked by the robot"
            + (f", the most by {v.worst}" if v.worst else "") + ")" for n, v in looks.items()) + f"; at {pose}", True)
    front, reach, boxes, box_ok = arm.stow_front_x(), [], [], True
    for it in items:
        problems = carry.carry_box_problems(q, it)
        box_ok &= not problems
        past = carry.item_solid(it, q).bounding_box().max.X - front
        reach.append(f"the {it.name} {past:.2f}")
        boxes += problems
    held = carry.item_q(q, items[0])
    box_row = CheckResult(
        ARM_CARRY_BOX_ROW, box_ok,
        "; ".join(boxes + [f"gripper {arm.stow_reach_mm(held):.2f} mm past the front feet, items "
                           f"{', '.join(reach)} mm (ARM_STOW_FRONT_REACH {P.ARM_STOW_FRONT_REACH:g}); "
                           f"{_stow_box_text(held)}; at {pose}"]), True)
    view = "; ".join(
        f"the {it.name} hides {carry.carry_look(q, it).hidden:.1%}, in the image "
        f"{_footprint_text(carry.carry_footprint(q, it))}"
        for it in carry.ITEMS)
    view_row = CheckResult(ARM_CARRY_VIEW_ROW, all(v.ok for v in looks.values()),
                           f"{view} (every point of the item and the jaws in the RGB view, their triangles clipped to "
                           f"it, as angles from the optical axis); at {pose}", False)
    return [clear_row, look_row, box_row, torque, grip, com, view_row, _carry_standing_row(q)]


def _unfold_row() -> CheckResult:
    """PICK_UNFOLD_ROW (hard; final review I2; needs the STEPs): the pick's path out of the stow and "above" the item
    (cad.arm.unfold_path) at the zone's centre and its four corners (cad.arm.unfold_targets, from ARM_PICK_X and
    ARM_PICK_Y) keeps the arm off the robot and itself at every sample: apart by the ARM_COLLISION boxes, or, where
    those touch, by the exact solids (cad.arm.path_clears; either model apart is apart, S7-1). Each target's text
    follows."""
    results = [(t, *arm.unfold_path_clears(t)) for t in arm.unfold_targets()]
    return CheckResult(PICK_UNFOLD_ROW, all(ok for _, ok, _ in results),
                       "; ".join(f"({x:g}, {y:g}) mm {text}" for (x, y), _, text in results), True)


def arm_pick_checks() -> list[CheckResult]:
    """Spec D6 over the pick zone's grid (hexapod.arm.pick_targets, cad.arm.pick_poses: grasp_ik, the poses the
    scripted pick holds an item in; the robot at the walk stance). Hard: every target reached (the held item's centre
    within ARM_IK_TOL, the gripper within ARM_PICK_TILT_MAX_DEG of straight down,
    inside the joint ranges); every pose clears the robot and itself by ARM_SWEEP_CLEAR, only the jaws near the ground
    (cad.arm.pick_clearance_report); the path out of the stow and "above" the item clears the robot and itself at the
    zone's centre and four corners (_unfold_row); ARM_ITEM_MASS_G at the tool point within every arm joint's own
    servo's sustained torque; the CoM with the arm at each pose and the item ARM_PICK_MARGIN or more inside the six feet's polygon. Reported: the
    heaviest item the arm holds at the zone's far corners, at the tool point and at the held item's centre
    (cad.arm.held_item_point: the same point, as the twin jaws close on the item from both sides;
    hexapod.arm.GRASP_OFFSET 0). The rows that need the STEPs fail without them, naming them."""
    poses, kg = arm.pick_poses(), arm.item_kg()
    err = max(poses, key=lambda p: p[1].error)
    tilt = max(poses, key=lambda p: p[1].tilt_deg)
    bad = [arm._target_text(t) for t, r in poses if not r.ok]
    out = [CheckResult(PICK_REACH_ROW, not bad,
                       (f"{len(bad)} of {len(poses)} targets out of reach: {', '.join(bad[:4])}; " if bad else
                        f"all {len(poses)} targets ({P.ARM_PICK_GRID} x {P.ARM_PICK_GRID}, x {P.ARM_PICK_X[0]:g} .. "
                        f"{P.ARM_PICK_X[1]:g}, y {P.ARM_PICK_Y[0]:g} .. {P.ARM_PICK_Y[1]:g}, the held item's "
                        f"centre and, the closing axis level, the tool point {P.ARM_PICK_TOOL_Z:g} over the "
                        "ground; grasp_ik): ") +
                       f"worst error {err[1].error * 1000:.3f} mm at {arm._target_text(err[0])} (ARM_IK_TOL "
                       f"{P.ARM_IK_TOL:g}), worst tilt {tilt[1].tilt_deg:.1f} deg at {arm._target_text(tilt[0])} "
                       f"(ARM_PICK_TILT_MAX_DEG {P.ARM_PICK_TILT_MAX_DEG:g})", True)]
    missing = arm.steps_missing()
    if missing:
        out += [CheckResult(PICK_CLEAR_ROW, False, missing, True), CheckResult(PICK_UNFOLD_ROW, False, missing, True)]
    else:
        r = arm.pick_clearance_report()
        out.append(CheckResult(PICK_CLEAR_ROW, arm.sweep_clears(r),
                               f"{_sweep_text(r)} (ARM_SWEEP_CLEAR {P.ARM_SWEEP_CLEAR:g}; the jaws may meet the "
                               "ground)", True))
        out.append(_unfold_row())
    held = [(arm.held_torque(r.q, kg), t) for t, r in poses]
    (tau, sustained, joint), at = max(held, key=lambda h: h[0][0] / h[0][1])
    out.append(CheckResult(PICK_TORQUE_ROW, tau <= sustained,
                           f"worst {tau:.3f} N*m at {joint}, {arm._target_text(at)}, with {P.ARM_ITEM_MASS_G:g} g at "
                           f"the tool point (its {arm_servo(joint).name}'s sustained {sustained:.3f})", True))
    m, at = arm.pick_com_margin()
    out.append(CheckResult(PICK_COM_ROW, m >= P.ARM_PICK_MARGIN,
                           f"{m:.1f} mm inside the six feet's polygon at worst, {arm._target_text(at)}, with "
                           f"{P.ARM_ITEM_MASS_G:g} g at the tool point (ARM_PICK_MARGIN {P.ARM_PICK_MARGIN:g})", True))
    tool, centre = arm.heaviest_item(False), arm.heaviest_item(True)
    worst = max(((arm.held_torque(r.q, kg, at_centre=True), t) for t, r in poses), key=lambda h: h[0][0] / h[0][1])
    (c_tau, c_sustained, c_joint), c_at = worst
    tool_sustained = arm.sustained_torques()[arm.shared.ARM_JOINTS.index(tool[2])]
    out.append(CheckResult(PICK_HEAVIEST_ROW, c_tau <= c_sustained,
                           f"{tool[0] * arm.G_PER_KG:.0f} g at the tool point ({tool[2]} at its sustained "
                           f"{tool_sustained:.3f} N*m, {arm._target_text(tool[1])}); "
                           f"{centre[0] * arm.G_PER_KG:.0f} g at the "
                           f"held item's centre, {arm.shared.GRASP_OFFSET * arm.MM:g} mm across the jaws from it "
                           f"({centre[2]}, {arm._target_text(centre[1])}); {P.ARM_ITEM_MASS_G:g} g at the held item's "
                           f"centre over the zone: worst {c_tau:.3f} N*m at {c_joint}, {arm._target_text(c_at)}",
                           False))
    return out


JSON_FRESH_ROW = "mass_properties.json fresh (R5)"   # the hard row cad.build mends itself (it refreshes the file, R45)


def mass_checks() -> list[CheckResult]:
    """Task 14 (cad.mass_report). Reported: the robot's mass, total and per link, its CoM at the walk stance in each
    com_report case (with the arm and the battery fully rearward, the battery position that would centre it), and
    whether the committed mass_properties.json's numbers match this CAD (they differ on a clone without the gitignored
    vendor STEPs; the row names the sources). Hard: the CoM within COM_CENTRE_MAX of the body centre without the arm,
    inside both tripods' support triangles in every case, and the committed JSON fresh against params.py's hash
    (R5)."""
    m, rep = mass_report.masses_g(), mass_report.com_report()
    total = f"{m['total']:.0f} g: torso {m['torso']:.1f} g + 6 legs of {m['leg']:.1f} g"
    out = [CheckResult("mass: total", True, total, False),
           CheckResult("mass: per link", True, ", ".join(f"{k} {m[k]:.1f} g" for k in ("torso",) + leg.LINKS), False)]
    for case, r in rep.items():
        centre = r.get("battery_x_to_centre_mm")
        text = "({:.2f}, {:.2f}, {:.2f}) mm at the walk stance".format(*r["com_mm"])
        if centre is not None:
            text += f"; the battery at x {centre:.1f} would centre it (rail {P.BATT_X_MIN:g} .. {P.BATT_X_MAX:g})"
        out.append(CheckResult(f"CoM: {case}", True, text, False))
    x, y, _ = rep["no_arm"]["com_mm"]
    out.append(CheckResult("CoM centred without the arm", abs(x) <= P.COM_CENTRE_MAX and abs(y) <= P.COM_CENTRE_MAX,
                           f"x {x:.2f}, y {y:.2f} mm (COM_CENTRE_MAX {P.COM_CENTRE_MAX:g})", True))
    for case, r in rep.items():
        out.append(CheckResult(f"tripod margin: {case}", r["tripod_margin_mm"] > 0,
                               f"{r['tripod_margin_mm']:.1f} mm from the CoM to the nearest edge (negative outside)",
                               True))
    h = mass_report.json_stale()
    out.append(CheckResult(JSON_FRESH_ROW, not h, "; ".join(h) or "params.py's hash matches", True))
    ok, text = mass_report.json_numbers()
    out.append(CheckResult("mass_properties.json numbers vs this CAD", ok, text, False))
    return out


def _mm_by_stance(mm: dict[str, float]) -> str:
    return ", ".join(f"{s} {v:.2f} mm" for s, v in mm.items())


def _stress_text(link: str, weak: stiffness.Stress, peak: stiffness.Stress) -> str:
    def part(r: stiffness.Stress) -> str:
        return f"{r.mpa:.1f} MPa ({r.mpa / P.LEG_LAYER_MPA:.2f} of it) at {r.at.s:.1f} mm along, {r.stance}"
    w = weak.at
    text = f"{link} {part(weak)}, its weakest section (I {w.i:.0f} mm^4, c {w.c:.1f} mm)"
    return text + ("" if peak.at == weak.at else f"; its peak {part(peak)}")


LC2_SIDEWAYS_ROW = "stiffness: LC2 sideways foot deflection"
LC2_STRENGTH_ROW = "strength: LC2 fatigue"
LC3_STRENGTH_ROW = "strength: LC3 stall envelope"
BUCKLING_ROW = "strength: lattice buckling (LC3 x 1.5)"
JOINT_ROW = "strength: shank joint (LC3)"
NUT_ROW = "strength: shank nut bearing (LC3)"


def _lateral_text(results: Sequence[stiffness.CaseResult]) -> str:
    return ", ".join(f"{r.case.stance} {r.lateral_mm:.2f} mm" for r in results if r.case.kind == "LC2")


def _peaks_text(results: Sequence[stiffness.CaseResult], kind: str) -> str:
    """Per stance, each link's worst peak over the kind's cases: its MPa, s, allowable and case."""
    out = []
    for stance in stiffness.STANCES_CHECKED:
        rs = [r for r in results if r.case.kind == kind and r.case.stance == stance]
        worst = [max((r.peaks[link] for r in rs), key=lambda p: p.mpa / p.allowable) for link in rs[0].peaks]
        out.append(f"{stance}: " + ", ".join(f"{p.link} {p.mpa:.1f} MPa at s {p.s:.1f} mm (allowable "
                                             f"{p.allowable:.1f}, {p.case})" for p in worst))
    return "; ".join(out)


def _within(results: Sequence[stiffness.CaseResult], kind: str) -> bool:
    return all(p.mpa <= p.allowable for r in results if r.case.kind == kind for p in r.peaks.values())


def buckling_row() -> CheckResult:
    """Hard: the tibia shank's lattice members under every LC3 case (cad.stiffness.lattice_member_forces) x
    BUCKLING_FACTOR within their pinned Euler loads (tibia_shank.euler_capacity: the longest chord bay, side-face
    diagonal and front/back-face diagonal)."""
    from cad.parts import tibia_shank
    cap = tibia_shank.euler_capacity()
    lc3 = [c for c in stiffness.cases() if c.kind == "LC3"]
    forces = [(stiffness.lattice_member_forces(c), c.name) for c in lc3]
    worst = [max(((f[k], name) for f, name in forces), key=lambda m: m[0].newtons) for k in range(len(cap))]
    ok = all(m.newtons * P.BUCKLING_FACTOR <= c for (m, _), c in zip(worst, cap))
    text = "; ".join(f"{what} {m.newtons:.1f} N at s {m.s:.1f} mm ({name}) x {P.BUCKLING_FACTOR:g} vs {c:.0f} N "
                     f"(x{c / (m.newtons * P.BUCKLING_FACTOR):.1f})"
                     for what, (m, name), c in zip(("chord", "side diagonal", "front/back diagonal"), worst, cap))
    return CheckResult(BUCKLING_ROW, ok, text + " (pinned Euler loads, each member about its weaker axis)", True)


def joint_rows() -> list[CheckResult]:
    """The tibia's yoke-shank joint under every LC3 case (cad.parts.tibia.joint_load), both bearings along the layers in
    both print poses. Hard: each bolt's washer bearing within allowable_mpa("LC3", along=True), and its nut's within the
    larger of that and SHANK_NUT_ACCEPTED_MPA. Reported: the nut's against the allowable itself, which it misses in ASA
    (accepted by the user, 2026-12-28)."""
    from cad.parts import tibia as tibia_mod
    lc3 = [c for c in stiffness.cases() if c.kind == "LC3"]
    j, name = max(((tibia_mod.joint_load(c), c.name) for c in lc3), key=lambda x: x[0].bolt_n)
    allowable = loads.allowable_mpa("LC3", along=True)
    accepted = P.SHANK_NUT_ACCEPTED_MPA
    return [
        CheckResult(JOINT_ROW, j.head_bearing_mpa <= allowable and j.nut_bearing_mpa <= max(allowable, accepted),
                    f"{j.bolt_n:.0f} N a bolt ({name}): washer {j.head_bearing_mpa:.1f} MPa (allowable {allowable:.1f}, "
                    f"along the layers), nut {j.nut_bearing_mpa:.1f} MPa (held to the accepted "
                    f"SHANK_NUT_ACCEPTED_MPA {accepted:g}; {NUT_ROW!r} has it against the allowable)", True),
        CheckResult(NUT_ROW, j.nut_bearing_mpa <= allowable,
                    f"nut bearing {j.nut_bearing_mpa:.1f} MPa at {j.bolt_n:.0f} N a bolt ({name}), allowable "
                    f"{allowable:.1f} along the layers (LEG_ALONG_MPA {P.LEG_ALONG_MPA:g} / ULTIMATE_FACTOR "
                    f"{P.ULTIMATE_FACTOR:g}); a miss in ASA is accepted (the user, 2026-12-28)", False)]


PLATE_ROW = "belly plate: retention at LC3"


def plate_row() -> CheckResult:
    """Reported (the leg redesign's Task 10, ruling 5): the box's shear flow at LC3 along each of the belly plate's
    edges over the span where it is anchored (belly_plate.retention), against the bearing on each end of its lip and
    of its ear (measured on the solids); the in-plane couple of the two edges' reactions as y-bearing either side of
    the screw, on every face each edge bears on (the +y edge's measured on the solids); the groove's +x stop's face
    under its side's whole y-bearing (it closes first); each +x stop under the loads it carries at once (its end's
    x-bearing and its face's y-bearing), the rebate's the end of the bar closing the plug window below
    (FEMUR_PLUG_BAR_T, bar A), held by its root and by the bar by their stiffnesses (belly_plate.stub_root), under
    the ear's crush ribs' standing preload too (BELLY_EAR_CRUSH), unrelaxed, and with its root taking every x-load
    (the bound on that hand share, Stop.bound) and its end free to turn (the full lever, reported); the bar along the
    layers; and the screw's clamp friction alone, at the ear. ok: every bearing and the bar within the allowable along
    the layers, every stop's von Mises and its bound within the allowable across the layers."""
    from cad.parts import belly_plate
    r = belly_plate.retention()
    st = belly_plate.stub_root()
    groove, stub = r.stops
    without = belly_plate.stub_stress(stub.fx, stub.fy)[2]
    free = belly_plate.stub_stress(stub.fx, stub.fy, stub.preload, guided=False)[2]
    bar_fy = dict(r.couples[1].shares)[r.bar.where]
    share = dict(r.couples[0].shares)[f"the {groove.where}"]
    ends = ", ".join(f"{b.where} {b.mpa:.1f} MPa on {b.mm2:.2f} mm^2" for b in r.ends)
    couples = "; ".join(f"{c.where}, {c.lever:.1f} mm apart: {c.newtons:.0f} N, lip side {c.lip.mpa:.1f} MPa on "
                        f"{c.lip.mm2:.1f} mm^2, arm side {c.arm.mpa:.1f} MPa on {c.arm.mm2:.1f} mm^2 ("
                        + ", ".join(f"{w} {n:.1f} N" for w, n in c.shares) + ")" for c in r.couples)
    return CheckResult(PLATE_ROW, r.ok,
                       f"{r.edge_n:.1f} N along each edge over x {r.span[0]:g} to {r.span[1]:g} ({r.case}: torque "
                       f"{r.torque:.0f} N.mm, Bredt q = T / 2 A_m = {r.shear_flow:.2f} N/mm, A_m {r.area:.0f} mm^2). "
                       f"End bearing, measured on the solids: {ends} (allowable {r.allowable:.1f}, along the layers in "
                       f"both parts). The in-plane couple, {r.edge_n:.1f} N x {r.lever_y:.1f} mm = {r.couple_nmm:.0f} "
                       f"N.mm, as y-bearing either side of the screw, each side at one pressure (the ear's rebate is "
                       f"open in y; the 45 deg hinge faces left out; every face FIT_SLIP / 2 = {P.FIT_SLIP / 2:g} mm "
                       f"off the plate's edge, so of a side's faces one further from the screw closes no later; the "
                       f"+y edge's faces measured on the solids): {couples}. The {groove.where}'s face closes first, "
                       f"so it may take more than its area's {share:.1f} N, up to its side's whole {groove.fy:.0f} N: "
                       f"{r.groove_face.mpa:.1f} MPa on {r.groove_face.mm2:.1f} mm^2. The +x stops under "
                       f"both loads at once (von Mises, allowable {r.across_allowable:.1f} across the layers): the "
                       f"{groove.where}, {groove.fx:.1f} N along x, shear-out {groove.tau:.1f} MPa on its three planes "
                       f"({groove.mm2:.2f} mm^2, held along them: no lever), its {groove.fy:.0f} N in y pressing it "
                       f"into the wall behind it, sigma_eq {groove.eq:.1f}; the {stub.where}, the end of the bar "
                       f"closing the window below ({st.bar_mm2:.1f} mm^2 over {st.bar_l:g} mm, measured), held by its "
                       f"root ({st.lx:g} x {st.ly:g} mm, a layer plane) and by the bar, so not a stub: {stub.fx:.1f} "
                       f"N along x {st.hx:.2f} mm under its root (the ear's end, measured), the ear's {st.ribs} crush "
                       f"ribs' standing preload on its face, {stub.preload:.1f} N ({st.ribs} x {st.rib_mm2:.3f} mm^2 "
                       f"crushed BELLY_EAR_CRUSH {P.BELLY_EAR_CRUSH:g} mm x CRUSH_RIB_FLOW_MPA "
                       f"{P.CRUSH_RIB_FLOW_MPA:g}, an estimate, unrelaxed) {st.rib_h:.2f} mm under it, the root taking "
                       f"{st.share(st.hx):.2f} and {st.share(st.rib_h):.2f} of them by stiffness (its end held from "
                       f"turning by the bar: half the lever), and {stub.fy:.1f} N of the couple {st.hy:g} mm under it: "
                       f"shear {stub.tau:.1f} MPa, bending {stub.sigma:.1f} across the layers, sigma_eq {stub.eq:.1f} "
                       f"(x{r.across_allowable / stub.eq:.2f}; {without:.1f} without the preload); the root taking "
                       f"every x-load, none along the bar (the bound on that share), sigma_eq {stub.bound:.1f} "
                       f"(x{r.across_allowable / stub.bound:.2f}); with the shares but its end free to turn (the full "
                       f"lever), {free:.1f}; the bar, the x-loads "
                       f"whole and its face's {bar_fy:.1f} N of the couple: {r.bar.mpa:.1f} MPa along the layers "
                       f"(allowable {r.allowable:.1f}). The screw's clamp friction alone, "
                       f"at the ear (the +y edge) only: {r.friction_n:.0f} N (BELLY_SCREW_PRELOAD_N "
                       f"{P.BELLY_SCREW_PRELOAD_N:g} x BELLY_FRICTION {P.BELLY_FRICTION:g}). The neck (x {r.span[1]:g} "
                       "to the plug window's end) isn't anchored: the hub slot and the window leave no wall to fix the "
                       "plate to, so its margin is unchanged (spec s7.1's 105 N was four screws' share over x 81 to "
                       "116)", False)


PLATE_SPAN_ROW = "belly plate: LC2 sideways, fused over the ear only"


def plate_span_row() -> CheckResult:
    """Reported, a sensitivity (the leg redesign's Task 10, fix round 1): the LC2 sideways foot deflection with the
    femur's belly plate fused only over the screw-held ear's span (the arm's rebate) instead of the anchored span
    (cad.stiffness.lc2_lateral), without the knee servo's housing in torsion and with it, beside the leg's own model's.
    Judged as LC2_SIDEWAYS_ROW: with the housing, against LATERAL_DEFLECTION_TARGET."""
    from cad.parts import femur
    seat = femur.belly_seat()
    ear = {h: stiffness.lc2_lateral(seat.rebate, h) for h in (False, True)}
    own = {h: stiffness.lc2_lateral(None, h) for h in (False, True)}
    return CheckResult(PLATE_SPAN_ROW, max(ear[True].values()) <= P.LATERAL_DEFLECTION_TARGET,
                       f"fused over x {seat.rebate[0]:g} to {seat.rebate[1]:g}: {_mm_by_stance(ear[False])} without "
                       f"the knee servo's housing in torsion, {_mm_by_stance(ear[True])} with it; the leg's model, "
                       f"fused over x {seat.x0:g} to {seat.x1:g}: {_mm_by_stance(own[False])} without, "
                       f"{_mm_by_stance(own[True])} with (LATERAL_DEFLECTION_TARGET "
                       f"{P.LATERAL_DEFLECTION_TARGET:g} mm, judged with the housing)", False)


def stiffness_checks() -> list[CheckResult]:
    """Task 15 (cad.stiffness: beam theory on the printed links' skins, not FEA). Hard: the foot's deflection under
    the governing force (R41: the larger of the brief's force and the worst static foot force with the arm on, x
    SHOCK_FACTOR), the worse of the walk and low poses, under DEFLECTION_MAX. Reported: the deflection under the
    brief's own force, the static foot forces, each link's weakest section (R42: sampled every SAMPLE_STEP) with how
    often a section face's skin offset fell back to the whole face (cad.stiffness.offset_fallbacks), and its bending
    stress there and at its peak against LEG_LAYER_MPA.
    The leg redesign's load cases (cad.loads, cad.stiffness.case_results): hard, the LC2 (fatigue) and LC3 (stall)
    stresses, every link's peak sigma_eq within its allowable along or across the layers, judged without the knee
    servo's housing in torsion (its grip depends on how its crush ribs print); reported, the LC2 sideways deflection
    with the housing and without, judged with it against LATERAL_DEFLECTION_TARGET (spec s8: without it is the
    fallback). Hard too, the tibia shank's lattice buckling and its joint's bearing under LC3 (`buckling_row`,
    `joint_rows`). Reported, the joint's nuts against the allowable (`joint_rows`), the belly plate's retention at LC3 (`plate_row`) and the LC2 sideways deflection with it
    fused over its ear only (`plate_span_row`, a sensitivity)."""
    g, brief = stiffness.governing_force(), stiffness.brief_force()
    d = {s: stiffness.foot_deflection_mm(s) for s in stiffness.STANCES_CHECKED}
    b = {s: stiffness.deflection_mm(s, brief) for s in stiffness.STANCES_CHECKED}
    worst = max(d, key=d.get)
    f, n, r = stiffness.worst_static_load()
    tripods = "; ".join(f"x {c.battery_x:g} {c.stance} " + " ".join(f"{m} {v:.1f}" for m, v in zip(c.legs, c.forces))
                        for c in stiffness.static_foot_loads())
    weak = "; ".join(f"{link} {st.s:.1f} mm along, I {st.i:.0f} mm^4"
                     for link, st in stiffness.weakest_sections().items())
    c = stiffness.compliance(worst)
    share = ", ".join(f"{link} {v / sum(c.values()):.0%}" for link, v in c.items())
    fb = "; ".join(f"{link} {k.failed} failed, {k.vanished} thinner than the skin, of {k.faces} faces in {k.samples} "
                   "samples" for link, k in stiffness.offset_fallbacks().items())
    sigma = stiffness.stresses()
    peak = max(r.mpa for _, r in sigma.values())
    lc, lc_housing = stiffness.case_results(False), stiffness.case_results(True)   # the hard rows read the first
    side = max(r.lateral_mm for r in lc_housing if r.case.kind == "LC2")
    lc2 = next(r.case for r in lc if r.case.kind == "LC2")
    stress = ("sigma_eq = sqrt((sigma_in + sigma_lat)^2 + 3 tau^2) on the links' skins, the knee servo's housing not "
              "in torsion, against the strength along or across the layers")
    return [
        CheckResult("stiffness: foot deflection", d[worst] < P.DEFLECTION_MAX,
                    f"{d[worst]:.2f} mm at {worst} under {g.newtons:.1f} N ({g.source}); {_mm_by_stance(d)} "
                    f"(DEFLECTION_MAX {P.DEFLECTION_MAX:g}); beam theory on the links' skins, not FEA", True),
        CheckResult("stiffness: under the brief's force", max(b.values()) < P.DEFLECTION_MAX,
                    f"{_mm_by_stance(b)} under {brief:.1f} N (FEMUR_LOAD_NM / LOW_REACH x SHOCK_FACTOR)", False),
        CheckResult("stiffness: static foot forces", True,
                    f"worst {n} {f:.1f} N (arm on, battery x {r.battery_x:g}, feet at {r.stance}); N per tripod: "
                    f"{tripods}", False),
        CheckResult("stiffness: weakest sections", True,
                    f"{weak} (skin only); share of the {worst} deflection: {share}; skin offset fallbacks (the "
                    f"whole face counted as skin): {fb}", False),
        CheckResult("stiffness: peak bending stress", peak < P.LEG_LAYER_MPA,
                    f"M c / I under {g.newtons:.1f} N, skin only, against LEG_LAYER_MPA {P.LEG_LAYER_MPA:g} "
                    "(layer to layer): " + "; ".join(_stress_text(link, *r) for link, r in sigma.items()), False),
        CheckResult(LC2_SIDEWAYS_ROW, side <= P.LATERAL_DEFLECTION_TARGET,
                    f"{_lateral_text(lc_housing)} with the knee servo's housing in torsion; {_lateral_text(lc)} "
                    f"without (LATERAL_DEFLECTION_TARGET {P.LATERAL_DEFLECTION_TARGET:g} mm, judged with it); "
                    f"{lc2.lateral:.1f} N sideways with {lc2.force[1]:.1f} N vertical at the foot", False),
        CheckResult(LC2_STRENGTH_ROW, _within(lc, "LC2"),
                    f"{stress} / FATIGUE_FACTOR {P.FATIGUE_FACTOR:g}: {_peaks_text(lc, 'LC2')}", True),
        CheckResult(LC3_STRENGTH_ROW, _within(lc, "LC3"),
                    f"{stress} / ULTIMATE_FACTOR {P.ULTIMATE_FACTOR:g}, the worst of the four stall sign pairs: "
                    f"{_peaks_text(lc, 'LC3')}", True),
        buckling_row(),
        *joint_rows(),
        plate_row(),
        plate_span_row(),
    ]


def body_stiffness_checks() -> list[CheckResult]:
    """The closed-box body's goals against today's body (cad.body_stiffness's shell model; the baselines are
    params.BODY_BASELINE_*, measured on b2d4da5). The twist, hips, arm pad and battery floor rows are hard; the
    stowed pad, the peak stress and the structure mass are reported. Twist: ok when its stiffness is at least
    BODY_TWIST_GAIN_MIN times the baseline's. Hips, arm pad (the pick pose; the stowed pose is a row of its own,
    reported only: its reading moves 63 % with the mesh, BR14) and battery floor: ok when no case is softer than its
    baseline (by more than BASELINE_RTOL, relative) or unmeasured (NaN). The rules are body_stiffness.gain_ok and
    softer, which the searches judge by too. Peak stress under the body material's strength (P.BODY_MATERIAL:
    ASA_STRENGTH_MPA). Structure mass at least BODY_MASS_CUT_MIN under BODY_STRUCTURE_BASELINE_G (reported, and FAIL:
    the user chose twist over mass on 2026-12-04). Without the arm's STEPs the pad rows read "skipped" (ok) and both
    are reported: the pad isn't measured, so a hard PASS there would mean nothing."""
    bs = body_stiffness
    tw = body_stiffness.twist()
    ratio = tw.nm_per_deg / P.BODY_BASELINE_TWIST_NM_PER_DEG
    hip_rows = body_stiffness.hip_cases()
    hips = {f"{c.leg} {c.stance}": c.mm_per_n for c in hip_rows}
    hip_case, hip_ratio = bs.worst_ratio(hips, P.BODY_BASELINE_HIP_MM_PER_N)
    foot = max(hip_rows, key=lambda c: c.foot_mm)
    f = stiffness.governing_force().newtons
    pads = {c.pose: c.deg_per_nm for c in body_stiffness.pad_cases()}
    floor = {" ".join(c.tripod): c.mm_per_n for c in body_stiffness.floor_cases()}
    floor_case, floor_ratio = bs.worst_ratio(floor, P.BODY_BASELINE_FLOOR_MM_PER_N)
    peaks = body_stiffness.peak_stresses()
    peak_case = max(peaks, key=lambda k: peaks[k][0])
    strength = P.MATERIAL_STRENGTH_MPA[P.BODY_MATERIAL]
    mpa, grid = peaks[peak_case]
    g = mass_report.structure_mass_g()
    goal = (1 - P.BODY_MASS_CUT_MIN) * P.BODY_STRUCTURE_BASELINE_G
    cut = 1 - g / P.BODY_STRUCTURE_BASELINE_G
    skipped = "skipped: the arm's STEP files are missing"
    if pads:
        pick = pads["pick"]
        pad_ok = not bs.softer({"pick": pick}, P.BODY_BASELINE_PAD_DEG_PER_NM)
        pad_text = (f"pick {pick:.4f} deg/(N*m), {pick / P.BODY_BASELINE_PAD_DEG_PER_NM['pick']:.2f} of its baseline "
                    f"{P.BODY_BASELINE_PAD_DEG_PER_NM['pick']:.4f} (1.00 or less is the goal)")
        stowed = pads["stowed"]
        stowed_ok = not bs.softer({"stowed": stowed}, P.BODY_BASELINE_PAD_DEG_PER_NM)
        stowed_text = (f"reported only: mesh-sensitive (BR14): {stowed:.4f} deg/(N*m), "
                       f"{stowed / P.BODY_BASELINE_PAD_DEG_PER_NM['stowed']:.2f} of its baseline "
                       f"{P.BODY_BASELINE_PAD_DEG_PER_NM['stowed']:.4f} (1.00 or less is the goal)")
    else:
        pad_ok = stowed_ok = True
        pad_text = stowed_text = skipped
    pad_hard = bool(pads)                 # the arm pad's goal row is hard only when it is measured
    return [
        CheckResult("body stiffness: twist", bs.gain_ok(ratio),
                    f"{tw.nm_per_deg:.2f} N*m/deg, {ratio:.2f} x the baseline {P.BODY_BASELINE_TWIST_NM_PER_DEG:.2f} "
                    f"(goal {P.BODY_TWIST_GAIN_MIN:g} x); shares behind / at / ahead of the middle hips "
                    + " / ".join(f"{tw.shares[k]:.2f}" for k in ("behind", "at", "ahead")), True),
        CheckResult("body stiffness: hips", not bs.softer(hips, P.BODY_BASELINE_HIP_MM_PER_N),
                    f"worst {hip_case} {hip_ratio:.2f} of its baseline (1.00 or less is the goal); the body's "
                    f"largest foot movement {foot.foot_mm:.3f} mm ({foot.leg} {foot.stance}) at {f:.1f} N, next to "
                    f"DEFLECTION_MAX {P.DEFLECTION_MAX:g} mm", True),
        CheckResult("body stiffness: arm pad", pad_ok, pad_text, pad_hard),
        CheckResult("body stiffness: arm pad stowed", stowed_ok, stowed_text, False),
        CheckResult("body stiffness: battery floor", not bs.softer(floor, P.BODY_BASELINE_FLOOR_MM_PER_N),
                    f"worst {floor_case} {floor_ratio:.2f} of its baseline (1.00 or less is the goal)", True),
        CheckResult("body stiffness: peak stress", mpa < strength,
                    f"{mpa:.1f} MPa in {grid} ({peak_case}) against {P.BODY_MATERIAL}_STRENGTH_MPA {strength:g} "
                    "(an indicator: it sits at the rigid bodies' edges)", False),
        CheckResult("body: structure mass", g <= goal,
                    f"{g:.1f} g, cut {cut:.1%} (goal {P.BODY_MASS_CUT_MIN:.0%}: at most {goal:.1f} g of "
                    f"{P.BODY_STRUCTURE_BASELINE_G:g} g; reported: the user chose twist over mass, 2026-12-04)",
                    False),
    ]


def urdf_checks() -> list[CheckResult]:
    """Task 16 (cad.urdf). Reported: the URDF and the MJCF it writes into cad/urdf (gitignored) compile in MuJoCo with
    the 18 joints, no actuators and the CAD's mass; the value lists each mesh's triangle count."""
    ok, text = urdf.check()
    return [CheckResult("URDF compiles in MuJoCo", ok, text, False)]


GRIPPER_HOLD_ROW = "gripper hold: friction margin on the 150 g item (G6)"
GRIPPER_TEETH_ROW = "gripper teeth: Lewis stress at the servo's full stall (G6, D2)"
GRIPPER_RANGE_ROW = "gripper range (G5)"
GRIPPER_LIGHTER_ROW = f"gripper lighter than the Fin-Ray's {P.TWIN_FINRAY_SLICER_G:g} g, like for like (K6)"
GRIPPER_MASS_ROW = f"gripper mass vs the {P.TWIN_MASS_TARGET_G:g} g it replaces (G7)"


def gripper_checks() -> list[CheckResult]:
    """The twin-jaw gripper's rows (spec G5, G6, G7, G10), read from params and cad.twin_jaw's functions with no files
    (the hold's friction comes from the sim model built on boxes alone when the meshes are missing). Hard: the squeeze's
    friction holds the item P.TWIN_HOLD_MARGIN times over at the servo's torque cap (G6); the teeth's Lewis stress at the
    servo's whole stall stays within P.PETG_YIELD_MPA (G6, D2). Reported: the range and the pick opening (G5); the
    gripper's mass against the Fin-Ray parts it replaces (G7: over it is not a stop). Hard (K6): the gripper, on the
    slicer rule, is under P.TWIN_FINRAY_SLICER_G, the Fin-Ray gripper's own figure on that rule (like for like)."""
    margin = twin_jaw.hold_margin()
    full = twin_jaw.tooth_stress_mpa(P.TWIN_MODULE, P.TWIN_TEETH, P.TWIN_FACE, twin_jaw.teeth_torque_nm())
    share = twin_jaw.tooth_stress_mpa(P.TWIN_MODULE, P.TWIN_TEETH, P.TWIN_FACE, twin_jaw.jaw_b_torque_nm())
    lo, hi = P.TWIN_GRIPPER_RANGE_DEG
    total = twin_jaw.gripper_mass_g()
    claws = sum(len(poses) for poses in P.TWIN_CLAW_POSES.values())
    parts = ", ".join(f"{n.removeprefix('gripper_').replace('_', ' ')} {g:g}" + (f" x {claws}" if n == twin_jaw.CLAW else "")
                      for n, g in P.TWIN_PART_MASSES_G.items())
    hardware = (f"{P.CLAW_SCREWS} claw screws M3 x {twin_jaw.claw_screw_length()} "
                f"{P.CLAW_SCREWS * twin_jaw.claw_screw_g():.1f}, pin stack {twin_jaw.pin_stack_g():.2f}")
    return [
        CheckResult(GRIPPER_HOLD_ROW, margin >= P.TWIN_HOLD_MARGIN,
                    f"{margin:.2f}x (TWIN_HOLD_MARGIN {P.TWIN_HOLD_MARGIN:g}): mu {twin_jaw.item_friction():g} at the "
                    f"servo's torque cap {twin_jaw.gripper_torque_cap():.3f} N*m, lever TWIN_HOLD_LEVER "
                    f"{P.TWIN_HOLD_LEVER:g} mm, {P.ARM_ITEM_MASS_G:g} g", True),
        CheckResult(GRIPPER_TEETH_ROW, full <= P.PETG_YIELD_MPA,
                    f"{full:.1f} MPa at {twin_jaw.teeth_torque_nm():.2f} N*m (PETG_YIELD_MPA {P.PETG_YIELD_MPA:g}): "
                    f"module {P.TWIN_MODULE:g}, {P.TWIN_TEETH} teeth, face {P.TWIN_FACE:g}, shift "
                    f"{twin_jaw.profile_shift(P.TWIN_MODULE, P.TWIN_TEETH, P.TWIN_PITCH_R):.3f}, pitch radius "
                    f"{P.TWIN_PITCH_R:g} mm; the mirror plane {twin_jaw.mirror_x():+.1f} mm from the twist axis (G2); "
                    f"both jaws bearing (half each): {share:.1f} MPa", True),
        CheckResult(GRIPPER_RANGE_ROW, True,
                    f"{lo:.1f} .. {hi:.1f} deg (TWIN_GRIPPER_RANGE_DEG); the pick opens "
                    f"{math.degrees(arm.shared.PICK_OPEN):g} deg (PICK_OPEN)", False),
        CheckResult(GRIPPER_LIGHTER_ROW, total < P.TWIN_FINRAY_SLICER_G,
                    f"{total:.1f} g against {P.TWIN_FINRAY_SLICER_G:g} g (TWIN_FINRAY_SLICER_G: the palm and two jaws "
                    f"at effective_density, the four blades at their recorded designer-profile figure, the eight M3x20 "
                    f"and the pin stack as hardware); our palm, two jaws and two claws: {parts}, {hardware}", True),
        CheckResult(GRIPPER_MASS_ROW, total <= P.TWIN_MASS_TARGET_G,
                    f"{total:.1f} g against {P.TWIN_MASS_TARGET_G:g} g: {parts}, {hardware}", False)]


def _camera_stl_row() -> CheckResult:
    """CAMERA_STL_ROW (hard): wrist_camera.stale_gripper_stls is empty. Without the official STEPs the parts can't be
    built to compare with: it fails naming them."""
    missing = arm.official_steps_missing()
    stale = [] if missing else wrist_camera.stale_gripper_stls()
    return CheckResult(CAMERA_STL_ROW, not missing and not stale,
                       missing or "; ".join(stale) or "the palm's and both jaws' STLs span the built parts' boxes, "
                       "to the mesh's deflection (the camera's clearances read them)", True)


def camera_checks() -> list[CheckResult]:
    """The wrist camera's three hard rows at its stored pose (wrist_camera.stored_pose; spec C3, C5, C8):
    - the grasp view (wrist_camera.grasp_view): the RGB lens's worst gap and item shares hidden against
      CAMERA_RGB_HIDE_MAX, the depth imagers' shares (reported), the counts, the grip block against
      CAMERA_GRIP_BLOCK_MAX, the palm's share, the open-frame shares (open_view_hidden) and the item's depth;
    - the package (camera_package, "part": the camera, plug, cable, bracket and screw heads) clears both jaws over the
      gripper's range, and the wrist over the wrist roll's, each by ARM_STOW_CLEAR (jaw_clearance_mm,
      wrist_roll_clearance_mm).
    - the generated palm and jaw STLs the clearances read are current (CAMERA_STL_ROW: wrist_camera.stale_gripper_stls;
      final review M4), as the sim's solids are built live. It needs the official STEPs.
    Without the camera's files (wrist_camera.missing()) each fails with that text. The camera's solids are arm solids,
    so its D5 and D6 clearances are already in the stow and pick rows."""
    missing = wrist_camera.missing()
    if missing:
        return [CheckResult(n, False, missing, True)
                for n in (CAMERA_VIEW_ROW, CAMERA_JAW_ROW, CAMERA_WRIST_ROW, CAMERA_STL_ROW)]
    pose = wrist_camera.stored_pose()
    v = wrist_camera.grasp_view(pose)
    m, g, p = wrist_camera.open_view_hidden(pose), v.gap_hidden, v.item_hidden
    lo, hi = v.item_depth_mm
    view = CheckResult(
        CAMERA_VIEW_ROW, v.ok,
        f"RGB hides {g[0]:.3f} of the gap and {p[0]:.3f} of the item at worst (CAMERA_RGB_HIDE_MAX "
        f"{P.CAMERA_RGB_HIDE_MAX:g}); depth imagers (reported) gap {g[1]:.3f} and {g[2]:.3f}, item {p[1]:.3f} and "
        f"{p[2]:.3f}; open frame RGB {m[0]:.3f}, depth {m[1]:.3f} and {m[2]:.3f}; {v.out_of_view} gap rays out of "
        f"view, {v.gap_blocked} gap and {v.item_blocked} item rays blocked; grip block {v.grip_block:.3f} (max "
        f"{P.CAMERA_GRIP_BLOCK_MAX:g}), palm {v.palm_block:.3f}; item depth {lo:.1f}-{hi:.1f} mm (depth works from "
        f"{P.CAMERA_DEPTH_MIN:g})", True)
    package = wrist_camera.camera_package(pose, "part")
    jaw, deg, finger = wrist_camera.jaw_clearance_mm(package)
    roll = wrist_camera.wrist_roll_clearance_mm(package)
    return [view,
            CheckResult(CAMERA_JAW_ROW, jaw >= P.ARM_STOW_CLEAR,
                        f"{jaw:.2f} mm at gripper {deg:g} deg, {finger} (ARM_STOW_CLEAR {P.ARM_STOW_CLEAR:g})", True),
            CheckResult(CAMERA_WRIST_ROW, roll >= P.ARM_STOW_CLEAR,
                        f"{roll:.2f} mm over the wrist roll's range (ARM_STOW_CLEAR {P.ARM_STOW_CLEAR:g})", True),
            _camera_stl_row()]


CHECKS: list[Callable[[], list[CheckResult]]] = [part_checks, fit_checks, leg_checks, body_checks, assembly_checks,
                                                 robot_checks, arm_checks, turntable_checks, arm_stow_checks,
                                                 arm_carry_checks, arm_pick_checks,
                                                 gripper_checks, camera_checks,
                                                 mass_checks, stiffness_checks, body_stiffness_checks, urdf_checks]
"""What run_all gathers, in order: each returns its CheckResults."""


def gatherer_row(gather: Callable, error: BaseException) -> CheckResult:
    """The hard FAIL row standing in for a gatherer that raised: its name and the error."""
    return CheckResult(f"checks ran: {getattr(gather, '__name__', str(gather))}", False,
                       f"raised {type(error).__name__}: {error}", True)


def run_all() -> list[CheckResult]:
    """The build's checks, every one of Tasks 4-16 (what stays in the tests is listed in the module docstring):
    hard ones fail the build (cad.build), the others are reported. A gatherer that raises (a part that can't be
    built, a pose out of reach) gives a hard FAIL row naming it and the error, and the others still run."""
    out: list[CheckResult] = []
    for gather in CHECKS:
        try:
            out += gather()
        except Exception as e:                       # noqa: BLE001: any failure is a failing row, not a traceback
            out.append(gatherer_row(gather, e))
    return out


def table(results: Sequence[CheckResult]) -> str:
    """The results as a plain-text table: PASS / FAIL, hard or reported, name, value."""
    w = max(len(r.name) for r in results)
    return "\n".join(f"{'PASS' if r.ok else 'FAIL'}  {'hard' if r.hard else '    '}  {r.name:<{w}}  {r.value}"
                     for r in results)


def main() -> int:
    results = run_all()
    print(table(results))
    return 1 if any(r.hard and not r.ok for r in results) else 0


if __name__ == "__main__":
    raise SystemExit(main())
