"""The twin-jaw gripper (the 2026-12-03 twin-jaw design), each jaw carrying a TPU claw (cad.claw): both jaws turn.
Jaw A turns on the gripper STS3215's shaft, where the Fin-Ray design's moving jaw turned (§6 of the arm decisions);
jaw B turns on an M3 pin in the palm (the gripper body), 2R along -x from the shaft, and a 1:1 pair of spur-gear
sectors of pitch radius R ties them, so jaw B turns by jaw A's angle the other way and the two mirror each other about
the plane x = hinge x - R (spec G1). This module measures the mechanism.

The gears and the pin (spec G2):
- R (`pitch_radius`, P.TWIN_PITCH_R): from the hinge's own x (the mirror plane on the wrist's twist axis) up in
  P.TWIN_R_STEP steps, the first whose pin bosses (`pin_clearance_mm`) clear the servo by SERVO_CLEAR and the
  housing's 10 mm bore (BORE) by MIN_WALL.
- The gear band: the sectors run on the gripper's -y side (R1), between the servo's -y face (`gear_inner_y`,
  P.TWIN_GEAR_Y) and the housing's -y outline (`housing_min_y`, P.TWIN_HOUSING_MIN_Y). Along jaw B's pin, from the
  outline in: the outer boss (P.TWIN_BOSS_T), a washer, the play (R9), the gear face, a washer and the inner boss,
  which holds the nyloc nut in a side-loaded slot (`pin_inner_y`). `max_face_mm` is what that leaves for the face.
- The module, teeth and face (`gear_choice`): the smallest face, then the module least stressed at it, whose bending
  stress at the servo's full stall (D2: an off-centre item meets one jaw alone, and the whole stall crosses the mesh
  until the other arrives) is within PETG_YIELD_MPA. No allowed module puts a whole number of teeth on R, so the count
  is rounded down and both gears take an equal, positive profile shift, which widens the teeth, to make the centre
  distance exactly 2R (`profile_shift`, R2; the 2026-12-29 joint-fits design). The stress is Lewis's for the tooth as
  cut, thinned (R3) and shifted (`tooth_stress_mpa`, ruling S17).

The jaws and the gear sectors (spec G1, G2):
- The frames (`jaw_frames`, `mesh_frames`): jaw A rides on the official moving-jaw link (MOVING), jaw B on
  so101.JAW_B, whose frame is the moving jaw's moved 2R along -x (so101.jaw_b_pose) and which turns the other way
  (JAW_SIGN, R6). The two mirror each other about x = `mirror_x()`. Each jaw part (JAWS) is built in its mesh frame,
  the stock moving jaw's mesh pose in its link. The jaws close no further than where jaw A's claw reaches the mirror
  plane, where jaw B's meets it (`closing_bound_deg`: cad.claw.meet_deg, S24, K4): P.TWIN_TRAVEL_DEG starts there.
- The sectors (`sector_profile`, `sector_solid`): involute teeth (`gear_radii`, `tooth_half_angle`), a fillet in each
  root corner (`root_fillet`, P.TWIN_ROOT_FILLET), on the toothed rim of each jaw (out from `sector_inner_r`), over
  the bearings that cover the travel and two teeth more at each end (`sector_bearings_deg`, R4), in the gear band
  (`band_y`, `band_mesh_z`). Jaw B's teeth are jaw A's mirrored and turned half a pitch, so a space faces each of jaw
  A's teeth (R5). `teeth_overlap_mm2` and `teeth_gap_mm` check the
  pair mesh. Jaw A's web turns over six pegs on the servo's -y face, so it has a relief on that side (`peg_relief`,
  P.TWIN_RELIEF_R and P.TWIN_RELIEF_Y, ruling S19; `relieved`). `sector_envelope`, a sector revolved a full turn, is
  what the servo is cleared against (S20).

The jaws' makings (spec G4, R14, S22, S23; K2 of the 2026-12-06 claw design), which cad.parts.gripper_jaw_a and
cad.parts.gripper_jaw_b put together: the stock moving jaw's pivot (`stock_hub`), the block that holds the claw
(`carrier_extent`) and its slot and bores (`mount_cuts`: P.CLAW_MOUNT, `claw_bores`), the web in the band that backs
each sector and joins it to the carrier (`band_web`), the room the servo sweeps through below the band over the travel
(`servo_keepout`, jaw A's alone: `swept_reach`), and a solid's part in the band revolved a full turn (`band_envelope`),
which the servo is cleared against (S23). Jaw B is jaw A mirrored (`mirror_solid`, MIRROR) but at its hub and in its
band; `box` and `about_z` serve both parts.

The claws (the 2026-12-06 claw design, K2 to K5, K7; cad.claw draws and measures the part, cad.parts.gripper_claw):
one per jaw (CLAW), jaw A's in its mesh frame as built and jaw B's turned a half turn about its mesh y, which is jaw
A's mirrored (P.TWIN_CLAW_POSES, plan P1). Its root seats in the carrier's slot, held by two M3 along the hinge (plan
P2): each from its head on the near ear (P.CLAW_MOUNT["ears"][0]), through the ear's clearance bore and the claw's root,
into a tapped bore in the far ear; `claw_screw_length` is the stocked length that threads far enough and stops short of
the far ear's face, `claw_bores` the bores, `claw_screw_points` the screws' middles.

The pin and the palm (spec G3, G4, R9, S25), which cad.parts.gripper_palm puts together: jaw B's pin (`pin_axis`), the
stack along it from the bolt's head (`pin_stack`), what the bolt clamps (`pin_grip_mm`), its length
(`pin_bolt_length`) and its shank (`pin_shank`); the room jaw B's carrier sweeps over the travel (`swing_room`, from
`swept_reach` and its nearest counterpart, `swept_least`), which the palm leaves it; and the palm's frame on the
gripper link (`palm_location`, the stock follower's mesh pose); `along_y` makes its cylinders about the gripper's y.
`parts`, `write_assets` and `main` (`python -m cad.twin_jaw`) write the four parts' STLs (`metres`: mm to m) into
so101.ASSETS_DIR for the sim (spec G10): the palm, the two jaws and the claw.

The checks (spec G6, hard): the teeth (`tooth_stress_mpa` at `teeth_torque_nm`; jaw B's share when both jaws bear,
`jaw_b_torque_nm`, is reported) and the hold (`hold_margin`: the sim's item friction and gripper torque cap against
the 150 g item, the lever the claw's farthest point from the hinge, R7, K5).

The collision boxes and the tool point (spec G8, G9, K7), for the sim (G10): `fit_collision` fits P.TWIN_COLLISION to
the parts as built, the Fin-Ray gripper's way (spec F6: the palm and each jaw square to its link, each finger along its
claw's ridge crests: `_finger`, plan P4), and `tool_pos_mm` puts the tool point, P.TWIN_TOOL_POS, on the mirror plane
between the fingers, P.CLAW_GRIP_DEPTH back from their tips: the depth at which the lower fingertip clears the ground
by P.ARM_TIP_CLEAR at every pick pose (`tip_clearance_mm`, spec F4's rule, K3).

The wrist roll's window (rulings S30, S31): the jaws' gear sectors reach the wrist bracket's underside past about
+-95 deg of wrist roll, so `wrist_roll_range_deg` measures the widest whole-degree window about 0 over which each jaw
link clears the wrist link by P.TWIN_WRIST_CLEAR (`wrist_clash`, `wrist_clearance_mm`): P.TWIN_WRIST_ROLL_DEG, the
wrist_roll joint's range on so101.links().

The masses and inertials (spec G7, G9): `part_masses_g` (P.TWIN_PART_MASSES_G), `pin_stack_g`, `gripper_mass_g` (the
parts and hardware, from the params, against P.TWIN_MASS_TARGET_G) and `link_inertials` (P.TWIN_INERTIALS), with
`claw_screw_points`, the claws' screws.

Frames and units: mm, deg, N and N m, but where a name says otherwise; the sim's model and cad.so101 are in m and
rad. "The gripper frame" is the `gripper` link's frame (the official model's, in mm): the servo's shaft, jaw A's
hinge, runs along y through `hinge_a()` (20.2, ., -23.4), and the stock gripper body (Wrist_Roll_Follower_SO101, the
"follower") and the gripper STS3215 sit in it at their official mesh poses (`stock_solid`). A jaw's mesh frame is the
stock moving jaw's: its hinge is that frame's z axis through (0, 0). Quaternions are (w, x, y, z). Distances between
build123d shapes are Shape.distance_to's.

cad.arm, cad.urdf, cad.parts, cad.mass_report and hexapod.model_builder are imported inside the functions that use
them, as in the fit code before it (cad.finray_fit, retired): cad.parts and cad.mass_report import this module
(ruling S16). cad.claw imports this module and the claw's part only inside its functions, so it is imported here at
the top.
"""
from __future__ import annotations

import copy
import functools
import math
import sys
from collections.abc import Sequence
from pathlib import Path

import numpy as np

from cad import claw
from cad import params as P
from cad import so101
from hexapod import arm as shared
from hexapod.config import RobotConfig, arm_servo

# The Lewis form factor Y of a 20 deg full-depth involute tooth, loaded at its tip, by tooth count (Shigley's
# Mechanical Engineering Design, Table 14-2). lewis_y interpolates between the rows.
LEWIS_Y: dict[int, float] = {
    12: 0.245, 13: 0.261, 14: 0.277, 15: 0.290, 16: 0.296, 17: 0.303, 18: 0.309, 19: 0.314, 20: 0.322, 21: 0.328,
    22: 0.331, 24: 0.337, 26: 0.346, 28: 0.353, 30: 0.359, 34: 0.371, 38: 0.384, 43: 0.397, 50: 0.409, 60: 0.422,
    75: 0.435, 100: 0.447, 150: 0.460, 300: 0.472, 400: 0.480}
BORE = (-0.3, -23.4, 5.0)  # the follower's 10 mm bore along x through its end wall past the servo (x -35.2 to
                           # -15.0), as (y, z, radius), mm in the gripper frame: the spec's measurement;
                           # test_bore_is_the_steps probes it on the STEP
GRIPPER = "gripper"                        # the link that carries the palm, and the gripper STS3215
MOVING = "moving_jaw_so101_v1"             # the link that turns on the gripper joint: jaw A's
FOLLOWER = "wrist_roll_follower_so101_v1"  # the stock gripper body's mesh (and STEP) on GRIPPER
SERVO = "sts3215_03a_v1"                   # the gripper STS3215's mesh (and STEP) on GRIPPER
CLAW = "gripper_claw"                      # the claw's part and mesh (cad.parts.gripper_claw): one on each jaw
GRIPPER_JOINT = "gripper"                  # the official joint name of the gripper servo
SIM_PREFIX = "arm_"                        # the sim's names for the arm's bodies and actuators (hexapod.model_builder)
SIM_ITEM_AT = (0.3, 0.0)                   # m: where the sim model's item rests (any spot: only its friction is read)
FACE_TOL = 1e-6                            # mm: a face width this far over max_face_mm() still fits (float noise)
MOVING_MESH = "moving_jaw_so101_v1"        # the stock moving jaw's mesh (and STEP) on MOVING: each jaw part's frame
JAWS = ("gripper_jaw_a", "gripper_jaw_b")  # the jaw parts: A on the servo's shaft, B on the pin
JAW_LINK = {"gripper_jaw_a": MOVING, "gripper_jaw_b": so101.JAW_B}  # the link each jaw part rides on
JAW_SIGN = {"gripper_jaw_a": 1, "gripper_jaw_b": -1}  # each jaw's turn per gripper angle (jaw B's mimic multiplier, R6)
MIRROR = np.diag([-1.0, 1.0, 1.0])         # the mirror in the jaws' mesh frames, x negated: a point of jaw A's frame,
MIRROR.setflags(write=False)               # so mirrored, is its mirror image's in jaw B's (spec G1; jaw_frames)
ARC_STEP_DEG = 1.0                         # sector_profile samples its arcs at least this often
FILLET_STEP_DEG = 10.0                     # and its root fillets' (about their own centres: 0.002 mm off a 0.6 mm arc)
FLANK_POINTS = 12                          # sector_profile's points on each involute flank, fillet (or base) to tip
CLEAR_TOL = 1e-6                           # mm: a clearance this far under its least still passes (the STEP's noise)
CLOSE_SEARCH_DEG = (-30.0, 30.0)           # deg: cad.claw.meet_deg looks between (the claw past the mirror plane at
                                           # the first, short of it at the second)
CLOSE_TOL_DEG = 1e-3                       # closing_bound_deg's bisection stops this close


# --- the gears' sums (spec G2, G6) ---

def involute(phi: float) -> float:
    """The involute function, inv phi = tan phi - phi (rad)."""
    return math.tan(phi) - phi


def profile_shift(module: float, teeth: int, radius: float) -> float:
    """The profile shift coefficient x (in modules) that two equal gears of `teeth` teeth of `module` (mm) both take so
    that their centre distance is 2 radius (mm): their working pressure angle a' has cos a' = m N cos a / (2 radius),
    and x = N (inv a' - inv a) / (2 tan a), a = P.TWIN_PRESSURE_DEG. Positive where the uncut gears (pitch radius
    m N / 2) would sit short of each other."""
    alpha = math.radians(P.TWIN_PRESSURE_DEG)
    cos_w = module * teeth * math.cos(alpha) / (2 * radius)
    if not 0.0 < cos_w < 1.0:
        raise ValueError(f"{teeth} teeth of module {module:g} can't mesh at a centre distance of {2 * radius:g} mm")
    return teeth * (involute(math.acos(cos_w)) - involute(alpha)) / (2 * math.tan(alpha))


def lewis_y(teeth: int) -> float:
    """LEWIS_Y at `teeth`, linear between the table's rows. ValueError outside the table (12 to 400 teeth)."""
    rows = sorted(LEWIS_Y)
    if not rows[0] <= teeth <= rows[-1]:
        raise ValueError(f"the Lewis table runs from {rows[0]} to {rows[-1]} teeth, not {teeth}")
    if teeth in LEWIS_Y:
        return LEWIS_Y[teeth]
    hi = next(n for n in rows if n > teeth)
    lo = rows[rows.index(hi) - 1]
    return LEWIS_Y[lo] + (teeth - lo) / (hi - lo) * (LEWIS_Y[hi] - LEWIS_Y[lo])


def tooth_thickness_mm(module: float, teeth: int, radius: float) -> float:
    """The tooth's thickness at its reference radius m N / 2, mm, as cut: m (pi / 2 + 2 x tan a) for the profile
    shift x that sets two such gears 2 radius apart (profile_shift; a = P.TWIN_PRESSURE_DEG), less P.TWIN_GEAR_THIN
    (R3: per tooth, half of it off each flank). The tooth tooth_stress_mpa checks, and the one sector_profile draws
    (ruling S18)."""
    alpha = math.radians(P.TWIN_PRESSURE_DEG)
    return module * (math.pi / 2 + 2 * profile_shift(module, teeth, radius) * math.tan(alpha)) - P.TWIN_GEAR_THIN


def tooth_stress_mpa(module: float, teeth: int, face: float, torque_nm: float, radius: float | None = None) -> float:
    """The bending stress, MPa, in a tooth of the gear pair carrying the torque (N m) at the pitch radius (mm, default
    P.TWIN_PITCH_R): Lewis's, F_t = torque / radius and F_t / (face module Y), face and module in mm, scaled by
    (s0 / s)^2 for the tooth as cut (ruling S17).

    Lewis's Y is for a full, unshifted tooth, but these teeth are neither: R3 thins each by P.TWIN_GEAR_THIN, and the
    profile shift that makes the centre distance 2 radius (profile_shift, x) is negative wherever m N > 2 radius,
    which narrows the tooth. Lewis's stress goes as one over the square of the tooth's thickness, so it is scaled by
    the square of the full tooth's pitch-line thickness, s0 = pi m / 2, over this one's,
    s = m (pi / 2 + 2 x tan a) - P.TWIN_GEAR_THIN (tooth_thickness_mm). The pitch line's ratio is conservative
    for a tooth that loses thickness: Lewis's section is at the root, which is thicker than the pitch line, so the same
    loss is a smaller fraction of it. For one that gains (a positive shift, as the gears have since the 2026-12-29
    joint-fits design) it reads a little low: bending and compression at the root, loaded at the tip, come to about 30
    MPa where it gives 28.6."""
    r = P.TWIN_PITCH_R if radius is None else radius
    s0 = math.pi * module / 2
    s = tooth_thickness_mm(module, teeth, r)
    if s <= 0:
        raise ValueError(f"module {module:g}, {teeth} teeth at r {r:g}: no tooth left ({s:.3f} mm at the pitch line)")
    return torque_nm / (r / 1000) / (face * module * lewis_y(teeth)) * (s0 / s) ** 2


def teeth_torque_nm() -> float:
    """N m, the torque the mesh carries when one jaw meets the item alone: the gripper servo's whole stall
    (hexapod.config.arm_servo). The teeth are sized and checked at it (D2)."""
    return arm_servo(GRIPPER_JOINT).stall_torque


def jaw_b_torque_nm() -> float:
    """N m, jaw B's share of the gripper servo's stall once both jaws bear on the item: half of it (reported)."""
    return teeth_torque_nm() / 2


def max_face_mm() -> float:
    """The widest gear face the band leaves, mm: from the servo's side (P.TWIN_GEAR_Y) out to the housing's outline
    (P.TWIN_HOUSING_MIN_Y), less the outer boss, a washer and the axial play (the inner washer sits past
    P.TWIN_GEAR_Y, R9)."""
    return P.TWIN_GEAR_Y - P.TWIN_HOUSING_MIN_Y - P.TWIN_BOSS_T - P.M3_WASHER_T - P.TWIN_AXIAL_PLAY


def _faces() -> list[float]:
    """The face widths gear_choice tries, mm: from P.TWIN_FACE_MIN in P.TWIN_FACE_STEP steps up to max_face_mm()."""
    room, out = max_face_mm(), []
    face = P.TWIN_FACE_MIN
    while face <= room + FACE_TOL:
        out.append(face)
        face = round(face + P.TWIN_FACE_STEP, 6)
    return out


def gear_choice() -> tuple[float, int, float]:
    """(module mm, teeth, face mm): of P.TWIN_MODULES and the face widths that fit (_faces), those whose
    tooth_stress_mpa at teeth_torque_nm() is within P.PETG_YIELD_MPA (D2): the smallest face, then the least stress at
    it. N = floor(2 R / m) teeth on R = P.TWIN_PITCH_R: rounded down, so m N is never over 2 R and the profile shift
    never negative, which would narrow the teeth (the 2026-12-29 joint-fits design; the nearest count, and the smallest
    module, before). A module whose stress can't be had (tooth_stress_mpa's ValueError: no mesh at 2 R, a tooth count
    off the Lewis table, no tooth left) is passed over. ValueError if none passes, naming each module's stress at the
    widest face that fits, or why it has none."""
    torque, faces = teeth_torque_nm(), _faces()
    if not faces:
        raise ValueError(f"no face width fits: max_face_mm() is {max_face_mm():.2f} mm, under "
                         f"TWIN_FACE_MIN {P.TWIN_FACE_MIN:g}")
    tried, passing = [], []
    for module in P.TWIN_MODULES:
        teeth = math.floor(2 * P.TWIN_PITCH_R / module + 1e-9)
        try:
            stresses = [tooth_stress_mpa(module, teeth, face, torque) for face in faces]
        except ValueError as e:
            tried.append(f"module {module:g} ({teeth} teeth) no stress: {e}")
            continue
        tried.append(f"module {module:g} ({teeth} teeth) {stresses[-1]:.1f} MPa")
        passing += [(face, s, module, teeth) for face, s in zip(faces, stresses) if s <= P.PETG_YIELD_MPA]
    if passing:
        face, _stress, module, teeth = min(passing)
        return module, teeth, face
    raise ValueError(f"no gear passes the teeth check at {torque:g} N m, R {P.TWIN_PITCH_R:g} mm, the widest face "
                     f"{faces[-1]:g} mm, against {P.PETG_YIELD_MPA:g} MPa: " + "; ".join(tried))


# --- the solids in the gripper frame, the band and the pin (spec G2, R1, R9) ---

@functools.cache
def _official(name: str) -> so101.Link:
    """The official model's link `name` (so101.official_links). ValueError if it has none."""
    link = next((link for link in so101.official_links() if link.name == name), None)
    if link is None:
        raise ValueError(f"the official SO-101 model has no link {name!r}")
    return link


@functools.cache
def hinge_a() -> tuple[float, float]:
    """(x, z) mm in the gripper frame of jaw A's hinge, the gripper joint's axis along y: the official moving-jaw
    link's origin, (20.2, -23.4)."""
    link = _official(MOVING)
    if link.parent != GRIPPER:
        raise ValueError(f"{MOVING} hangs on {link.parent}, not {GRIPPER}")
    return round(link.pos[0] * 1000, 6), round(link.pos[2] * 1000, 6)


def _mesh_location(mesh: str):
    """The official mesh pose of a stock part of the gripper link (FOLLOWER or SERVO) in the gripper frame, a
    Location in mm (cad.arm.frame)."""
    from cad import arm
    m = next((m for m in _official(GRIPPER).meshes if m.name == mesh), None)
    if m is None:
        raise ValueError(f"the official {GRIPPER} link has no mesh {mesh!r}")
    return arm.frame(m.pos, m.quat)


@functools.cache
def _stock_solid(mesh: str):
    """stock_solid's solid (the cache's own: never handed out), a deep copy of cad.arm.step_solid's."""
    from cad import arm
    at = _mesh_location(mesh)                   # first: it names a mesh the gripper link hasn't
    return copy.deepcopy(arm.step_solid(mesh)).moved(at)


def stock_solid(mesh: str):
    """A stock part of the gripper link (FOLLOWER or SERVO), its STEP solid placed in the gripper frame at the official
    mesh pose (cad.arm.step_solid, cad.arm.frame). A deep copy of the cached solid, its own shapes: build123d's
    booleans run OCCT's in place, and a STEP solid they have been through can come out of the next one empty (the
    follower, cut to a box less a cylinder, then cut to a box)."""
    return copy.deepcopy(_stock_solid(mesh))


def palm_location():
    """The palm's frame in the gripper frame, a Location in mm: the stock follower's mesh pose (FOLLOWER), since the
    palm (cad.parts.gripper_palm) is built in the follower's mesh frame and takes its place on the gripper link."""
    return _mesh_location(FOLLOWER)


def along_y(radius: float, x: float, z: float, y0: float, y1: float):
    """A solid cylinder of `radius` about the line (x, ., z), from y0 to y1, mm."""
    from build123d import Cylinder, Location
    return Cylinder(radius, y1 - y0, rotation=(90, 0, 0)).moved(Location((x, (y0 + y1) / 2, z)))


def gear_inner_y() -> float:
    """The gear band's servo-side face, mm in the gripper frame (R1): the servo's least y over a ring about each hinge
    axis (jaw A's at hinge_a(), jaw B's 2 P.TWIN_PITCH_R along -x), less SERVO_CLEAR, rounded down to 0.1. The ring
    spans the radii R - 1.25 m to R + m, m the largest of P.TWIN_MODULES (any module's dedendum and addendum), all the
    way round."""
    servo = stock_solid(SERVO)
    bb = servo.bounding_box()
    m = max(P.TWIN_MODULES)
    lo, hi = P.TWIN_PITCH_R - 1.25 * m, P.TWIN_PITCH_R + m
    x, z = hinge_a()
    least = math.inf
    for hx in (x, x - 2 * P.TWIN_PITCH_R):
        ring = (along_y(hi, hx, z, bb.min.Y - 1, bb.max.Y + 1)
                - along_y(lo, hx, z, bb.min.Y - 1, bb.max.Y + 1))
        cut = servo & ring
        if cut.volume > 0:
            least = min(least, cut.bounding_box().min.Y)
    if math.isinf(least):
        raise ValueError("the gears' rings miss the servo: nothing bounds the gear band")
    return math.floor(round((least - P.SERVO_CLEAR) * 10, 6)) / 10       # round(): the STEP's float noise


def housing_min_y() -> float:
    """The stock follower's least y, mm in the gripper frame: the housing's -y outline, where the gear band ends."""
    return stock_solid(FOLLOWER).bounding_box().min.Y


def pin_inner_y() -> float:
    """The inner boss's far end along jaw B's pin, mm in the gripper frame: past the gear band (P.TWIN_GEAR_Y), a
    washer, then the boss's nyloc slot (M3_NYLOC_H + FIT_SLIP) between two nut walls. The axial play sits on the outer
    side (R9)."""
    return P.TWIN_GEAR_Y + P.M3_WASHER_T + 2 * P.M3_NUT_WALL + P.M3_NYLOC_H + P.FIT_SLIP


def _bore():
    """The follower's bore (BORE) as a solid cylinder along x through its end wall: from the housing's -x end (the
    follower's least x) to the servo's -x end."""
    from build123d import Cylinder, Location
    y, z, r = BORE
    x0, x1 = stock_solid(FOLLOWER).bounding_box().min.X, stock_solid(SERVO).bounding_box().min.X
    return Cylinder(r, x1 - x0, rotation=(0, 90, 0)).moved(Location(((x0 + x1) / 2, y, z)))


def pin_clearance_mm(radius: float) -> tuple[float, float]:
    """(to the servo, to the bore), mm, of jaw B's pin bosses at pitch radius `radius`: a cylinder of
    P.TWIN_PIN_BOSS_R about the pin's axis (along y through x = hinge x - 2 radius, the hinge's z), from the housing's
    outline (P.TWIN_HOUSING_MIN_Y) to the inner boss's end (pin_inner_y)."""
    x, z = hinge_a()
    boss = along_y(P.TWIN_PIN_BOSS_R, x - 2 * radius, z, P.TWIN_HOUSING_MIN_Y, pin_inner_y())
    return boss.distance_to(stock_solid(SERVO)), boss.distance_to(_bore())


def pitch_radius() -> float:
    """The gears' pitch radius R, mm (spec G2): from the hinge's x (the mirror plane on the twist axis) up in
    P.TWIN_R_STEP steps, the first whose pin_clearance_mm is at least SERVO_CLEAR to the servo and MIN_WALL to the
    bore. ValueError past P.TWIN_PITCH_R_MAX, naming the clearances at each radius tried."""
    start, tried = hinge_a()[0], []
    k = 0
    while (radius := round(start + k * P.TWIN_R_STEP, 6)) <= P.TWIN_PITCH_R_MAX:
        servo, bore = pin_clearance_mm(radius)
        if servo >= P.SERVO_CLEAR and bore >= P.MIN_WALL:
            return radius
        tried.append(f"R {radius:g}: {servo:.2f} to the servo, {bore:.2f} to the bore")
        k += 1
    raise ValueError(f"no pitch radius up to TWIN_PITCH_R_MAX {P.TWIN_PITCH_R_MAX:g} mm clears the servo by "
                     f"{P.SERVO_CLEAR:g} and the bore by {P.MIN_WALL:g}: " + "; ".join(tried))


# --- the jaws' frames (spec G1, R6) ---

def mirror_x() -> float:
    """The plane the jaws mirror each other about, x = mirror_x(), mm in the gripper frame: halfway between the
    hinges, the moving jaw link's x less P.TWIN_PITCH_R (-0.5)."""
    return hinge_a()[0] - P.TWIN_PITCH_R


def _jaw(jaw: str) -> str:
    if jaw not in JAWS:
        raise ValueError(f"no jaw {jaw!r}: the jaws are {JAWS}")
    return jaw


def jaw_frames(deg: float) -> dict[str, np.ndarray]:
    """Link name -> its frame in the gripper frame (4x4, mm) at gripper angle deg: the moving jaw's (MOVING, at the
    official link's pose) turned deg about its joint's axis, and jaw B's (so101.JAW_B, at so101.jaw_b_pose()) turned
    -deg about the same axis of its own (JAW_SIGN, R6). The two mirror each other about x = mirror_x()."""
    mj = _official(MOVING)
    poses = {MOVING: (mj.pos, mj.quat), so101.JAW_B: so101.jaw_b_pose()}
    out = {}
    for jaw in JAWS:
        link = JAW_LINK[jaw]
        pos, quat = poses[link]
        turn = shared._turn(mj.axis, JAW_SIGN[jaw] * math.radians(deg))
        out[link] = shared._pose(np.asarray(pos) * 1000, quat) @ turn
    return out


def _jaw_mesh_pose() -> np.ndarray:
    """The stock moving jaw's mesh pose in its link (4x4, mm; the official model's: (0, 0, 18.9), unturned)."""
    m = next((m for m in _official(MOVING).meshes if m.name == MOVING_MESH), None)
    if m is None:
        raise ValueError(f"the official {MOVING} link has no mesh {MOVING_MESH!r}")
    return shared._pose(np.asarray(m.pos) * 1000, m.quat)


def mesh_frames(deg: float) -> dict[str, np.ndarray]:
    """Jaw part (JAWS) -> its mesh frame in the gripper frame (4x4, mm) at gripper angle deg: its link's frame
    (jaw_frames) composed with the stock moving jaw's mesh pose in its link. The hinge is that frame's z axis."""
    links, pose = jaw_frames(deg), _jaw_mesh_pose()
    return {jaw: links[JAW_LINK[jaw]] @ pose for jaw in JAWS}


def location(t: np.ndarray):
    """A 4x4 transform in mm (jaw_frames', mesh_frames') as a build123d Location."""
    from build123d import Location, Plane
    return Location(Plane(origin=tuple(t[:3, 3]), x_dir=tuple(t[:3, 0]), z_dir=tuple(t[:3, 2])))


def closing_bound_deg() -> float:
    """deg: the gripper angle at which jaw A's claw first reaches the mirror plane as the gripper closes (S24, K4):
    cad.claw.meet_deg (bisected to CLOSE_TOL_DEG between CLOSE_SEARCH_DEG's ends). Jaw B's claw is its mirror image, so
    the two meet there and the jaws can close no further: the travel's closed end."""
    return claw.meet_deg()


# --- jaw B, jaw A's mirror image (spec G1, G4, R5) ---

def mirror_solid(shape):
    """shape mirrored in the jaws' mesh frames (MIRROR: its x negated), a new shape: a part of jaw A's as jaw B's."""
    from build123d import Plane
    return shape.mirror(Plane.YZ)


# --- the gear sectors (spec G2, R4, R5) ---

def band_y() -> tuple[float, float]:
    """(low, high), mm: the gear band in the gripper's y (R1), the gear face (P.TWIN_FACE) out from the servo's side
    (P.TWIN_GEAR_Y)."""
    return P.TWIN_GEAR_Y - P.TWIN_FACE, P.TWIN_GEAR_Y


def mesh_z(y: float) -> float:
    """mm: the jaws' mesh z of the gripper's y, where each hinge axis (its mesh frame's z axis) crosses the plane at y.
    Both jaws' mesh frames share their y and their z axis, at every angle; z runs along gripper -y."""
    f = mesh_frames(0.0)[JAWS[0]]
    return float((y - f[1, 3]) / f[1, 2])


def band_mesh_z() -> tuple[float, float]:
    """(low, high), mm: band_y() in the jaws' mesh z (mesh_z). The low end is the servo's side."""
    low, high = sorted(mesh_z(y) for y in band_y())
    return low, high


def peg_relief() -> tuple[float, float]:
    """(radius, y), mm, of the relief in jaw A's sector web on the servo's side (ruling S19): the servo's material
    inside the band's y-range (band_y) within rf (gear_radii) of jaw A's hinge, the STS3215's six 2 mm pegs that
    stand proud of its -y face. Its largest radius about the hinge (rf less its distance to a tube from rf out) plus
    SERVO_CLEAR, rounded up to 0.1, and its least y less SERVO_CLEAR, rounded down to 0.1. ValueError if there is no
    such material."""
    x, z = hinge_a()
    y0, y1 = band_y()
    rf = gear_radii()["rf"]
    cut = stock_solid(SERVO) & along_y(rf, x, z, y0, y1)
    if cut.volume <= 0:
        raise ValueError("no servo material in the gear band under the teeth's root: jaw A's web needs no relief")
    tube = along_y(rf + 1, x, z, y0 - 1, y1 + 1) - along_y(rf, x, z, y0 - 1, y1 + 1)
    radius = rf - cut.distance_to(tube) + P.SERVO_CLEAR
    least_y = cut.bounding_box().min.Y - P.SERVO_CLEAR
    return (math.ceil(round(radius * 10, 6)) / 10,              # round(): the STEP's float noise
            math.floor(round(least_y * 10, 6)) / 10)


def gear_radii() -> dict[str, float]:
    """The sectors' radii and teeth, mm (both gears alike: P.TWIN_MODULE m, P.TWIN_TEETH N, a = P.TWIN_PRESSURE_DEG,
    2 P.TWIN_PITCH_R apart):
    - "r", the reference radius m N / 2, and "rb", the base circle's, r cos a;
    - "x", the profile shift (profile_shift, R2);
    - "rf", the root: r - m (1.25 - x), the standard dedendum less the shift;
    - "ra", the tip: r + m (1 + x), or 0.25 m short of the other gear's root, 2R - rf - 0.25 m, if that is less (the
      shifted gears sit closer than their reference radii);
    - "s", the tooth's thickness at r, as cut and thinned (tooth_thickness_mm): the tooth G6's check assumed (S18)."""
    m, n, big_r = P.TWIN_MODULE, P.TWIN_TEETH, P.TWIN_PITCH_R
    r, x = m * n / 2, profile_shift(m, n, big_r)
    rf = r - m * (1.25 - x)
    return {"r": r, "rb": r * math.cos(math.radians(P.TWIN_PRESSURE_DEG)), "rf": rf,
            "ra": min(r + m * (1 + x), 2 * big_r - rf - 0.25 * m), "x": x, "s": tooth_thickness_mm(m, n, big_r)}


def sector_inner_r() -> float:
    """mm: the sectors' inner edge about each hinge, two modules inside the teeth's root: rf - 2 P.TWIN_MODULE
    (gear_radii). The toothed rim runs out from it (sector_profile); the jaws' band webs back it (band_web, S22)."""
    return gear_radii()["rf"] - 2 * P.TWIN_MODULE


def tooth_half_angle(rho: float) -> float:
    """rad: half the angle a tooth spans about its gear's centre at radius rho (mm), s / (2 r) + inv a - inv(acos(rb /
    rho)) on the involute (gear_radii). Below the base circle the flank runs radially: the value at rb."""
    g = gear_radii()
    return (g["s"] / (2 * g["r"]) + involute(math.radians(P.TWIN_PRESSURE_DEG))
            - involute(math.acos(g["rb"] / max(rho, g["rb"]))))


def root_fillet() -> tuple[float, float]:
    """(rad, mm): the fillet in each root corner, an arc of f = P.TWIN_ROOT_FILLET tangent to the root circle and to the
    flank (the 2026-12-29 joint-fits design): the bearing of its centre from the tooth's centre line, at rf + f from the
    gear's centre, and the radius at which it joins the flank. The centre lies on the flank moved out by f: an involute
    moved out by f is the same involute turned by f / rb, and the two touch f apart along the base circle's tangent.
    Where that would fall under the base circle the flank is radial, and the arc is tangent to that line instead.
    ValueError if a space is too narrow for its two."""
    g, f = gear_radii(), P.TWIN_ROOT_FILLET
    centre, rb = g["rf"] + f, g["rb"]
    along = math.sqrt(max(centre ** 2 - rb ** 2, 0.0))         # the base circle's tangent, out to the centre
    if along > f:
        turn, joins = tooth_half_angle(centre) + f / rb, math.hypot(rb, along - f)
    else:
        turn, joins = tooth_half_angle(rb) + math.asin(f / centre), math.sqrt(centre ** 2 - f ** 2)
    if turn > math.pi / P.TWIN_TEETH:
        raise ValueError(f"TWIN_ROOT_FILLET {f:g} mm doesn't fit: its centre is {math.degrees(turn):.2f} deg from the "
                         f"tooth's middle, past the space's at {180 / P.TWIN_TEETH:.2f}")
    return turn, joins


def sector_bearings_deg(jaw: str) -> tuple[float, float]:
    """(from, to) deg, from +x in the jaw's mesh x-y plane, increasing: the bearings the jaw's sector spans. The mesh
    point (where the pitch circles touch, on the hinges' line at x = mirror_x()) sits at bearing 180 - theta in jaw
    A's frame at gripper angle theta, and at theta in jaw B's. Each sector covers theta over P.TWIN_TRAVEL_DEG, widened
    by P.TWIN_SECTOR_EXTRA_TEETH teeth (360 / N deg each) at each end (R4)."""
    extra = P.TWIN_SECTOR_EXTRA_TEETH * 360 / P.TWIN_TEETH
    lo, hi = P.TWIN_TRAVEL_DEG[0] - extra, P.TWIN_TRAVEL_DEG[1] + extra
    return (180.0 - hi, 180.0 - lo) if _jaw(jaw) == JAWS[0] else (lo, hi)


def _tooth_centres(jaw: str) -> list[float]:
    """rad, increasing: the bearings of the jaw's teeth's centre lines, every 2 pi / N. Jaw A has a tooth on the
    hinges' line at gripper 0 (bearing pi); jaw B's are jaw A's mirrored, turned half a pitch, so a space faces it
    (R5). Only the whole teeth: those whose root and its fillets (centre +- root_fillet's bearing) lie inside
    sector_bearings_deg."""
    pitch, half = 2 * math.pi / P.TWIN_TEETH, root_fillet()[0]
    first = math.pi if _jaw(jaw) == JAWS[0] else pitch / 2
    b0, b1 = (math.radians(b) for b in sector_bearings_deg(jaw))
    ks = range(math.floor((b0 - first) / pitch) - 1, math.ceil((b1 - first) / pitch) + 2)
    return [c for c in (first + k * pitch for k in ks) if b0 <= c - half and c + half <= b1]


@functools.cache
def _profile(jaw: str) -> np.ndarray:
    """sector_profile's polygon (read-only)."""
    g = gear_radii()
    rf, rb, ra = g["rf"], g["rb"], g["ra"]
    inner = sector_inner_r()
    b0, b1 = (math.radians(b) for b in sector_bearings_deg(jaw))
    out: list[tuple[float, float]] = []

    def add(p: tuple[float, float]) -> None:
        if not out or math.dist(out[-1], p) > 1e-9:
            out.append(p)

    def at(rho: float, bearing: float) -> None:
        add((rho * math.cos(bearing), rho * math.sin(bearing)))

    def arc(rho: float, a0: float, a1: float) -> None:
        n = max(1, math.ceil(abs(a1 - a0) / math.radians(ARC_STEP_DEG) - 1e-9))
        for i in range(n + 1):
            at(rho, a0 + (a1 - a0) * i / n)

    f = P.TWIN_ROOT_FILLET
    turn, joins = root_fillet()

    def fillet(c: float, side: int) -> list[tuple[float, float]]:
        """The fillet on the side (-1 leading, 1 trailing) of the tooth at bearing c, from the root to the flank."""
        b, on = c + side * turn, c + side * tooth_half_angle(joins)
        x, y = (rf + f) * math.cos(b), (rf + f) * math.sin(b)
        a0 = b + math.pi                       # the root circle's point is toward the gear's centre
        sweep = math.atan2(joins * math.sin(on) - y, joins * math.cos(on) - x) - a0
        sweep = (sweep + math.pi) % (2 * math.pi) - math.pi
        n = max(1, math.ceil(abs(sweep) / math.radians(FILLET_STEP_DEG) - 1e-9))
        return [(x + f * math.cos(a0 + sweep * i / n), y + f * math.sin(a0 + sweep * i / n)) for i in range(n + 1)]

    flank = np.linspace(max(joins, rb), ra, FLANK_POINTS)
    at(inner, b0)
    at(rf, b0)
    here = b0
    for c in _tooth_centres(jaw):
        arc(rf, here, c - turn)
        for p in fillet(c, -1):
            add(p)
        for rho in flank:                      # the leading flank (radially to rb first, if the fillet ends under it)
            at(rho, c - tooth_half_angle(rho))
        arc(ra, c - tooth_half_angle(ra), c + tooth_half_angle(ra))
        for rho in flank[::-1]:                # the trailing flank, back down
            at(rho, c + tooth_half_angle(rho))
        for p in fillet(c, 1)[::-1]:
            add(p)
        here = c + turn
    arc(rf, here, b1)
    at(inner, b1)
    arc(inner, b1, b0)
    pts = np.array(out[:-1] if math.dist(out[-1], out[0]) <= 1e-9 else out)
    pts.setflags(write=False)
    return pts


def sector_profile(jaw: str) -> np.ndarray:
    """The jaw's gear sector as a closed polygon, (n, 2) mm in its mesh x-y plane (the last point joins the first):
    the toothed rim from its inner edge (sector_inner_r, rf - 2 m) out to the tips (gear_radii), over
    sector_bearings_deg(jaw), by increasing bearing. It starts at rf - 2 m on the first bearing and runs out to the
    root; then, per tooth (_tooth_centres), the root arc to it, its fillet (root_fillet), the leading flank at bearing
    centre - tooth_half_angle(rho) for FLANK_POINTS radii rho from the fillet (or the base circle, if it is outside it)
    to the tip, the tip arc, the trailing flank back down, at centre + tooth_half_angle(rho), and its fillet; then the
    root arc to the last bearing, down to rf - 2 m, and the inner arc back. Arcs are sampled every ARC_STEP_DEG at most,
    the fillets every FILLET_STEP_DEG."""
    return _profile(jaw).copy()


def about_z(radius: float, z0: float, z1: float):
    """A solid cylinder of `radius` about a jaw's hinge (its mesh frame's z axis), from z0 to z1, mm."""
    from build123d import Align, Cylinder, Location
    return Cylinder(radius, z1 - z0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Location((0, 0, z0)))


def relieved(jaw: str, solid):
    """solid, less jaw A's peg relief (S19): the full ring under P.TWIN_RELIEF_R about its hinge, from the band's
    servo face (P.TWIN_GEAR_Y) down to P.TWIN_RELIEF_Y (mesh_z). Jaw B's is solid as it is (R5 lets the webs
    differ)."""
    if _jaw(jaw) != JAWS[0]:
        return solid
    z_face, z_floor = mesh_z(P.TWIN_GEAR_Y), mesh_z(P.TWIN_RELIEF_Y)
    return solid - about_z(P.TWIN_RELIEF_R, z_face - 1, z_floor)      # from past the face: no coplanar cut


@functools.cache
def _sector_solid(jaw: str):
    """sector_solid's solid (the cache's own: never handed out)."""
    from build123d import Location, Polyline, extrude, make_face
    z0, z1 = band_mesh_z()
    face = make_face(Polyline(*map(tuple, _profile(jaw)), close=True))
    return relieved(jaw, extrude(face, amount=z1 - z0).solid().moved(Location((0, 0, z0)))).solid()


def sector_solid(jaw: str):
    """The jaw's gear sector, a build123d Solid in its mesh frame (mm): sector_profile extruded over band_mesh_z(),
    with jaw A's peg relief cut from its web (relieved). A copy of the cached solid: moving it in place leaves the
    cache be."""
    return copy.copy(_sector_solid(jaw))


@functools.cache
def _sector_envelope(jaw: str):
    """sector_envelope's solid (the cache's own: never handed out)."""
    p = _profile(jaw)
    q = np.roll(p, -1, axis=0) - p                              # each edge, from its point to the next
    t = np.clip(-np.einsum("ij,ij->i", p, q) / np.einsum("ij,ij->i", q, q), 0.0, 1.0)
    least = float(np.hypot(*(p + t[:, None] * q).T).min())
    z0, z1 = band_mesh_z()
    ring = about_z(float(np.hypot(*p.T).max()), z0, z1) - about_z(least, z0 - 1, z1 + 1)
    return relieved(jaw, ring).solid()


def sector_envelope(jaw: str):
    """The jaw's gear sector revolved a full turn about its hinge, a build123d Solid in its mesh frame (mm): every
    place it reaches at any angle (S20). The ring from the profile's least distance to the hinge (its inner arc's
    chords, just inside rf - 2 m) to its most (a vertex: the tips), over band_mesh_z(), with jaw A's peg relief cut
    from it (relieved). A copy of the cached solid, as sector_solid's."""
    return copy.copy(_sector_envelope(jaw))


@functools.lru_cache(maxsize=4)
def _placed_faces(deg: float) -> tuple:
    """Both jaws' sector profiles as build123d faces in the gripper's x-z plane at gripper angle deg: each profile
    taken into the gripper frame by its mesh frame (mesh_frames), its (x, z)."""
    from build123d import Polyline, make_face
    faces = []
    for jaw, f in mesh_frames(deg).items():
        pts = _profile(jaw) @ f[:3, :2].T + f[:3, 3]
        faces.append(make_face(Polyline(*map(tuple, pts[:, [0, 2]]), close=True)))
    return tuple(faces)


def teeth_overlap_mm2(deg: float) -> float:
    """mm^2: the area the two sectors' profiles share at gripper angle deg (_placed_faces). 0 where the teeth mesh
    without interfering."""
    a, b = _placed_faces(deg)
    return (a & b).area


def teeth_gap_mm(deg: float) -> float:
    """mm: the least distance between the two sectors' profiles at gripper angle deg (_placed_faces): the backlash's
    share on each side, where nothing else comes closer. 0 where they touch or overlap."""
    a, b = _placed_faces(deg)
    return a.distance_to(b)


# --- the jaws' makings: the stock hub, the claw's carrier and its mount, the servo's room (spec G4, K2, R14, S23) ---

MOUNT_OVER = 1.0           # mm: mount_cuts run this far past the faces they open through (no coplanar cut)
KEEPOUT_SIDES = 64         # servo_keepout grows the servo's outline by a polygon of this many sides round the clearance
KEEPOUT_TESS = (0.01, 0.1)  # servo_keepout's tessellation of the servo: linear (mm, its chords' sag) and angular (rad)
KEEPOUT_FINE_DEG = 0.1     # servo_keepout finds the outline's reach this often over the bearings
KEEPOUT_STEP_DEG = 0.5     # and puts a corner of its polygon this often
WEB_OVERLAP = 0.3          # mm: a band web (band_web) runs this far past the sector's inner edge, under its inner arc's
                           # chords, so the two fuse
WEB_ARC_POINTS = 200       # band_web's arcs, as polylines of this many points


def box(x0: float, x1: float, y0: float, y1: float, z0: float, z1: float):
    """A box from (x0, y0, z0) to (x1, y1, z1), mm."""
    from build123d import Box, Location
    return Box(x1 - x0, y1 - y0, z1 - z0).moved(Location(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2)))


def _union(shapes):
    """The fuse of shapes, in order."""
    return functools.reduce(lambda a, b: a + b, shapes)


@functools.cache
def _stock_hub():
    """stock_hub's solid (the cache's own: never handed out)."""
    from cad import arm, mesh_geom
    stock = arm.step_solid(MOVING_MESH)
    bb = stock.bounding_box()
    return stock & about_z(mesh_geom.HORN_SEAT_MM, bb.min.Z - 1, bb.max.Z + 1)


def stock_hub():
    """The stock moving jaw's STEP solid (cad.arm.step_solid(MOVING_MESH), in the jaws' mesh frame) within
    cad.mesh_geom.HORN_SEAT_MM of the hinge: its horn seat on the servo's side, its back pivot and the horn screws'
    holes, which jaw A keeps (spec G4). A copy of the cached solid, as sector_solid's."""
    return copy.copy(_stock_hub())


def claw_screw_length() -> int:
    """The claws' M3 screw length (plan P2, spec K2): the shortest of P.M3_LENGTHS whose screw, its head on the near
    ear's outer face (P.CLAW_MOUNT["ears"][0]), threads at least P.CLAW_THREAD_MIN into the far ear (its tip's z less
    the slot's +z face, P.CLAW_MOUNT["slot"][1]) and whose tip stops at least P.CLAW_THREAD_FLOOR short of the far
    ear's outer face (ears[1]). ValueError naming the stack if no stocked length does both."""
    near, far = P.CLAW_MOUNT["ears"]
    slot_hi = P.CLAW_MOUNT["slot"][1]
    for n in sorted(P.M3_LENGTHS):
        tip = near + n
        if tip - slot_hi >= P.CLAW_THREAD_MIN and far - tip >= P.CLAW_THREAD_FLOOR:
            return n
    raise ValueError(f"no stocked M3 length (M3_LENGTHS {P.M3_LENGTHS}) threads CLAW_THREAD_MIN {P.CLAW_THREAD_MIN:g} "
                     f"into the far ear and stops CLAW_THREAD_FLOOR {P.CLAW_THREAD_FLOOR:g} short of its face: ears "
                     f"{P.CLAW_MOUNT['ears']}, slot {P.CLAW_MOUNT['slot']} (mesh z)")


def claw_bores() -> tuple:
    """The claw's mount's bores along z, each ((x, y), radius, (z0, z1)), mm in a jaw's mesh frame, on each of
    P.CLAW_MOUNT["lines"] in turn (plan P2): the near ear's clearance bore (P.CLAW_CLEAR_R,
    from its outer face, ears[0], to the slot's -z face), then the far ear's tapped bore (P.CLAW_TAP_R, from the slot's
    +z face to 0.5 past the screw's tip, ears[0] + claw_screw_length()), blind: the far ear stays whole past it."""
    near, _ = P.CLAW_MOUNT["ears"]
    lo, hi = P.CLAW_MOUNT["slot"]
    tip = near + claw_screw_length()
    return tuple(bore for x, y in P.CLAW_MOUNT["lines"]
                 for bore in (((x, y), P.CLAW_CLEAR_R, (near, lo)), ((x, y), P.CLAW_TAP_R, (hi, tip + 0.5))))


def carrier_extent() -> tuple[float, float, float, float]:
    """(half-width in x, least y, least z, most z), mm in a jaw's mesh frame: the block that holds the claw's mount
    (P.CLAW_MOUNT, claw_bores), MIN_WALL round its bores across x and below them, and along z between the ears' outer
    faces (P.CLAW_MOUNT["ears"]: the far one fuses with the band arm, band_web). It runs up to P.TWIN_HUB_CUT_Y, where
    the hub takes over."""
    bores = claw_bores()
    half = max(abs(x) + r for (x, _), r, _ in bores) + P.MIN_WALL
    least = min(y - r for (_, y), r, _ in bores) - P.MIN_WALL
    near, far = P.CLAW_MOUNT["ears"]
    return half, least, near, far


@functools.cache
def _mount_cuts():
    """mount_cuts' solid (the cache's own: never handed out)."""
    from build123d import Location
    half, least, _, _ = carrier_extent()
    m, o = P.CLAW_MOUNT, MOUNT_OVER
    faces = {m["ears"][0], *m["slot"]}               # where a bore opens: past these, no coplanar cut
    slot = box(-half - o, half + o, least - o, m["roof"], *m["slot"])
    bores = [about_z(r, z0 - (o if z0 in faces else 0.0), z1 + (o if z1 in faces else 0.0)).moved(Location((x, y, 0)))
             for (x, y), r, (z0, z1) in claw_bores()]
    return _union([slot] + bores)


def mount_cuts():
    """What a jaw's carrier (carrier_extent) loses to the claw's mount, in its mesh frame (P2): the slot of
    P.CLAW_MOUNT along z, from the roof down and out through the carrier's -y face and both its sides (the claw's root
    stands in it P.CLAW_SLOT_CLEAR clear of each ear, seated on the roof), and the bores along z (claw_bores), each
    MOUNT_OVER past the faces it opens through but the tapped bore's blind end. A copy of the cached solid, as
    sector_solid's."""
    return copy.copy(_mount_cuts())


def band_web(jaw: str, r_in: float):
    """The jaw's web in the gear band, in its mesh frame (spec G4, S22): the annulus from r_in about the hinge out to
    the sector's inner edge (sector_inner_r) and WEB_OVERLAP past it, over the sector's bearings (sector_bearings_deg),
    so nothing of the sector's inner rim stands free; and the arm that joins it to the claw's carrier, the carrier's
    width (carrier_extent) from the slot's roof (P.CLAW_MOUNT) up to the hinge's y. Both over band_mesh_z(). Each jaw's
    part takes what it needs out of its middle (its hub's holes, its pin's bore)."""
    from build123d import Location, Polyline, extrude, make_face
    r_out = sector_inner_r() + WEB_OVERLAP
    b = np.radians(np.linspace(*sector_bearings_deg(jaw), WEB_ARC_POINTS))
    web = make_face(Polyline(*zip(r_out * np.cos(b), r_out * np.sin(b)),
                             *zip(r_in * np.cos(b[::-1]), r_in * np.sin(b[::-1])), close=True))
    half, roof = carrier_extent()[0], P.CLAW_MOUNT["roof"]
    arm = make_face(Polyline((-half, roof), (half, roof), (half, 0.0), (-half, 0.0), close=True))
    z0, z1 = band_mesh_z()
    return extrude(web + arm, amount=z1 - z0).moved(Location((0, 0, z0)))


def _polar_reach(ring: np.ndarray, bearings: np.ndarray) -> np.ndarray:
    """mm: how far a convex polygon (ring, counter-clockwise, round the origin) reaches from the origin along each of
    bearings (rad): where each ray leaves it."""
    d = np.c_[np.cos(bearings), np.sin(bearings)]
    a, e = ring, np.roll(ring, -1, axis=0) - ring              # each edge, from its corner to the next
    den = d[:, None, 1] * e[None, :, 0] - d[:, None, 0] * e[None, :, 1]
    with np.errstate(divide="ignore", invalid="ignore"):
        s = (a[None, :, 1] * e[None, :, 0] - a[None, :, 0] * e[None, :, 1]) / den      # along the ray
        u = (d[:, None, 0] * a[None, :, 1] - d[:, None, 1] * a[None, :, 0]) / den      # along the edge
    hit = (s > 0) & (u >= -1e-12) & (u <= 1 + 1e-12)
    return np.where(hit, s, 0.0).max(axis=1)


def swept_reach(ring: np.ndarray, bearings: np.ndarray, travel: tuple[float, float], sign: int) -> np.ndarray:
    """mm: the most a convex polygon (ring, counter-clockwise, round the origin), fixed in the gripper frame and seen
    from a jaw at gripper angle 0, reaches along each of the jaw's bearings (rad) as the jaw turns sign x d about the
    origin for every d in travel (rad, (lo, hi)): a ray of the jaw at bearing b meets the polygon's bearings b + sign
    d, so the span from b + min(sign lo, sign hi) to b + max(...). Along that span the polygon reaches
    (_polar_reach) its most at one of the span's ends or at a corner inside it."""
    lo, hi = sorted(sign * t for t in travel)
    out = np.maximum(_polar_reach(ring, bearings + lo), _polar_reach(ring, bearings + hi))
    for at, r in zip(np.arctan2(ring[:, 1], ring[:, 0]), np.hypot(ring[:, 0], ring[:, 1])):
        out = np.where((at - bearings - lo) % (2 * math.pi) <= hi - lo, np.maximum(out, r), out)
    return out


@functools.cache
def _servo_keepout(jaw: str):
    """servo_keepout's solid (the cache's own: never handed out)."""
    from build123d import Location, Polyline, extrude, make_face
    from scipy.spatial import ConvexHull

    from cad import mesh_geom
    servo = stock_solid(SERVO).moved(location(mesh_frames(0.0)[jaw]).inverse())
    points = np.array([(v.X, v.Y) for v in servo.tessellate(*KEEPOUT_TESS)[0]])
    grow = (P.SERVO_CLEAR + KEEPOUT_TESS[0]) / math.cos(math.pi / KEEPOUT_SIDES)    # the circle's outside polygon
    turn = np.linspace(0.0, 2 * math.pi, KEEPOUT_SIDES, endpoint=False)
    grown = (points[ConvexHull(points).vertices][:, None, :] + grow * np.c_[np.cos(turn), np.sin(turn)]).reshape(-1, 2)
    ring = grown[ConvexHull(grown).vertices]                    # counter-clockwise
    edge = np.roll(ring, -1, axis=0) - ring
    if not np.all(edge[:, 1] * ring[:, 0] - edge[:, 0] * ring[:, 1] > 0):     # the hinge left of every edge
        raise ValueError(f"the servo's outline does not surround {jaw}'s hinge: it has no keep-out")
    fine = np.arange(0.0, 360.0, KEEPOUT_FINE_DEG)
    travel = tuple(math.radians(d) for d in P.TWIN_TRAVEL_DEG)
    reach = swept_reach(ring, np.radians(fine), travel, JAW_SIGN[jaw])
    step = KEEPOUT_STEP_DEG
    corners = np.arange(0.0, 360.0, step)
    # each corner reaches as far as the most within one step either side, over cos(step): the chords between them
    # then stand outside every fine bearing's reach
    most = np.array([reach[np.abs((fine - c + 180.0) % 360.0 - 180.0) <= step + 1e-9].max() for c in corners])
    r = most / math.cos(math.radians(step))
    c = np.radians(corners)
    case = servo - about_z(mesh_geom.HORN_SEAT_MM, -100.0, 100.0)
    z0, z1 = case.bounding_box().min.Z - P.SERVO_CLEAR, band_mesh_z()[0]
    face = make_face(Polyline(*zip(r * np.cos(c), r * np.sin(c)), close=True))
    room = extrude(face, amount=z1 - z0).moved(Location((0, 0, z0)))
    return room - about_z(mesh_geom.HORN_SEAT_MM, z0 - 1, z1 + 1)


def servo_keepout(jaw: str):
    """Where the jaw's stock hub may not reach below its gear band, in its mesh frame (R14): the room the gripper servo
    sweeps through over P.TWIN_TRAVEL_DEG, seen from the jaw as it turns (JAW_SIGN). cad.parts.gripper_jaw_a cuts it
    from jaw A's hub, whose inner thickenings it takes, and not from the carrier, which clears the servo on its own
    over the travel (S24). The servo's outline across the hinge (the convex hull of its STEP's tessellation,
    KEEPOUT_TESS, placed in the jaw's mesh frame at gripper 0) grown by SERVO_CLEAR and the tessellation's sag, swept
    round the hinge over the travel (swept_reach) and taken as a polygon outside it (KEEPOUT_FINE_DEG,
    KEEPOUT_STEP_DEG), from SERVO_CLEAR under the servo's case (outside the pivot) up to the band's servo face
    (band_mesh_z), less the stock pivot (HORN_SEAT_MM about the hinge), which sits on the servo's horn. A copy of the
    cached solid, as sector_solid's.

    It is for a jaw on the servo's shaft: ValueError unless the servo's outline surrounds the jaw's hinge. Jaw B's pin
    is outside the servo, so it has none: its carrier, jaw A's mirrored, clears the servo on its own."""
    return copy.copy(_servo_keepout(_jaw(jaw)))


def band_envelope(solid, pivot_r: float = 0.0):
    """solid's part in the gear band (band_mesh_z), outside pivot_r of the hinge, revolved a full turn about the hinge
    (its mesh frame's z axis): a superset of every place it reaches at any angle (S23), in the same frame. The band is
    cut at the z of solid's flat faces across the hinge; each slab's ring runs from the slab's least distance to the
    hinge out to its bounding box's farthest corner. ValueError if nothing of solid is in the band outside pivot_r."""
    from build123d import Edge, GeomType
    z0, z1 = band_mesh_z()
    bb = solid.bounding_box()
    far = math.hypot(max(abs(bb.min.X), abs(bb.max.X)), max(abs(bb.min.Y), abs(bb.max.Y))) + 1
    part = solid & about_z(far, z0, z1)                         # None, or an empty compound, if they don't meet
    if part is not None and part.solids() and pivot_r > 0:
        part = part - about_z(pivot_r, z0 - 1, z1 + 1)
    if part is None or not part.solids():
        where = f" outside r {pivot_r:g}" if pivot_r > 0 else ""
        raise ValueError(f"nothing of the solid is in the gear band{where}")
    levels = sorted({z0, z1} | {round(f.center().Z, 9) for f in part.faces()
                                if f.geom_type == GeomType.PLANE and abs(abs(f.normal_at().Z) - 1) < 1e-9
                                and z0 < f.center().Z < z1})
    rings = []
    for a, b in zip(levels, levels[1:]):
        piece = part & about_z(far, a, b)
        if piece is None or piece.volume <= 0:
            continue
        least = piece.distance_to(Edge.make_line((0, 0, a - 1), (0, 0, b + 1)))
        pb = piece.bounding_box()
        most = max(math.hypot(x, y) for x in (pb.min.X, pb.max.X) for y in (pb.min.Y, pb.max.Y))
        ring = about_z(most, a, b)
        rings.append(ring - about_z(least, a - 1, b + 1) if least > 0 else ring)
    return _union(rings)


# --- jaw B's pin and swing room, the palm, the parts' files (spec G3, G4, G10, R9, R11) ---

ROOM_STEP_DEG = 0.5        # swing_room puts a corner of its polygon this often round the pin


def pin_axis() -> tuple[np.ndarray, np.ndarray]:
    """(point, direction), mm in the gripper frame: jaw B's pin, the M3 bolt its hub turns on (spec G4): its hinge
    (mesh_frames' jaw B z axis, at x hinge x - 2 P.TWIN_PITCH_R, -21.2, and the hinge's z), from the outer boss's outer
    face (pin_stack), under the bolt's head, along +y toward the servo."""
    f = mesh_frames(0.0)[JAWS[1]]
    if not np.allclose(np.abs(f[:3, 2]), (0.0, 1.0, 0.0), atol=1e-9):
        raise ValueError(f"jaw B's hinge runs along {f[:3, 2]}, not the gripper's y")
    return np.array([f[0, 3], pin_stack()["outer_boss"][0], f[2, 3]]), np.array([0.0, 1.0, 0.0])


def pin_stack() -> dict[str, tuple[float, float]]:
    """The stack along jaw B's pin (R9), each a (low, high) y interval in mm in the gripper frame, from the bolt's head
    in: the outer boss (P.TWIN_BOSS_T, under the head), a washer (M3_WASHER_T), the axial play (P.TWIN_AXIAL_PLAY, on
    the outer side, between the washer and the hub), jaw B's hub (the gear band, band_y()), a washer, and the inner
    boss up to pin_inner_y(), which holds the nyloc in a side-loaded slot (M3_NYLOC_H + FIT_SLIP) between two
    M3_NUT_WALL walls."""
    hub = band_y()
    outer_washer = (hub[0] - P.TWIN_AXIAL_PLAY - P.M3_WASHER_T, hub[0] - P.TWIN_AXIAL_PLAY)
    inner_washer = (hub[1], hub[1] + P.M3_WASHER_T)
    return {"outer_boss": (outer_washer[0] - P.TWIN_BOSS_T, outer_washer[0]), "outer_washer": outer_washer,
            "hub": hub, "inner_washer": inner_washer, "inner_boss": (inner_washer[1], pin_inner_y())}


def pin_grip_mm() -> float:
    """mm: what the pin bolt clamps, from the outer boss's outer face (under its head) to the face of the inner boss's
    nyloc slot that the nut bears on, one M3_NUT_WALL into the boss (pin_stack)."""
    stack = pin_stack()
    return stack["inner_boss"][0] + P.M3_NUT_WALL - stack["outer_boss"][0]


def pin_bolt_length() -> int:
    """The pin bolt's stocked M3 length: the grip (pin_grip_mm) and the nyloc's full height (M3_NYLOC_H) and
    M3_PROTRUDE past it (cad.fasteners.screw_length, which counts a plain nut's M3_NUT_H)."""
    from cad.fasteners import screw_length
    return screw_length(pin_grip_mm() + P.M3_NYLOC_H - P.M3_NUT_H)


def pin_shank():
    """The pin bolt's shank, mm in the gripper frame (ruling S25): an M3_D cylinder pin_bolt_length() long from the
    outer boss's outer face along pin_axis(). Its tip stands past pin_inner_y(), in the palm's end wall."""
    (x, y, z), direction = pin_axis()
    if not np.allclose(direction, (0.0, 1.0, 0.0)):
        raise ValueError(f"jaw B's pin runs along {direction}, not +y")
    return along_y(P.M3_D / 2, x, z, y, y + pin_bolt_length())


def _polar_least(ring: np.ndarray, bearings: np.ndarray) -> np.ndarray:
    """mm: where each ray from the origin along bearings (rad) first enters a convex polygon (ring, counter-clockwise)
    that doesn't hold the origin, inf where it misses it."""
    d = np.c_[np.cos(bearings), np.sin(bearings)]
    a, e = ring, np.roll(ring, -1, axis=0) - ring
    den = d[:, None, 1] * e[None, :, 0] - d[:, None, 0] * e[None, :, 1]
    with np.errstate(divide="ignore", invalid="ignore"):
        s = (a[None, :, 1] * e[None, :, 0] - a[None, :, 0] * e[None, :, 1]) / den
        u = (d[:, None, 0] * a[None, :, 1] - d[:, None, 1] * a[None, :, 0]) / den
    hit = (s > 0) & (u >= -1e-12) & (u <= 1 + 1e-12)
    return np.where(hit, s, np.inf).min(axis=1)


def swept_least(ring: np.ndarray, bearings: np.ndarray, travel: tuple[float, float], sign: int) -> np.ndarray:
    """mm: swept_reach's nearest counterpart. The least a convex polygon (ring, counter-clockwise) that doesn't hold
    the origin comes to the origin along each of bearings (rad) as the jaw turns over travel (rad, (lo, hi)): over the
    polygon's bearings b + sign d, the span from b + min(sign lo, sign hi) to b + max(...) (under half a turn); inf
    where the span misses the polygon. Over that wedge the polygon comes nearest where a span end's ray enters it
    (_polar_least) or at a point of it inside the span nearest the origin: each edge's point nearest the origin."""
    lo, hi = sorted(sign * t for t in travel)
    if hi - lo >= math.pi:
        raise ValueError(f"swept_least sweeps under half a turn, not {math.degrees(hi - lo):g} deg")
    a, e = ring, np.roll(ring, -1, axis=0) - ring
    if np.all(e[:, 1] * a[:, 0] - e[:, 0] * a[:, 1] > 0):        # the origin left of every edge
        raise ValueError("the polygon holds the origin: it has no least reach")
    out = np.minimum(_polar_least(ring, bearings + lo), _polar_least(ring, bearings + hi))
    feet = a + np.clip(-(a * e).sum(axis=1) / (e * e).sum(axis=1), 0.0, 1.0)[:, None] * e
    for at, r in zip(np.arctan2(feet[:, 1], feet[:, 0]), np.hypot(feet[:, 0], feet[:, 1])):
        out = np.where((at - bearings - lo) % (2 * math.pi) <= hi - lo, np.minimum(out, r), out)
    return out


@functools.cache
def _swing_room(jaw: str):
    """swing_room's solid (the cache's own: never handed out)."""
    from build123d import Location, Polyline, extrude, make_face
    half, least, z0, z1 = carrier_extent()
    c = P.SERVO_CLEAR
    x0, x1, y0, y1 = -half - c, half + c, least - c, P.TWIN_HUB_CUT_Y + c
    ring = np.array([(x0, y0), (x1, y0), (x1, y1), (x0, y1)])         # counter-clockwise
    step = math.radians(ROOM_STEP_DEG)
    lo, hi = (math.radians(d) for d in P.TWIN_TRAVEL_DEG)
    corners = np.radians(np.arange(0.0, 360.0, ROOM_STEP_DEG))
    # over one step either side of each corner: the travel widened by a step at each end
    sign = -JAW_SIGN[jaw]          # the jaw turns by JAW_SIGN d: a ray of the palm at b meets the carrier's b - that
    most = swept_reach(ring, corners, (lo - step, hi + step), sign)
    near = swept_least(ring, corners, (lo - step, hi + step), sign)
    on = np.isfinite(near)
    starts = np.flatnonzero(on & ~np.roll(on, 1))
    if len(starts) != 1:
        raise ValueError(f"{jaw}'s carrier sweeps {len(starts)} runs of bearings round its hinge, not one")
    k = np.roll(np.arange(len(corners)), -starts[0])[:int(on.sum())]
    outer = [(r * math.cos(b), r * math.sin(b)) for r, b in zip(most[k] / math.cos(step), corners[k])]
    inner = [(r * math.cos(b), r * math.sin(b)) for r, b in zip(near[k], corners[k])]
    face = make_face(Polyline(*outer, *inner[::-1], close=True))
    return extrude(face, amount=z1 - z0 + 2 * c).moved(Location((0, 0, z0 - c)))


def swing_room(jaw: str):
    """The room a jaw's claw carrier (carrier_extent, up to P.TWIN_HUB_CUT_Y) sweeps through round its hinge over
    P.TWIN_TRAVEL_DEG, grown by SERVO_CLEAR, in the jaw's mesh frame at gripper 0 (spec G3): what the palm leaves jaw B.
    A polygon: a corner every ROOM_STEP_DEG round the hinge, at the most the grown carrier reaches over one step either
    side (swept_reach) over cos ROOM_STEP_DEG, so its chords stand outside, and back at the least it comes
    (swept_least), whose chords stand inside; over the carrier's z grown by SERVO_CLEAR. A copy of the cached solid, as
    sector_solid's."""
    return copy.copy(_swing_room(_jaw(jaw)))


def parts() -> dict:
    """The gripper's four printed parts (cad.part.BuiltPart), by mesh name (so101.TWIN_MESHES): the palm, the two jaws
    and the claw (one part, printed twice: P.TWIN_CLAW_POSES), each in its mesh frame (mm)."""
    import importlib
    return {name: importlib.import_module(f"cad.parts.{name}").build() for name in so101.TWIN_MESHES}


def metres(shape):
    """shape scaled from mm to m about the origin, its placement included (build123d's scale drops a shape's
    Location)."""
    from build123d import Shape
    from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
    from OCP.gp import gp_Pnt, gp_Trsf
    t = gp_Trsf()
    t.SetScale(gp_Pnt(0.0, 0.0, 0.0), 0.001)
    return Shape.cast(BRepBuilderAPI_Transform(shape.wrapped, t, True).Shape())


def write_assets() -> list[Path]:
    """Write so101.ASSETS_DIR / f"{name}.stl" for each of parts(), in m in its mesh frame (as the official meshes): the
    solid over 1000, meshed at cad.urdf.VISUAL_TOL, the linear deflection over 1000 too."""
    from cad import urdf
    so101.ASSETS_DIR.mkdir(parents=True, exist_ok=True)
    tol = (urdf.VISUAL_TOL[0] / 1000, urdf.VISUAL_TOL[1])
    out = []
    for name, part in parts().items():
        path = so101.ASSETS_DIR / f"{name}.stl"
        urdf.write_stl([metres(part.solid)], path, tol)
        out.append(path)
    return out


def main(argv: Sequence[str] | None = None) -> int:
    """`python -m cad.twin_jaw`: build the gripper's parts from the official STEPs and write their STLs
    (write_assets), naming each. Without the STEPs, say what's missing and how to fetch it (arm.official_steps_missing)
    and return 1."""
    import argparse

    from cad import arm
    argparse.ArgumentParser(prog="python -m cad.twin_jaw", description=main.__doc__).parse_args(argv)
    if not so101.official_steps_present():
        print(arm.official_steps_missing())
        return 1
    for path in write_assets():
        print(path)
    return 0


# --- the range, the finger gaps and the pick opening (spec G5, R14) ---

@functools.cache
def _built() -> dict:
    """parts(), built once: the solids whose tessellations gripper_tris keeps."""
    return parts()


@functools.cache
def _meshes() -> dict:
    """The tessellations (n, 3, 3), mm, each in its own frame, cached: "servo" (gripper frame), "palm" (gripper frame,
    the palm's solid placed at palm_location), "gripper_jaw_a" and "gripper_jaw_b" (mesh frames), CLAW (the claw's own
    frame, jaw A's mesh frame: cad.claw.points' tessellation)."""
    from cad.mesh_geom import _mesh_of
    out = {"servo": _mesh_of(_stock_solid(SERVO)), "palm": _mesh_of(_built()["gripper_palm"].solid, palm_location()),
           CLAW: _mesh_of(_built()[CLAW].solid)}
    out.update({jaw: _mesh_of(_built()[jaw].solid) for jaw in JAWS})
    return out


def _moved(tris: np.ndarray, t: np.ndarray) -> np.ndarray:
    """Triangles (n, 3, 3) moved by the 4x4 transform t."""
    return tris @ t[:3, :3].T + t[:3, 3]


def _claw_pose(jaw: str) -> np.ndarray:
    """The jaw's claw's pose in its mesh frame (4x4, mm): P.TWIN_CLAW_POSES' one entry (plan P1)."""
    ((pos, quat),) = P.TWIN_CLAW_POSES[_jaw(jaw)]
    return shared._pose(np.asarray(pos, dtype=float), quat)


def _claw_frames(deg: float) -> dict[str, list[np.ndarray]]:
    """Jaw part -> its claw's frame in the gripper frame (4x4, mm) at gripper angle deg, in a list of one: the jaw's
    mesh frame (mesh_frames) composed with the claw's pose on it (P.TWIN_CLAW_POSES)."""
    frames = mesh_frames(deg)
    return {jaw: [frames[jaw] @ _claw_pose(jaw)] for jaw in JAWS}


def gripper_tris(deg: float) -> dict[str, list[np.ndarray]]:
    """The gripper's meshes at gripper angle deg, triangles (n, 3, 3) in the gripper frame, mm: "palm" is the gripper
    STS3215 then the palm; "gripper_jaw_a" and "gripper_jaw_b" are the jaw, then its claw. The tessellations are cached
    (0.05 mm, as cad.mesh_geom's); only the placement changes."""
    mesh = _meshes()
    frames, claws = mesh_frames(deg), _claw_frames(deg)
    out = {"palm": [mesh["servo"], mesh["palm"]]}
    for jaw in JAWS:
        out[jaw] = [_moved(mesh[jaw], frames[jaw])] + [_moved(mesh[CLAW], t) for t in claws[jaw]]
    return out


def _fingers(deg: float) -> tuple[list[np.ndarray], list[np.ndarray]]:
    """(jaw A's claw, jaw B's) at deg, each a list of one: the gripper_tris lists without the jaw."""
    t = gripper_tris(deg)
    return t[JAWS[0]][1:], t[JAWS[1]][1:]


SMALL_R_MM = 2.0           # _touch: a facet whose circumradius is over this is "big" and paired by its box, not its centroid
PAIR_CHUNK = 2000          # _touch tests this many facets' boxes at once against the other mesh's


def _boxes_meet(lo_a, hi_a, lo_b, hi_b, rows: np.ndarray, cols: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """The (row, col) facet pairs, rows of mesh a against cols of mesh b, whose boxes meet, in chunks."""
    out_r, out_c = [], []
    for k in range(0, len(rows), PAIR_CHUNK):
        r = rows[k:k + PAIR_CHUNK]
        ok = ((lo_a[r, None] <= hi_b[None, cols]) & (hi_a[r, None] >= lo_b[None, cols])).all(2)
        i, j = np.nonzero(ok)
        out_r.append(r[i])
        out_c.append(cols[j])
    return np.concatenate(out_r), np.concatenate(out_c)


def _touch(a: np.ndarray, b: np.ndarray, gap: float = 0.0) -> bool:
    """Whether two triangle meshes (n, 3, 3) touch or cross: cad.mesh_geom.mesh_distance(a, b) == 0, but quicker on the
    servo's and palm's tens of thousands of facets, and as exact. With a gap (mm), whether they come nearer than it:
    mesh_distance(a, b) < gap (or touch). Facets that near lie inside the overlap of the meshes' boxes grown by the gap,
    so each mesh is first cut to the facets whose boxes, grown so, meet the other's (a few rounds, the boxes
    shrinking). Then such a pair of facets has its centroids within the sum of their circumradii (centroid to farthest
    corner) and the gap: the small facets (SMALL_R_MM) are paired by a cKDTree search of their centroids at twice that
    radius plus the gap, then cut to those pairs' own sums; a big facet is paired with every facet of the other mesh
    whose box, grown by the gap, meets its own. The pairs left are measured with cad.mesh_geom._tri_distance, 0 where
    they touch."""
    from scipy.spatial import cKDTree

    from cad.mesh_geom import _tri_distance
    for _ in range(4):
        lo_a, hi_a, lo_b, hi_b = a.min(1), a.max(1), b.min(1), b.max(1)
        a = a[((lo_a <= hi_b.max(0) + gap) & (hi_a >= lo_b.min(0) - gap)).all(1)]
        b = b[((lo_b <= hi_a.max(0) + gap) & (hi_b >= lo_a.min(0) - gap)).all(1)] if len(a) else b[:0]
        if not len(a) or not len(b):
            return False
    lo_a, hi_a, lo_b, hi_b = a.min(1), a.max(1), b.min(1), b.max(1)
    ca, cb = a.mean(1), b.mean(1)
    ra, rb = np.linalg.norm(a - ca[:, None], axis=2).max(1), np.linalg.norm(b - cb[:, None], axis=2).max(1)
    sa, sb = np.flatnonzero(ra <= SMALL_R_MM), np.flatnonzero(rb <= SMALL_R_MM)
    ba, bb = np.flatnonzero(ra > SMALL_R_MM), np.flatnonzero(rb > SMALL_R_MM)
    pa, pb = [], []
    if len(sa) and len(sb):
        near = cKDTree(ca[sa]).sparse_distance_matrix(cKDTree(cb[sb]), 2 * SMALL_R_MM + gap, output_type="ndarray")
        i, j = sa[near["i"]], sb[near["j"]]
        keep = near["v"] <= ra[i] + rb[j] + gap
        pa.append(i[keep])
        pb.append(j[keep])
    for rows, cols in ((ba, np.arange(len(b))), (sa, bb)):
        if len(rows) and len(cols):
            i, j = _boxes_meet(lo_a - gap, hi_a + gap, lo_b, hi_b, rows, cols)
            pa.append(i)
            pb.append(j)
    if not pa:
        return False
    pa, pb = np.concatenate(pa), np.concatenate(pb)
    meet = ((lo_a[pa] <= hi_b[pb] + gap) & (hi_a[pa] >= lo_b[pb] - gap)).all(1)
    pa, pb = pa[meet], pb[meet]
    for k in range(0, len(pa), 200_000):
        d = _tri_distance(a[pa[k:k + 200_000]], b[pb[k:k + 200_000]])
        if np.isnan(d).any():
            raise ValueError("_touch: a facet pair's distance came out NaN")
        if ((d < gap) | (d == 0.0)).any():
            return True
    return False


def finger_gap_mm(deg: float) -> float:
    """mm: the least mesh_distance (cad.mesh_geom) from jaw A's claw to jaw B's at gripper angle deg: 0 where they touch
    or cross."""
    from cad.mesh_geom import mesh_distance
    a, b = _fingers(deg)
    return min(mesh_distance(x, y) for x in a for y in b)


@functools.cache
def _band_pieces(jaw: str) -> tuple[np.ndarray, np.ndarray]:
    """The jaw with its claw (triangles, its mesh frame) cut to the parts outside the gear band (band_mesh_z(): the band
    is fixed in the jaws' mesh z at every angle): the part below it and the part above, each cut once."""
    from cad.mesh_geom import _clip_z
    mesh = _meshes()
    whole = np.vstack([mesh[jaw], _moved(mesh[CLAW], _claw_pose(jaw))])
    low, high = band_mesh_z()
    return _clip_z(whole, -1e9, low), _clip_z(whole, high, 1e9)


def _outside_band(jaw: str, deg: float) -> np.ndarray:
    """The jaw's parts outside the gear band, placed at gripper angle deg (gripper frame)."""
    frame = mesh_frames(deg)[jaw]
    return np.vstack([_moved(piece, frame) for piece in _band_pieces(jaw)])


@functools.cache
def jaw_clash(deg: float) -> str:
    """What touches at gripper angle deg (mesh_distance 0, R14): '' when clear. Either jaw with its claw against the
    "palm" (the STS3215 and the palm): jaw A's facets within mesh_geom.HORN_SEAT_MM of its hinge sit on the servo's
    horn at every angle and are left out of the pair against the servo; and jaw A, with its claw, against jaw B outside
    the gear band (the teeth are G2's: teeth_overlap_mm2). Names the first pair found, 'jaw A claw against the palm'
    style."""
    from cad.mesh_geom import HORN_SEAT_MM
    tris = gripper_tris(deg)
    jaw_a = _meshes()[JAWS[0]]
    seat = np.linalg.norm(jaw_a[:, :, :2], axis=2).min(axis=1) >= HORN_SEAT_MM      # in the mesh frame: hinge on z
    names = {JAWS[0]: "jaw A", JAWS[1]: "jaw B"}
    for jaw in JAWS:
        for k, mine in enumerate(tris[jaw]):
            for part, theirs in zip(("servo", "palm"), tris["palm"]):
                use = mine[seat] if jaw == JAWS[0] and k == 0 and part == "servo" else mine
                if len(use) and _touch(use, theirs):
                    return f"{names[jaw]}{'' if k == 0 else ' claw'} against the {part}"
    a, b = (_outside_band(jaw, deg) for jaw in JAWS)
    if len(a) and len(b) and _touch(a, b):
        return "jaw A against jaw B"
    return ""


def gripper_range_deg() -> tuple[float, float]:
    """The gripper joint's (closed, open) range in degrees, measured by the Fin-Ray gripper's rule (spec F3), on the
    twin jaws. Closed: the angle where the finger_gap_mm first reaches 0, bisected on the mesh_geom.RANGE_STEP_DEG grid,
    the first angle on the clear side. Open: mesh_geom.OPEN_DEG, unless jaw_clash finds something touching at a whole
    degree from 0 to OPEN_DEG: then the last clear whole degree before the first."""
    from cad import mesh_geom
    lo, hi = mesh_geom.SEARCH_DEG
    k_touch, k_clear = round(lo / mesh_geom.RANGE_STEP_DEG), round(hi / mesh_geom.RANGE_STEP_DEG)
    if finger_gap_mm(k_touch * mesh_geom.RANGE_STEP_DEG) > 0 or finger_gap_mm(k_clear * mesh_geom.RANGE_STEP_DEG) == 0:
        raise ValueError(f"the claws don't first touch between {lo} and {hi} deg")
    while k_clear - k_touch > 1:
        mid = (k_touch + k_clear) // 2
        if finger_gap_mm(mid * mesh_geom.RANGE_STEP_DEG) == 0:
            k_touch = mid
        else:
            k_clear = mid
    closed = round(k_clear * mesh_geom.RANGE_STEP_DEG, 1)
    open_ = mesh_geom.OPEN_DEG
    for whole in range(0, int(mesh_geom.OPEN_DEG) + 1):     # whole degrees up from 0 (not assumed monotonic): the first clash
        if jaw_clash(float(whole)):
            open_ = float(whole - 1)
            break
    return closed, open_


def tip_z_mm() -> float:
    """mm: the claws' lowest z in the gripper frame at gripper 0 (both jaws'; they are mirror images): cad.claw.tip_z_mm's
    on jaw A's."""
    return min(float(t[:, :, 2].min()) for claws in _fingers(0.0) for t in claws)


def _tip_point(deg: float, jaw: str) -> np.ndarray:
    """The jaw's finger's tip point in the gripper frame: its claw's (cad.claw.tip_point: the claw's farthest point from
    the hinge, at its mid-width, so jaw B's turned claw has it at the mirror image), placed at the claw's pose
    (_claw_frames)."""
    return (_claw_frames(deg)[_jaw(jaw)][0] @ np.append(claw.tip_point(), 1.0))[:3]


def jaw_gaps_mm(deg: float, back: float) -> tuple[float, float]:
    """(the tip gap, the slab gap) at gripper angle deg, mm. The tip gap: the distance between the fingers' tip points
    (_tip_point). The slab gap: the shortest distance between jaw A's claw and jaw B's within SLAB_HALF_MM either side
    of `back` mm up (+z) from tip_z_mm(), the claws' facets clipped to that slab (mesh_geom._clip_z) then
    mesh_distance; math.inf where a finger has nothing in the slab (the opened finger has swung out of it)."""
    from cad.mesh_geom import SLAB_HALF_MM, _clip_z, mesh_distance
    tip_gap = float(np.linalg.norm(_tip_point(deg, JAWS[0]) - _tip_point(deg, JAWS[1])))
    z = tip_z_mm() + back
    cut = [[c for c in (_clip_z(t, z - SLAB_HALF_MM, z + SLAB_HALF_MM) for t in group) if len(c)]
           for group in _fingers(deg)]
    return tip_gap, (math.inf if not all(cut) else min(mesh_distance(x, y) for x in cut[0] for y in cut[1]))


def pick_open_deg() -> float:
    """The scripted pick's opening (hexapod.arm.PICK_OPEN; spec F8, R24, G5), deg: the Fin-Ray gripper's rule (spec F8)
    on the twin jaws: the smallest whole degree, up from the closed end of P.TWIN_GRIPPER_RANGE_DEG, at which
    jaw_gaps_mm's slab gap, sampled every mesh_geom.PICK_DEPTH_STEP_MM from P.CLAW_GRIP_DEPTH back from the tip
    and at the item's top level, is at least E + 2 PICK_JAW_MARGIN at every sample (E the item's largest extent along
    the closing axis over hexapod.arm.pick_targets()). ValueError if a target has no IK, if the first such degree
    qualifies only because a finger has left the whole span (every gap inf), or if none does up to the open end."""
    from cad.mesh_geom import PICK_DEPTH_STEP_MM
    extents, tops = [], []
    for target in shared.pick_targets():
        ik = shared.grasp_ik(target)
        if not ik.ok:
            raise ValueError(f"no IK for the pick at {np.round(target * 1000, 1)} mm")
        extents.append(shared.item_extent_along_closing(ik.q))
        rise = -float(shared.tool_transform(ik.q)[2, 0])        # mm up per mm back along the approach axis
        tops.append(P.ARM_ITEM_SIZE[2] / 2 / rise)
    need = (max(extents) + 2 * shared.PICK_JAW_MARGIN) * 1000
    top = P.CLAW_GRIP_DEPTH + max(tops)
    depths = np.append(np.arange(P.CLAW_GRIP_DEPTH, top, PICK_DEPTH_STEP_MM), top)
    closed, open_ = P.TWIN_GRIPPER_RANGE_DEG
    for deg in range(math.ceil(closed), math.floor(open_) + 1):
        gaps = []
        for depth in depths[::-1]:            # the deepest first: the gap narrows toward the fingers' roots
            gaps.append(jaw_gaps_mm(float(deg), float(depth))[1])
            if gaps[-1] < need:
                break
        else:
            if math.isinf(min(gaps)):
                raise ValueError(f"at {deg} deg a finger has left the span from the tool point's level up to the item's "
                                 f"top ({P.CLAW_GRIP_DEPTH:g} to {top:.2f} mm back from the tip) before its gap "
                                 f"reached {need:.2f} mm")
            return float(deg)
    raise ValueError(f"the fingers never open {need:.2f} mm apart from the tool point's level up to the item's top "
                     f"by the open end, {open_:g} deg")


# --- the wrist roll's window (rulings S30, S31) ---

WRIST = "wrist"                          # the gripper's parent link: the wrist-roll STS3215 and the wrist bracket
WRIST_SERVO = "sts3215_03a_no_horn_v1"   # the wrist-roll STS3215's mesh on WRIST: its shaft stands in the palm's horn
                                         # seat


@functools.cache
def _wrist_meshes() -> dict[str, np.ndarray]:
    """The wrist link's solids (cad.arm._placed: the wrist-roll STS3215's STEP and the bracket's), tessellated as
    _meshes' (0.05 mm), by label, in the gripper frame at wrist roll 0 (mm)."""
    from cad import arm
    from cad.mesh_geom import _mesh_of
    return {label: _moved(_mesh_of(solid), _wrist_frame(0.0)) for label, solid in arm._placed(_official(WRIST))}


def _wrist_frame(roll: float) -> np.ndarray:
    """The wrist frame in the gripper frame (4x4, mm) at wrist roll `roll` deg: the inverse of the gripper's pose on the
    wrist, its official pos and quat turned about its joint's axis (the gripper frame's z, through its origin)."""
    g = _official(GRIPPER)
    return np.linalg.inv(shared._pose(np.asarray(g.pos) * 1000, g.quat) @ shared._turn(g.axis, math.radians(roll)))


def _wrist_at(roll: float) -> dict[str, np.ndarray]:
    """_wrist_meshes at wrist roll `roll` deg (gripper frame, mm): the roll turns the wrist by -roll about the
    gripper frame's z."""
    turn = shared._turn(_official(GRIPPER).axis, -math.radians(roll))
    return {label: _moved(tris, turn) for label, tris in _wrist_meshes().items()}


def grip_degs() -> list[float]:
    """The gripper angles the wrist-roll window is checked at, deg: the closed end of P.TWIN_GRIPPER_RANGE_DEG, every
    whole degree inside it, and the open end (R14's whole degrees, with the range's ends)."""
    closed, open_ = P.TWIN_GRIPPER_RANGE_DEG
    inside = [float(d) for d in range(math.ceil(closed), math.floor(open_) + 1) if closed < d < open_]
    return [closed] + inside + [open_]


def wrist_clash(roll: float, degs: Sequence[float], gap: float = P.TWIN_WRIST_CLEAR) -> str:
    """What comes too near the wrist at wrist roll `roll` (deg) and any gripper angle in degs (rulings S30, S31): ''
    when nothing does.
    - The gripper link's parts (gripper_tris' "palm" list: the gripper STS3215, then the palm) touching the wrist
      link's meshes (_wrist_at). The wrist-roll STS3215's shaft stands in the palm's horn seat at every roll, so its
      facets within cad.mesh_geom.HORN_SEAT_MM of the roll axis are left out of these pairs (as jaw_clash leaves jaw
      A's seat out against the gripper's servo).
    - Each jaw link's meshes (the jaw, then its claw) nearer the wrist link's than gap (_touch's; by default
      P.TWIN_WRIST_CLEAR). The wrist's lowest point bounds the search: the jaw's facets wholly below it by more than
      the gap are cut.
    Names the first found, "jaw A claw within 1 mm of wrist_roll_pitch_so101_v2 at gripper -4.5" style."""
    from cad.mesh_geom import HORN_SEAT_MM
    wrist = _wrist_at(roll)
    for label, theirs in wrist.items():
        if label.startswith(WRIST_SERVO):
            theirs = theirs[np.linalg.norm(theirs[:, :, :2], axis=2).min(axis=1) >= HORN_SEAT_MM]
        for part, mine in zip(("gripper servo", "palm"), gripper_tris(0.0)["palm"]):
            if len(theirs) and _touch(mine, theirs):
                return f"the {part} against {label}"
    floor = min(float(t[:, :, 2].min()) for t in wrist.values()) - gap
    names = {JAWS[0]: "jaw A", JAWS[1]: "jaw B"}
    for deg in degs:
        tris = gripper_tris(deg)
        for jaw in JAWS:
            for k, mine in enumerate(tris[jaw]):
                mine = mine[mine[:, :, 2].max(axis=1) >= floor]
                for label, theirs in wrist.items():
                    if len(mine) and _touch(mine, theirs, gap):
                        part = names[jaw] if k == 0 else f"{names[jaw]} claw"
                        return f"{part} within {gap:g} mm of {label} at gripper {deg:g}"
    return ""


def wrist_roll_range_deg() -> tuple[float, float]:
    """The wrist roll's window (P.TWIN_WRIST_ROLL_DEG; ruling S31), deg: the widest whole-degree interval about 0,
    inside the official wrist_roll range, at every degree of which wrist_clash finds nothing at grip_degs(). It walks
    out from 0 a whole degree at a time each way and stops at the first degree that clashes (nothing past it is
    assumed), or at the official range's last whole degree. ValueError if 0 itself clashes."""
    lo, hi = (math.degrees(v) for v in _official(GRIPPER).range_rad)
    degs = grip_degs()
    if found := wrist_clash(0.0, degs):
        raise ValueError(f"at wrist roll 0: {found}")
    out = []
    for sign, end in ((-1, math.ceil(lo)), (1, math.floor(hi))):
        last = 0
        for whole in range(sign, end + sign, sign):
            if wrist_clash(float(whole), degs):
                break
            last = whole
        out.append(float(last))
    return out[0], out[1]


WRIST_REACH_MM = 5.0       # mm: wrist_clearance_mm is exact up to this (it measures only the facets that near in z)


def wrist_clearance_mm(roll: float, deg: float) -> float:
    """mm: the least mesh_distance (cad.mesh_geom) from either jaw link's meshes (the jaw and its claw) to the wrist
    link's at wrist roll `roll` and gripper angle `deg` (deg): 0 where they touch. Exact up to WRIST_REACH_MM: each
    side's facets more than that below the wrist's lowest point, or above the jaws' highest, are cut first (a pair that
    near has a facet in both slabs); past it the result is some distance over WRIST_REACH_MM, inf if nothing is left."""
    from cad.mesh_geom import mesh_distance
    tris, wrist = gripper_tris(deg), _wrist_at(roll)
    jaws = [t for jaw in JAWS for t in tris[jaw]]
    floor = min(float(t[:, :, 2].min()) for t in wrist.values()) - WRIST_REACH_MM
    top = max(float(t[:, :, 2].max()) for t in jaws) + WRIST_REACH_MM
    mine = [t[t[:, :, 2].max(axis=1) >= floor] for t in jaws]
    theirs = [t[t[:, :, 2].min(axis=1) <= top] for t in wrist.values()]
    return min((mesh_distance(a, b) for a in mine for b in theirs if len(a) and len(b)), default=math.inf)


# --- the hold (spec G6, R7) ---

@functools.cache
def _sim_model():
    """The compiled sim model with the arm and an item (hexapod.model_builder.load_model)."""
    from hexapod.model_builder import load_model
    return load_model(RobotConfig(arm_item=SIM_ITEM_AT))


def _gripper_links() -> tuple[str, ...]:
    """The gripper's links: the tool point's (the palm's) and every link below it (the jaws')."""
    names = [so101.site(shared.TOOL_SITE)[0]]
    for link in so101.links():               # parents come first
        if link.parent in names:
            names.append(link.name)
    return tuple(names)


def _sim_id(m, kind: str, name: str) -> int:
    """The sim model m's id of its `kind` (a mujoco.mjtObj name: "geom", "body", "actuator") called `name`.
    ValueError if it has none (mj_name2id's -1)."""
    import mujoco
    got = mujoco.mj_name2id(m, getattr(mujoco.mjtObj, f"mjOBJ_{kind.upper()}"), name)
    if got < 0:
        raise ValueError(f"the sim model has no {kind} {name!r}")
    return got


def item_friction() -> float:
    """The sliding friction of an item-finger contact in the sim (R7): over the gripper links' geoms that can touch
    the item (their contype and conaffinity), the least of what MuJoCo gives the pair: the higher-priority geom's
    friction, or at equal priority the larger of the two. ValueError naming the item's geom or a gripper link's body
    if the sim has none."""
    m = _sim_model()
    item = _sim_id(m, "geom", "item")
    bodies = {_sim_id(m, "body", SIM_PREFIX + name) for name in _gripper_links()}
    out = []
    for g in range(m.ngeom):
        if m.geom_bodyid[g] not in bodies:
            continue
        if not (m.geom_contype[g] & m.geom_conaffinity[item] or m.geom_contype[item] & m.geom_conaffinity[g]):
            continue
        if m.geom_priority[g] != m.geom_priority[item]:
            out.append(m.geom_friction[g if m.geom_priority[g] > m.geom_priority[item] else item][0])
        else:
            out.append(max(m.geom_friction[item][0], m.geom_friction[g][0]))
    if not out:
        raise ValueError("no geom of the gripper's links can touch the item in the sim")
    return float(min(out))


def gripper_torque_cap() -> float:
    """N m, the sim's gripper actuator's force limit (its forcerange's upper end)."""
    m = _sim_model()
    a = _sim_id(m, "actuator", SIM_PREFIX + GRIPPER_JOINT)
    if not m.actuator_forcelimited[a]:
        raise ValueError(f"the sim's {SIM_PREFIX + GRIPPER_JOINT} actuator has no force limit")
    return float(m.actuator_forcerange[a][1])


def hold_lever_mm() -> float:
    """The hold's lever, mm (R7, K5): jaw A's claw's farthest point from the jaw's hinge axis (the jaw mesh frame's z
    axis), cad.claw.lever_mm (its tessellation's, plan P3)."""
    return claw.lever_mm()


def hold_margin() -> float:
    """How many times over the squeeze holds the item (spec G6): mu tau / (L m g), mu item_friction(), tau
    gripper_torque_cap() (N m), L P.TWIN_HOLD_LEVER (m), m P.ARM_ITEM_MASS_G (kg), g hexapod.arm.GRAVITY. The 1:1 gears
    split the servo's torque, so each finger squeezes with tau / 2 / L, and friction acts on both sides."""
    weight = P.ARM_ITEM_MASS_G / 1000 * shared.GRAVITY
    return item_friction() * gripper_torque_cap() / (P.TWIN_HOLD_LEVER / 1000 * weight)


# --- the collision boxes and the tool point (spec G8, G9) ---

def _vertices(tris: np.ndarray, t: np.ndarray | None = None) -> np.ndarray:
    """A tessellation's (n, 3, 3) distinct vertices (k, 3), moved by the 4x4 transform t (None: not moved)."""
    v = np.unique(tris.reshape(-1, 3), axis=0)
    return v if t is None else v @ t[:3, :3].T + t[:3, 3]


def _crest_axes() -> np.ndarray:
    """The finger box's axes in the claw's own frame (3x3, as columns; plan P4): the best-fit plane through the ridge
    crests (cad.claw.crest_points; its normal their centred points' least singular vector) gives them: along the crests'
    line in that plane, square to the hinge and pointing down the claw, base to tip (mesh -y); the hinge (mesh z, in
    the plane: the crests run along it); their cross product, the plane's normal. ValueError if the crests stand more
    than P.CLAW_CREST_FLAT off their plane (the box's face would not lie on them)."""
    crests = claw.crest_points()
    centred = crests - crests.mean(axis=0)
    normal = np.linalg.svd(centred)[2][-1]
    off = float(np.abs(centred @ normal).max())
    if off > P.CLAW_CREST_FLAT:
        raise ValueError(f"the claw's crests stand {off:.3f} mm off their plane, over CLAW_CREST_FLAT {P.CLAW_CREST_FLAT}")
    hinge = np.array([0.0, 0.0, 1.0])
    hinge = hinge - (hinge @ normal) * normal
    hinge /= np.linalg.norm(hinge)
    along = np.cross(hinge, normal)
    along *= -np.sign(along[1])                     # base to tip: toward mesh -y
    return np.column_stack([along, hinge, np.cross(along, hinge)])


def _finger(jaw: str) -> tuple[np.ndarray, np.ndarray]:
    """The jaw's finger in its link's frame (mm): its claw's vertices (n, 3; _meshes' claw at _jaw_mesh_pose() @ its
    pose, P.TWIN_CLAW_POSES) and its box's axes (3x3, as columns; plan P4): the crests' plane's (_crest_axes), turned by
    the claw's rotation in the link. The box over the claw in those axes then has its inner face on the crests' plane,
    touching the innermost crest (nothing of the claw stands past its face toward the other)."""
    t = _jaw_mesh_pose() @ _claw_pose(jaw)
    return _vertices(_meshes()[CLAW], t), t[:3, :3] @ _crest_axes()


def fit_collision() -> dict[str, tuple[tuple, ...]]:
    """The twin gripper's three links' collision boxes (P.TWIN_COLLISION, in P.ARM_COLLISION's form; spec G9), mm in
    each link's frame, fitted to the parts as built (parts(), tessellated: _meshes), not to their STLs:
    - GRIPPER: the STS3215's box as it is (P.ARM_COLLISION's, the stock fit), then the palm's bounding box, square to
      the link (the palm at palm_location);
    - MOVING and so101.JAW_B: the jaw's bounding box, square to the link (the jaw at its mesh pose there,
      _jaw_mesh_pose), then its finger (_finger): one box over its claw, turned to lie along its ridged face (plan P4,
      K7), as the Fin-Ray gripper's fit (spec F6), so its inner face, toward the mirror plane, is the crests' plane.
    cad.mesh_geom._box rounds each box: its centre to 0.1 mm, its half sizes up to the 0.1 that still covers."""
    from cad.mesh_geom import _box
    mesh, pose = _meshes(), _jaw_mesh_pose()
    out = {GRIPPER: (P.ARM_COLLISION[GRIPPER][0], _box(_vertices(mesh["palm"]), np.eye(3)))}
    for jaw in JAWS:
        out[JAW_LINK[jaw]] = (_box(_vertices(mesh[jaw], pose), np.eye(3)), _box(*_finger(jaw)))
    return out


def tool_pos_mm(grip_depth: float) -> tuple[float, float, float]:
    """The tool point (spec G8, K3; P.TWIN_TOOL_POS), mm in the gripper frame, at gripper 0: on the mirror plane
    (mirror_x()), midway across the claws (the middle of both claws' y extent: they mirror about x only, so they share
    it) and grip_depth back from the fingertips (tip_z_mm()) along the approach axis, the gripper's -z."""
    ys = np.concatenate([t[:, :, 1].ravel() for claws in _fingers(0.0) for t in claws])
    return mirror_x() + 0.0, float(ys.min() + ys.max()) / 2 + 0.0, tip_z_mm() + grip_depth + 0.0


def _box_corners(prim: tuple) -> np.ndarray:
    """A P.ARM_COLLISION box's 8 corners (8, 3), mm in its link's frame."""
    _, half, centre, quat = prim
    signs = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
    return np.asarray(centre, dtype=float) + (signs * np.asarray(half, dtype=float)) @ shared._quat_matrix(quat).T


def tip_clearance_mm() -> float:
    """How far the lower fingertip clears the ground at the pick, mm (spec F4's rule on the twin fingers, spec G8, K3:
    P.ARM_TIP_CLEAR): the lowest point of both jaws' fingers, their claws' points (cad.claw.points, at _jaw_mesh_pose()
    and P.TWIN_CLAW_POSES in each jaw's link) and each jaw link's finger box (P.ARM_COLLISION's last
    entry: the sim's contact shape), over every cad.arm.pick_poses() pose, at the pose's own gripper angle (0,
    grasp_ik's; R13), above the ground at the walk stance (z = -WALK_HEIGHT, torso frame). With the current params:
    SIDE EFFECT: it clears other modules' caches before it measures, cad.arm's pick-pose cache (arm._pick_poses) and
    hexapod.arm's (_site, _chain, _subtrees: its tool site's among them), so a changed P.TWIN_TOOL_POS moves the poses.
    Whatever those caches held is rebuilt on its next use, from the current params. ValueError if a pose's IK isn't ok."""
    from cad import arm
    for cached in (arm._pick_poses, shared._site, shared._chain, shared._subtrees):
        cached.cache_clear()
    pose = _jaw_mesh_pose()
    fingers = {}
    for jaw in JAWS:
        link = JAW_LINK[jaw]
        t = pose @ _claw_pose(jaw)
        points = claw.points() @ t[:3, :3].T + t[:3, 3]
        fingers[link] = np.vstack([points, _box_corners(P.ARM_COLLISION[link][-1])]) / 1000   # m, the link's frame
    low = math.inf
    for target, ik in arm.pick_poses():
        if not ik.ok:
            raise ValueError(f"no IK for the pick at {np.round(target * 1000, 1)} mm: error {ik.error * 1000:.2f} mm, "
                             f"tilt {ik.tilt_deg:.1f} deg")
        frames = shared.link_transforms(ik.q)
        for link, pts in fingers.items():
            low = min(low, float((pts @ frames[link][2, :3]).min() + frames[link][2, 3]))
    return low * 1000 + P.WALK_HEIGHT


# --- masses and inertials (spec G7, G9) ---

def part_masses_g() -> dict[str, float]:
    """Each printed part's mass, g (so101.TWIN_MESHES: the palm, the two jaws and the claw, one of the two): its solid
    at cad.part.effective_density (R68's slicer rule) in its own material at its print class, the palm ASA and the
    jaws PETG at "link", the claw TPU at "claw". P.TWIN_PART_MASSES_G holds them to 0.1 g."""
    from cad.part import effective_density
    return {name: effective_density(part) * part.solid.volume * 1e-6 for name, part in _built().items()}


def pin_stack_g() -> float:
    """The pin stack's hardware, g: the M3 pin bolt (pin_bolt_length() mm at P.M3_SCREW_G_PER_MM), the nyloc nut and the
    two washers."""
    return pin_bolt_length() * P.M3_SCREW_G_PER_MM + P.M3_NYLOC_MASS_G + 2 * P.M3_WASHER_MASS_G


def claw_screw_g() -> float:
    """One claw screw's mass, g: claw_screw_length() mm at P.M3_SCREW_G_PER_MM."""
    return claw_screw_length() * P.M3_SCREW_G_PER_MM


def gripper_mass_g() -> float:
    """The twin gripper's printed and bought parts, g, from the params: the palm and the two jaws, two claws
    (P.TWIN_PART_MASSES_G, the claw's once each), P.CLAW_SCREWS claw screws (claw_screw_g) and the pin stack
    (pin_stack_g). The STS3215 is left out, as P.TWIN_MASS_TARGET_G's Fin-Ray parts leave it."""
    claws = sum(len(poses) for poses in P.TWIN_CLAW_POSES.values())
    return (sum(g for name, g in P.TWIN_PART_MASSES_G.items() if name != CLAW) + claws * P.TWIN_PART_MASSES_G[CLAW]
            + P.CLAW_SCREWS * claw_screw_g() + pin_stack_g())


def claw_screw_points(jaw: str) -> list[np.ndarray]:
    """The jaw's claw screws' points (mm, in its link's frame; plan P2): each screw's middle, on its line
    (P.CLAW_MOUNT["lines"]) at mesh z ears[0] + claw_screw_length() / 2, placed by _jaw_mesh_pose(). Jaw B's carrier is
    jaw A's mirrored (gripper_jaw_b), so its lines are jaw A's with x negated (MIRROR)."""
    _jaw(jaw)
    z = P.CLAW_MOUNT["ears"][0] + claw_screw_length() / 2
    flip = MIRROR if jaw == JAWS[1] else np.eye(3)
    pose = _jaw_mesh_pose()
    return [pose[:3, :3] @ (flip @ np.array([x, y, z])) + pose[:3, 3] for x, y in P.CLAW_MOUNT["lines"]]


def link_inertials() -> dict:
    """The twin gripper's three links' inertials from their parts (cad.mass_report.combine; link frame, SI,
    P.TWIN_INERTIALS), each part's solid placed in its link here, from the parts as built (not so101.links(), which
    carries the result):
    Every printed part is at cad.part.effective_density of the part as built: its own material and print class.
    - GRIPPER: the STS3215 (P.STS3215_MASS_G spread through its STEP's solid, stock_solid), the palm (at palm_location)
      and the pin stack (pin_stack_g) as a point mass on pin_axis(), at the middle of pin_stack()'s whole span, from
      the outer boss's low y to the inner boss's high y (about 2.3 g, so the choice hardly matters);
    - MOVING and so101.JAW_B: the jaw (at _jaw_mesh_pose()), its claw (the claw's solid at the pose and its
      P.TWIN_CLAW_POSES pose, TPU at the "claw" class) and its claw screws, point
      masses of claw_screw_g() at claw_screw_points.
    ValueError unless P.CLAW_SCREWS screws are placed."""
    from cad.mass_report import combine, solid_inertial
    from cad.part import effective_density
    from hexapod.cad_props import Inertial
    built, pose = _built(), _jaw_mesh_pose()
    part = built[CLAW]
    servo = stock_solid(SERVO)
    palm_part = built["gripper_palm"]
    palm = palm_part.solid.moved(palm_location())
    (x, _, z), _d = pin_axis()
    stack = pin_stack()
    y = (stack["outer_boss"][0] + stack["inner_boss"][1]) / 2
    out = {GRIPPER: combine([
        solid_inertial(servo, P.STS3215_MASS_G * 1e-3 / (servo.volume * 1e-9)),
        solid_inertial(palm, effective_density(palm_part)),
        Inertial(pin_stack_g() * 1e-3, (x * 1e-3, y * 1e-3, z * 1e-3), (0.0,) * 6)])}
    screws = 0
    for jaw in JAWS:
        solid = built[jaw].solid.moved(location(pose))
        placed = part.solid.moved(location(pose @ _claw_pose(jaw)))
        items = [solid_inertial(solid, effective_density(built[jaw])),
                 solid_inertial(placed, effective_density(part))]
        for p in claw_screw_points(jaw):
            items.append(Inertial(claw_screw_g() * 1e-3, tuple(float(v) * 1e-3 for v in p), (0.0,) * 6))
            screws += 1
        out[JAW_LINK[jaw]] = combine(items)
    if screws != P.CLAW_SCREWS:
        raise ValueError(f"the gripper links place {screws} claw screws; P.CLAW_SCREWS is {P.CLAW_SCREWS}")
    return out


if __name__ == "__main__":
    sys.exit(main())
