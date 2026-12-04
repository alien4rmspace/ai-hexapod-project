"""The twin-jaw gripper (the 2026-12-03 twin-jaw design): both jaws turn. Jaw A turns on the gripper STS3215's shaft,
where the Fin-Ray moving jaw does today; jaw B turns on an M3 pin in the palm (the gripper body), 2R along -x from the
shaft, and a 1:1 pair of spur-gear sectors of pitch radius R ties them, so jaw B turns by jaw A's angle the other way
and the two mirror each other about the plane x = hinge x - R (spec G1). This module measures the mechanism.

The gears and the pin (spec G2):
- R (`pitch_radius`, P.TWIN_PITCH_R): from the hinge's own x (the mirror plane on the wrist's twist axis) up in
  P.TWIN_R_STEP steps, the first whose pin bosses (`pin_clearance_mm`) clear the servo by SERVO_CLEAR and the
  housing's 10 mm bore (BORE) by MIN_WALL.
- The gear band: the sectors run on the gripper's -y side (R1), between the servo's -y face (`gear_inner_y`,
  P.TWIN_GEAR_Y) and the housing's -y outline (`housing_min_y`, P.TWIN_HOUSING_MIN_Y). Along jaw B's pin, from the
  outline in: the outer boss (P.TWIN_BOSS_T), a washer, the play (R9), the gear face, a washer and the inner boss,
  which holds the nyloc nut in a side-loaded slot (`pin_inner_y`). `max_face_mm` is what that leaves for the face.
- The module, teeth and face (`gear_choice`): the smallest module, then the smallest face, whose bending stress at
  the servo's full stall (D2: an off-centre item meets one jaw alone, and the whole stall crosses the mesh until the
  other arrives) is within PETG_YIELD_MPA. No allowed module puts a whole number of teeth on R, so both gears take an
  equal profile shift that makes the centre distance exactly 2R (`profile_shift`, R2). The stress is Lewis's for the
  tooth as cut, thinned (R3) and shifted (`tooth_stress_mpa`, ruling S17).

The jaws and the gear sectors (spec G1, G2):
- The frames (`jaw_frames`, `mesh_frames`): jaw A rides on the official moving-jaw link (MOVING), jaw B on
  so101.JAW_B, whose frame is the moving jaw's moved 2R along -x (so101.jaw_b_pose) and which turns the other way
  (JAW_SIGN, R6). The two mirror each other about x = `mirror_x()`. Each jaw part (JAWS) is built in its mesh frame,
  the stock moving jaw's mesh pose in its link.
- The sectors (`sector_profile`, `sector_solid`): involute teeth (`gear_radii`, `tooth_half_angle`) on the toothed
  rim of each jaw, over the bearings that cover the travel and two teeth more at each end (`sector_bearings_deg`,
  R4), in the gear band (`band_y`, `band_mesh_z`). Jaw B's teeth are jaw A's mirrored and turned half a pitch, so a
  space faces each of jaw A's teeth (R5). `teeth_overlap_mm2` and `teeth_gap_mm` check the pair mesh. Jaw A's web
  turns over six pegs on the servo's -y face, so it has a relief on that side (`peg_relief`, P.TWIN_RELIEF_R and
  P.TWIN_RELIEF_Y, ruling S19). `sector_envelope`, a sector revolved a full turn, is what the servo is cleared
  against (S20).

The checks (spec G6, hard): the teeth (`tooth_stress_mpa` at `teeth_torque_nm`; jaw B's share when both jaws bear,
`jaw_b_torque_nm`, is reported) and the hold (`hold_margin`: the sim's item friction and gripper torque cap against
the 150 g item, the lever the farthest blade point from the hinge, R7).

Frames and units: mm, deg, N and N m, but where a name says otherwise; the sim's model and cad.so101 are in m and
rad. "The gripper frame" is the `gripper` link's frame (the official model's, in mm): the servo's shaft, jaw A's
hinge, runs along y through `hinge_a()` (20.2, ., -23.4), and the stock gripper body (Wrist_Roll_Follower_SO101, the
"follower") and the gripper STS3215 sit in it at their official mesh poses (`stock_solid`). A jaw's mesh frame is the
stock moving jaw's: its hinge is that frame's z axis through (0, 0). Quaternions are (w, x, y, z). Distances between
build123d shapes are Shape.distance_to's.

cad.arm and hexapod.model_builder are imported inside the functions that use them, as in cad.finray_fit: later tasks
make cad.parts and cad.mass_report import this module.
"""
from __future__ import annotations

import copy
import functools
import math

import numpy as np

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
BLADE = "finray_blade"                     # the Fin-Ray blade's mesh (cad.finray writes its STL)
JAW_A_PLATES = "finray_moving_jaw"         # jaw A carries its blades at the Fin-Ray moving jaw's poses (R10)
GRIPPER_JOINT = "gripper"                  # the official joint name of the gripper servo
SIM_PREFIX = "arm_"                        # the sim's names for the arm's bodies and actuators (hexapod.model_builder)
SIM_ITEM_AT = (0.3, 0.0)                   # m: where the sim model's item rests (any spot: only its friction is read)
FACE_TOL = 1e-6                            # mm: a face width this far over max_face_mm() still fits (float noise)
MOVING_MESH = "moving_jaw_so101_v1"        # the stock moving jaw's mesh (and STEP) on MOVING: each jaw part's frame
JAWS = ("gripper_jaw_a", "gripper_jaw_b")  # the jaw parts: A on the servo's shaft, B on the pin
JAW_LINK = {"gripper_jaw_a": MOVING, "gripper_jaw_b": so101.JAW_B}  # the link each jaw part rides on
JAW_SIGN = {"gripper_jaw_a": 1, "gripper_jaw_b": -1}  # each jaw's turn per gripper angle (jaw B's mimic multiplier, R6)
ARC_STEP_DEG = 1.0                         # sector_profile samples its arcs at least this often
FLANK_POINTS = 12                          # sector_profile's points on each involute flank, base (or root) to tip
CLEAR_TOL = 1e-6                           # mm: a clearance this far under its least still passes (the STEP's noise)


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
    s = m (pi / 2 + 2 x tan a) - P.TWIN_GEAR_THIN (tooth_thickness_mm). The pitch line's ratio is conservative:
    Lewis's section is at the root, which is thicker than the pitch line, so the same loss is a smaller fraction of
    it (the root loses less than the pitch line)."""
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
    """(module mm, teeth, face mm): the smallest module of P.TWIN_MODULES first, then the smallest face width that
    fits (_faces), N = round(2 R / m) teeth on R = P.TWIN_PITCH_R; the first whose tooth_stress_mpa at
    teeth_torque_nm() is within P.PETG_YIELD_MPA (D2). A module whose stress can't be had (tooth_stress_mpa's
    ValueError: no mesh at 2 R, a tooth count off the Lewis table, no tooth left) is passed over. ValueError if none
    passes, naming each module's stress at the widest face that fits, or why it has none."""
    torque, faces = teeth_torque_nm(), _faces()
    if not faces:
        raise ValueError(f"no face width fits: max_face_mm() is {max_face_mm():.2f} mm, under "
                         f"TWIN_FACE_MIN {P.TWIN_FACE_MIN:g}")
    tried = []
    for module in P.TWIN_MODULES:
        teeth = round(2 * P.TWIN_PITCH_R / module)
        try:
            for face in faces:
                if tooth_stress_mpa(module, teeth, face, torque) <= P.PETG_YIELD_MPA:
                    return module, teeth, face
            stress = f"{tooth_stress_mpa(module, teeth, faces[-1], torque):.1f} MPa"
        except ValueError as e:
            stress = f"no stress: {e}"
        tried.append(f"module {module:g} ({teeth} teeth) {stress}")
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


@functools.cache
def stock_solid(mesh: str):
    """A stock part of the gripper link (FOLLOWER or SERVO), its STEP solid placed in the gripper frame at the official
    mesh pose (cad.arm.step_solid, cad.arm.frame)."""
    from cad import arm
    m = next((m for m in _official(GRIPPER).meshes if m.name == mesh), None)
    if m is None:
        raise ValueError(f"the official {GRIPPER} link has no mesh {mesh!r}")
    return arm.step_solid(mesh).moved(arm.frame(m.pos, m.quat))


def _along_y(radius: float, x: float, z: float, y0: float, y1: float):
    """A solid cylinder of `radius` about the line (x, ., z), from y0 to y1, mm."""
    from build123d import Cylinder, Location
    return Cylinder(radius, y1 - y0, rotation=(90, 0, 0)).moved(Location((x, (y0 + y1) / 2, z)))


def gear_inner_y() -> float:
    """The gear band's servo-side face, mm in the gripper frame (R1): the servo's least y over a ring about each hinge
    axis (jaw A's at hinge_a(), jaw B's 2 P.TWIN_PITCH_R along -x), less SERVO_CLEAR, rounded down to 0.1. The ring
    spans the radii R - 1.25 m to R + m, m the largest of P.TWIN_MODULES (any module's dedendum and addendum), all the
    way round."""
    servo = stock_solid(SERVO)
    box = servo.bounding_box()
    m = max(P.TWIN_MODULES)
    lo, hi = P.TWIN_PITCH_R - 1.25 * m, P.TWIN_PITCH_R + m
    x, z = hinge_a()
    least = math.inf
    for hx in (x, x - 2 * P.TWIN_PITCH_R):
        ring = (_along_y(hi, hx, z, box.min.Y - 1, box.max.Y + 1)
                - _along_y(lo, hx, z, box.min.Y - 1, box.max.Y + 1))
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
    boss = _along_y(P.TWIN_PIN_BOSS_R, x - 2 * radius, z, P.TWIN_HOUSING_MIN_Y, pin_inner_y())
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
    cut = stock_solid(SERVO) & _along_y(rf, x, z, y0, y1)
    if cut.volume <= 0:
        raise ValueError("no servo material in the gear band under the teeth's root: jaw A's web needs no relief")
    tube = _along_y(rf + 1, x, z, y0 - 1, y1 + 1) - _along_y(rf, x, z, y0 - 1, y1 + 1)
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


def tooth_half_angle(rho: float) -> float:
    """rad: half the angle a tooth spans about its gear's centre at radius rho (mm), s / (2 r) + inv a - inv(acos(rb /
    rho)) on the involute (gear_radii). Below the base circle the flank runs radially: the value at rb."""
    g = gear_radii()
    return (g["s"] / (2 * g["r"]) + involute(math.radians(P.TWIN_PRESSURE_DEG))
            - involute(math.acos(g["rb"] / max(rho, g["rb"]))))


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
    (R5). Only the whole teeth: those whose root (centre +- tooth_half_angle(rf)) lies inside sector_bearings_deg."""
    pitch, half = 2 * math.pi / P.TWIN_TEETH, tooth_half_angle(gear_radii()["rf"])
    first = math.pi if _jaw(jaw) == JAWS[0] else pitch / 2
    b0, b1 = (math.radians(b) for b in sector_bearings_deg(jaw))
    ks = range(math.floor((b0 - first) / pitch) - 1, math.ceil((b1 - first) / pitch) + 2)
    return [c for c in (first + k * pitch for k in ks) if b0 <= c - half and c + half <= b1]


@functools.cache
def _profile(jaw: str) -> np.ndarray:
    """sector_profile's polygon (read-only)."""
    g = gear_radii()
    rf, rb, ra = g["rf"], g["rb"], g["ra"]
    inner = rf - 2 * P.TWIN_MODULE
    b0, b1 = (math.radians(b) for b in sector_bearings_deg(jaw))
    out: list[tuple[float, float]] = []

    def at(rho: float, bearing: float) -> None:
        p = (rho * math.cos(bearing), rho * math.sin(bearing))
        if not out or math.dist(out[-1], p) > 1e-9:
            out.append(p)

    def arc(rho: float, a0: float, a1: float) -> None:
        n = max(1, math.ceil(abs(a1 - a0) / math.radians(ARC_STEP_DEG) - 1e-9))
        for i in range(n + 1):
            at(rho, a0 + (a1 - a0) * i / n)

    flank = np.linspace(max(rf, rb), ra, FLANK_POINTS)
    root = tooth_half_angle(rf)
    at(inner, b0)
    at(rf, b0)
    here = b0
    for c in _tooth_centres(jaw):
        arc(rf, here, c - root)
        for rho in flank:                      # the leading flank (from rf radially to rb first, if rf < rb)
            at(rho, c - tooth_half_angle(rho))
        arc(ra, c - tooth_half_angle(ra), c + tooth_half_angle(ra))
        for rho in flank[::-1]:                # the trailing flank, back down
            at(rho, c + tooth_half_angle(rho))
        at(rf, c + root)
        here = c + root
    arc(rf, here, b1)
    at(inner, b1)
    arc(inner, b1, b0)
    pts = np.array(out[:-1] if math.dist(out[-1], out[0]) <= 1e-9 else out)
    pts.setflags(write=False)
    return pts


def sector_profile(jaw: str) -> np.ndarray:
    """The jaw's gear sector as a closed polygon, (n, 2) mm in its mesh x-y plane (the last point joins the first):
    the toothed rim from rf - 2 m out to the tips (gear_radii), over sector_bearings_deg(jaw), by increasing bearing.
    It starts at rf - 2 m on the first bearing and runs out to the root; then, per tooth (_tooth_centres), the root
    arc to it, the leading flank at bearing centre - tooth_half_angle(rho) for FLANK_POINTS radii rho from the base
    circle (or the root, if it is outside it) to the tip, the tip arc and the trailing flank back down, at centre +
    tooth_half_angle(rho); then the root arc to the last bearing, down to rf - 2 m, and the inner arc back. Arcs are
    sampled every ARC_STEP_DEG at most."""
    return _profile(jaw).copy()


def _about_z(radius: float, z0: float, z1: float):
    """A solid cylinder of `radius` about a jaw's hinge (its mesh frame's z axis), from z0 to z1, mm."""
    from build123d import Align, Cylinder, Location
    return Cylinder(radius, z1 - z0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Location((0, 0, z0)))


def _relieved(jaw: str, solid):
    """solid, less jaw A's peg relief (S19): the full ring under P.TWIN_RELIEF_R about its hinge, from the band's
    servo face (P.TWIN_GEAR_Y) down to P.TWIN_RELIEF_Y (mesh_z). Jaw B's is solid as it is (R5 lets the webs
    differ)."""
    if _jaw(jaw) != JAWS[0]:
        return solid
    z_face, z_floor = mesh_z(P.TWIN_GEAR_Y), mesh_z(P.TWIN_RELIEF_Y)
    return solid - _about_z(P.TWIN_RELIEF_R, z_face - 1, z_floor)      # from past the face: no coplanar cut


@functools.cache
def _sector_solid(jaw: str):
    """sector_solid's solid (the cache's own: never handed out)."""
    from build123d import Location, Polyline, extrude, make_face
    z0, z1 = band_mesh_z()
    face = make_face(Polyline(*map(tuple, _profile(jaw)), close=True))
    return _relieved(jaw, extrude(face, amount=z1 - z0).solid().moved(Location((0, 0, z0)))).solid()


def sector_solid(jaw: str):
    """The jaw's gear sector, a build123d Solid in its mesh frame (mm): sector_profile extruded over band_mesh_z(),
    with jaw A's peg relief cut from its web (_relieved). A copy of the cached solid: moving it in place leaves the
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
    ring = _about_z(float(np.hypot(*p.T).max()), z0, z1) - _about_z(least, z0 - 1, z1 + 1)
    return _relieved(jaw, ring).solid()


def sector_envelope(jaw: str):
    """The jaw's gear sector revolved a full turn about its hinge, a build123d Solid in its mesh frame (mm): every
    place it reaches at any angle (S20). The ring from the profile's least distance to the hinge (its inner arc's
    chords, just inside rf - 2 m) to its most (a vertex: the tips), over band_mesh_z(), with jaw A's peg relief cut
    from it (_relieved). A copy of the cached solid, as sector_solid's."""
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
    """The hold's lever, mm (R7): the farthest vertex of the blade's solid (cad.arm.mesh_solid, from its STL) from the
    jaw's hinge axis (the jaw mesh frame's z axis), the blade placed at each of jaw A's poses
    (P.FINRAY_PLATE_POSES[JAW_A_PLATES], R10): the most of sqrt(x^2 + y^2)."""
    from cad import arm
    blade = arm.mesh_solid(BLADE)
    far = 0.0
    for pos, quat in P.FINRAY_PLATE_POSES[JAW_A_PLATES]:
        placed = blade.moved(arm.frame(tuple(v / 1000 for v in pos), quat))
        far = max(far, max(math.hypot(v.X, v.Y) for v in placed.vertices()))
    return far


def hold_margin() -> float:
    """How many times over the squeeze holds the item (spec G6): mu tau / (L m g), mu item_friction(), tau
    gripper_torque_cap() (N m), L P.TWIN_HOLD_LEVER (m), m P.ARM_ITEM_MASS_G (kg), g hexapod.arm.GRAVITY. The 1:1 gears
    split the servo's torque, so each finger squeezes with tau / 2 / L, and friction acts on both sides."""
    weight = P.ARM_ITEM_MASS_G / 1000 * shared.GRAVITY
    return item_friction() * gripper_torque_cap() / (P.TWIN_HOLD_LEVER / 1000 * weight)
