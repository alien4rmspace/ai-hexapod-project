"""Hexapod CAD parameters (mm, degrees, grams unless noted). Standard library only.

A value whose comment gives its formula is computed from it here, so editing an input carries through; the values
marked "measured" are outputs of the CAD stored as inputs, and the check that guards each one prints the value to
set when it no longer holds (cad/README.md, "Changing params.py").
"""
import math
from typing import NamedTuple

# --- Leg (brief section 2) ---
COXA_LEN = 80.0            # coxa axis -> femur axis, horizontal
FEMUR_LEN = 120.0          # femur axis -> knee axis
TIBIA_LEN = 210.0          # knee axis -> foot contact point. R67 (the user's pick, approach A, 2026-12-04): 180 before;
                           # the knee servo's load at speed is mostly its rotor's inertia, and a longer tibia puts
                           # the knee nearly over the foot, so it turns less per step
FOOT_R = 12.0              # foot cap tip radius = sim foot sphere

# --- Stances (brief section 2): reach = femur axis -> foot, horizontal; height = femur axis -> ground ---
WALK_REACH, WALK_HEIGHT = 85.0, 120.0
LOW_REACH, LOW_HEIGHT = 85.0, 110.0  # R67: 100, 94 at the 180 mm tibia. At 94 the 210 mm tibia put the femur's
                                    # neck 46 % over its LC2 fatigue allowable and the gait's knee down to 18 deg
TALL_REACH, TALL_HEIGHT = 81.0, 129.0
GROUND_CLEARANCE_MIN = 100.0                       # minimum body-underside clearance in the walk stance
BODY_FLOOR = -(WALK_HEIGHT - GROUND_CLEARANCE_MIN)  # body underside z relative to the femur axis

# --- Body (brief section 3) ---
BODY_WIDTH = 180.0         # hip yaw axes across the body, side to side (brief section 3; the plates are wider)
BODY_LENGTH = 180.0        # hip yaw axes front to rear (front hips to rear hips)
CORNER_SPLAY = 60.0        # corner leg yaw, deg from sideways

# --- Joint ranges (brief section 5), brief convention ---
COXA_RANGE_DEG = (-42.0, 42.0)    # coxa swing about vertical. R36 (the user's call): the brief's +-45 put a middle
                                  # leg at the top of its range into a neighbour at a stride extreme from 43 deg
FEMUR_RANGE_DEG = (-60.0, 90.0)   # femur angle from level
KNEE_RANGE_DEG = (26.0, 160.0)    # knee included angle. R26: the CAD brief section 5 default was (20, 160);
                                  # the one-piece tibia cleared the femur and knee servo from 27.1 (Task 9), so
                                  # 28. R67: at the gait poses checked, the 210 mm tibia's low stance folds the
                                  # knee to 26.8 (the swing between them asks for about 22 at walk, 16 low, and
                                  # the sim holds the knee at this stop: decisions 8.1);
                                  # the two-piece tibia clears the femur to 17.5. The sim's tibia_range_deg
                                  # derives from this

# --- Loads and stiffness (brief section 4): worst of walking and low stance ---
FEMUR_LOAD_NM = 1.65       # femur joint torque
TIBIA_LOAD_NM = 0.3        # knee joint torque
SHOCK_FACTOR = 2.0         # dynamic load multiplier
DEFLECTION_MAX = 1.0       # allowed foot deflection under the governing load, mm (cad.stiffness)
# The body's stiffness baseline: the two-plate body with its spacer walls, b2d4da5's body as fcb2684 measured it,
# measured again 2026-12-05 by python -m cad.body_stiffness --baseline on an export of fcb2684 with only the frame's
# 4 walls and cad.part.effective_density's slicer skin patched in (R68; was 8.00 N*m/deg at 3 walls).
# Per unit load, so the rows' ratios don't depend on the loads
BODY_BASELINE_TWIST_NM_PER_DEG = 10.097786783305578   # N*m/deg, the twist case
BODY_BASELINE_HIP_MM_PER_N = {
    "LF walk": 0.12118825209797406, "LF low": 0.13583447579282937,
    "LM walk": 0.03485848985601517, "LM low": 0.04090028911762834,
    "LR walk": 0.10914511072769018, "LR low": 0.12279231121049218,
    "RF walk": 0.1210878594769234, "RF low": 0.1357208395665799,
    "RM walk": 0.03496585363152025, "RM low": 0.04102784342047706,
    "RR walk": 0.10929122300156562, "RR low": 0.12295975992331688,
}
BODY_BASELINE_PAD_DEG_PER_NM = {
    "stowed": 0.5786079822529833, "pick": 0.3033717373512114,
}
BODY_BASELINE_FLOOR_MM_PER_N = {
    "LF LR RM": 0.001776931337729475, "LM RF RR": 0.0017795496783969981,
}

BODY_STRUCTURE_BASELINE_G = 361.6   # the baseline body's structure mass, g (mass_report.structure_mass_g): b2d4da5's
                                    # body, measured again 2026-12-05 as the stiffness baseline above (361.63; was
                                    # 407.6 with every face at the walls and 3 of them)
BODY_TWIST_GAIN_MIN = 3.0           # the redesign's goal: the twist stiffness at least this many times the baseline
BODY_MASS_CUT_MIN = 0.15            # the redesign's goal: the structure's mass cut by at least this fraction
PETG_E = 1800.0            # PETG Young's modulus, MPa
PETG_NU = 0.38             # PETG Poisson's ratio (typical datasheet value). The body's baselines (BODY_BASELINE_*,
                           # today's PETG body) were measured with it; the body's shell model now reads ASA_NU
PETG_STRENGTH_MPA = 14.0   # printed PETG's layer-to-layer strength, MPa, conservative: the Prusament PETG
                           # technical datasheet v1.1 (Prusa Polymers, 16-02-2022) gives interlayer adhesion 18 +- 4
                           # MPa, taken at its low end (printed tensile yield 47 +- 2 horizontal, 50 +- 1 vertical xz).
                           # R42: the stiffness check reports the links' bending stress against it; the femur and
                           # tibia print with their bending stress along the layers, so this errs on the safe side
PETG_YIELD_MPA = 47.0      # printed PETG's in-layer yield, MPa: the same datasheet's printed tensile yield, 47 +- 2
                           # horizontal. The pan servo's crush ribs stand upright and are pushed sideways, along their
                           # layers, so their bearing stress is held to this, not to PETG_STRENGTH_MPA (G1 of the
                           # 2026-12-02 grip and STS3250 design)
PETG_FRICTION = 0.25       # estimate: the friction coefficient of printed PETG on PETG (the arm base collar on its
                           # tower, G1's slip report)

ASA_E = 1965.0             # Polymaker ASA's Young's modulus, MPa: its technical data sheet (wiki.polymaker.com,
                           # technical data sheets, ABS/ASA, Polymaker ASA; read 2026-12-04), ISO 527, Z 1965 +- 136
                           # (X-Y 2379 +- 157). The lower, Z: the walls print upright, and the shell model has one E
                           # for every direction
ASA_NU = 0.35              # ASA's Poisson's ratio (typical datasheet value; Polymaker doesn't list it)
ASA_STRENGTH_MPA = 30.0    # printed ASA's tensile strength, MPa: the same data sheet (read 2026-12-04), Z 32 +- 1.8
                           # (X-Y 43.8 +- 0.8), taken at its low end, as PETG_STRENGTH_MPA takes PETG's interlayer one

# --- 623 bearing ---
BRG_ID, BRG_OD, BRG_W = 3.0, 10.0, 4.0   # bore, outer diameter, width

# --- Fasteners and fits (brief section 7) ---
M3_CLEAR = 3.4             # M3 clearance hole diameter
M3_NUT_AF = 5.8            # nut pocket across flats
M3_NUT_DEPTH = 2.8         # nut pocket depth; a side-loaded nut slot's thickness (>= M3_NUT_H + FIT_SLIP)
M3_NUT_WALL = 2.0          # wall left behind a nut pocket; on both faces of a nut slot
M3_NUT_H = 2.4             # nut height
M3_NUT_S = 5.5             # the nut's own across-flats (ISO 4032): its bearing face, for the tibia joint's bearing row
M3_HEAD_D = 5.5            # screw head diameter
M3_D = 3.0                 # screw shank diameter (nominal): the axle screws' fit checks model the screw this thick
M3_HEAD_H = 3.0            # screw head height
M3_PROTRUDE = 0.5          # thread past the nut
M3_WASHER_OD, M3_WASHER_T = 7.0, 0.5  # ISO 7089 M3 washer: under each tibia joint bolt's head (the leg redesign)
M3_LENGTHS = (6, 8, 10, 12, 16, 20, 25, 30, 35, 40)  # stocked screw lengths
M3_CLAMP_N = 500.0         # estimate: an M3's clamp force, N, snugged into a captured nut in PETG (the arm base
                           # collar's two bolts, G1's slip report)
FIT_PRESS = 0.2            # press-fit diametral allowance
FIT_SLIP = 0.3             # slip-fit diametral allowance
FIT_CRUSH = 0.2            # crush ribs' interference, per side: each rib stands this far into the housing it holds and
                           # is flattened on assembly (G1 of the 2026-12-02 grip and STS3250 design). Printer-dependent:
                           # too loose (the servo still rocks) means a reprint at + 0.1
MIN_WALL = 3.0             # minimum printed wall thickness

# --- Printer, materials, print settings ---
BED = (256.0, 256.0, 256.0)   # build volume x, y, z
BED_MARGIN = 3.0              # keep-out from the bed edge
PETG_DENSITY = 1.27           # g/cm^3
TPU_DENSITY = 1.21            # g/cm^3
ASA_DENSITY = 1.13            # g/cm^3: Polymaker "Technical Data at a Glance" (Polymaker ASA row; read 2026-12-04),
                              # https://wiki.polymaker.com/polymaker-products/polymaker-filaments/technical-data-at-a-glance
# The body (the torso's printed parts) prints in Polymaker ASA (the user's decision, 2026-12-04). The legs, the arm's
# printed parts and arm_base stay PETG, the feet TPU. The body's shell check (cad.body_stiffness, cad.checks) reads the
# body material's figures; the legs' beam check (cad.stiffness, R42) stays on PETG_E and PETG_STRENGTH_MPA.
BODY_MATERIAL = "ASA"
BODY_PART_NAMES = ("body_bottom", "body_top", "body_servo_pad", "fuse_panel", "battery_rail", "battery_latch",
                   "battery_cap", "deck", "kill_cradle")     # cad.parts names: the torso's printed parts
MATERIAL_DENSITY = {"PETG": PETG_DENSITY, "ASA": ASA_DENSITY, "TPU": TPU_DENSITY}      # g/cm^3
MATERIAL_E = {"PETG": PETG_E, "ASA": ASA_E}                                            # MPa
MATERIAL_NU = {"PETG": PETG_NU, "ASA": ASA_NU}
MATERIAL_STRENGTH_MPA = {"PETG": PETG_STRENGTH_MPA, "ASA": ASA_STRENGTH_MPA}
PRINT_LINE_W = 0.42           # extrusion line width
PRINT_SETTINGS = {"link": (5, 0.40), "frame": (4, 0.20), "foot": (3, 0.15)}  # (walls, infill); the frame (the body's
                              # ASA parts) at 4 walls since 2026-12-05, as the user prints it (was 3)
PRINT_TOP_LAYERS, PRINT_BOTTOM_LAYERS = 5, 3  # solid layers (of PRINT_LAYER_H) on a print's up- and down-facing
                              # surfaces: the user's OrcaSlicer profile (2026-12-05). cad.part.effective_density counts
                              # them on the faces within PRINT_SKIN_FLAT_DEG of flat, walls on the rest
PRINT_SKIN_FLAT_DEG = 45.0    # a face whose normal is within this of vertical (print pose) is a top or bottom skin
SLICED_BODY_BOTTOM_G = 162.0  # measured (OrcaSlicer, 2026-12-05, the user's slice of body_bottom in ASA at 1.13 g/cm^3,
                              # 4 walls, 20 % infill, 5 top / 3 bottom layers of 0.2; before or after the plug windows'
                              # tabs, 2.3 g apart: not recorded): the mass model's calibration point
                              # (test_body_bottom_mass_matches_the_slicer)
SLICED_BODY_TOP_G = 178.0     # measured (OrcaSlicer, 2026-12-06, the user's slice of body_top at 558e724, the same
                              # profile; 177.98 g of model filament): the second calibration point. The model reads it
                              # 10 % heavy: its thin hanging walls take 4 lines a side, more than they hold, and the
                              # skin is capped only part-wide
SLICED_MASS_TOL = 0.10        # each sliced plate's model mass stays within this share of the slicer's
SLICED_TOTAL_TOL = 0.05       # and both plates together within this share of the two slices' sum

# --- Servo masses, g ---
STS3215_MASS_G = 55.0      # datasheet
STS3250_MASS_G = 74.5      # retailer listing

# --- Arm mount (brief section 6) ---
ARM_MOUNT_PITCH = 40.0     # square bolt pattern side
ARM_MOUNT_HOLES = 4        # bolt count

# --- Battery (brief section 6) ---
BATT_W, BATT_L, BATT_H = 110.0, 70.0, 56.0   # battery pack envelope
BATT_MASS_G = 690.0
# The battery's slide travel for balancing, BATT_RAIL_TRAVEL, follows from the bay (Task 12, below)

# --- Other design calls ---
MASS_WIRING_ALLOWANCE_G = 150.0   # wiring, fasteners, bearings (estimate)
AIRFLOW_GAP = 10.0                # ventilation gap
CABLE_LOOP_D = 12.0               # bus-cable slack loop keep-out at each pitch joint

# --- Servo geometry (Task 6) ---
# Servo frame: origin on the output axis at the housing top, +z out of the shaft, +x along the
# long side from the shaft toward the far end. The housing top is its highest point (the
# top-cover rib); the horn face stands horn_h above it.


class ServoGeom(NamedTuple):
    body: tuple[float, float, float]   # housing L, W, H (horn and connectors excluded)
    shaft_from_end: float              # output axis to the near short end
    horn_d: float
    horn_h: float                      # horn top above the housing top
    horn_bolt_circle: float
    horn_bolts: int
    horn_bolt_angle: float             # deg, first horn bolt hole from servo +x (the rest evenly spaced)
    idler_boss_d: float                # back-side boss, 0 if none
    idler_boss_h: float
    case_holes: tuple[tuple[float, float, float], ...]   # in the servo frame
    case_hole_d: float
    cable_exit: tuple[float, float, float]               # connector, servo frame


# Measured from cad/vendor/STS3215_03a.step (see cad/vendor/MANIFEST.md) unless noted.
STS3215_GEOM = ServoGeom(
    body=(45.2, 24.7, 35.0),       # datasheet; the STEP housing measures 45.4 x 24.8 x 34.7
    shaft_from_end=10.2,           # STEP
    horn_d=20.0,                   # STEP: disc 2.5 thick, its underside 0.8 below the housing top
    horn_h=1.7,                    # STEP: horn face; the centre screw head (dia 5.4) stands 1.5 above it
    horn_bolt_circle=14.0,         # STEP: holes dia 2.5, at 45 deg to x in the STEP
    horn_bolts=4,                  # STEP
    horn_bolt_angle=45.0,          # STEP: holes on the 45 deg diagonals of the servo frame
    idler_boss_d=6.0,              # STEP: rear passive-shaft boss on the output axis
    idler_boss_h=1.2,              # STEP: proud of the back face at the output end, z = -31.4 (the
                                   # bottom cover stops short of it); the STEP's rear idler horn
                                   # (dia 20 x 2.1) on the boss reaches z = -34.7, its hub z = -35.3
    case_holes=(                   # STEP: hole mouths; top ones open +z, bottom ones open -z
        (8.3, 10.25, -1.1), (8.3, -10.25, -1.1), (29.0, 10.25, -1.1), (29.0, -10.25, -1.1),
        (8.3, 10.25, -32.9), (8.3, -10.25, -32.9), (32.8, 10.25, -32.9), (32.8, -10.25, -32.9),
    ),
    case_hole_d=1.5,               # STEP: pilot holes for M2 self-tapping screws, 1.5 deep as modelled
    cable_exit=(14.05, 0.0, -32.9),  # STEP: mouth of a 5 x 20.2 x 1.5 deep pocket at the bottom
                                     # cover's output-end edge holding two 3-pin connectors (pins at
                                     # y = +-2.8, +-5.2, +-7.6, reaching z = -36.4); cables leave along -z
)

# STS3250-C002: no STEP exists. Parametric placeholder seeded from the STS3215 numbers.
# Retailers list it as double-shaft (rear passive shaft) with a 25T spline.
STS3250_GEOM = ServoGeom(
    body=(45.22, 24.72, 35.0),     # retailer listing; UNVERIFIED: awaits the STS3250-C002 spec drawing or caliper measurements
    shaft_from_end=STS3215_GEOM.shaft_from_end,      # UNVERIFIED (STS3215 value): awaits the STS3250-C002 spec drawing or caliper measurements
    horn_d=STS3215_GEOM.horn_d,                      # UNVERIFIED (STS3215 value): awaits the STS3250-C002 spec drawing or caliper measurements
    horn_h=STS3215_GEOM.horn_h,                      # UNVERIFIED (STS3215 value): awaits the STS3250-C002 spec drawing or caliper measurements
    horn_bolt_circle=STS3215_GEOM.horn_bolt_circle,  # UNVERIFIED (STS3215 value): awaits the STS3250-C002 spec drawing or caliper measurements
    horn_bolts=STS3215_GEOM.horn_bolts,              # UNVERIFIED (STS3215 value): awaits the STS3250-C002 spec drawing or caliper measurements
    horn_bolt_angle=STS3215_GEOM.horn_bolt_angle,    # UNVERIFIED (STS3215 value): awaits the STS3250-C002 spec drawing or caliper measurements
    idler_boss_d=STS3215_GEOM.idler_boss_d,          # UNVERIFIED (STS3215 value; rear passive shaft): awaits the STS3250-C002 spec drawing or caliper measurements
    idler_boss_h=STS3215_GEOM.idler_boss_h,          # UNVERIFIED (STS3215 value; rear passive shaft): awaits the STS3250-C002 spec drawing or caliper measurements
    case_holes=STS3215_GEOM.case_holes,              # UNVERIFIED (STS3215 value): awaits the STS3250-C002 spec drawing or caliper measurements
    case_hole_d=STS3215_GEOM.case_hole_d,            # UNVERIFIED (STS3215 value): awaits the STS3250-C002 spec drawing or caliper measurements
    cable_exit=STS3215_GEOM.cable_exit,              # UNVERIFIED (STS3215 value): awaits the STS3250-C002 spec drawing or caliper measurements
)


# --- Bought parts (Task 6) ---
# Servos use the servo frame; other parts: origin at the bottom-face centre, +z up, size (x, y, z).


class VendorSpec(NamedTuple):
    file: str                          # in cad/vendor/, "" if none
    size: tuple[float, float, float]   # datasheet box
    mass_g: float
    align: tuple[tuple[float, float, float], tuple[float, float, float]]  # STEP -> part frame: translate mm, rotate deg XYZ
    source: str                        # where the numbers come from; "estimate" when guessed


_NO_ALIGN = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))   # set from the STEP when it arrives

VENDOR: dict[str, VendorSpec] = {
    # STS3215 STEP: output axis at (12.5, 0), housing top at z = 17.0, output end toward +x;
    # turn 180 deg about z, then shift the axis and housing top to the origin.
    "sts3215": VendorSpec("STS3215_03a.step", STS3215_GEOM.body, STS3215_MASS_G,
                          ((12.5, 0.0, -17.0), (0.0, 0.0, 180.0)),
                          "datasheet 45.2 x 24.7 x 35, 55 g; geometry from the SO-ARM100 STEP"),
    "sts3250": VendorSpec("", STS3250_GEOM.body, STS3250_MASS_G, _NO_ALIGN,
                          "placeholder from STS3215, unverified; retailer 45.22 x 24.72 x 35, 74.5 g"),
    "battery": VendorSpec("", (BATT_L, BATT_W, BATT_H), BATT_MASS_G, _NO_ALIGN, "brief"),
    "jetson": VendorSpec("jetson_orin_nano_devkit.step", (100.0, 79.0, 60.0), 175.0, _NO_ALIGN,
                         "estimate until the NVIDIA STEP and NVIDIA's mass figure"),
    "esp32": VendorSpec("", (55.0, 28.0, 13.0), 10.0, _NO_ALIGN, "estimate"),
    "servo_adapter": VendorSpec("", (65.0, 35.0, 15.0), 20.0, _NO_ALIGN, "estimate"),
    "buck_servo": VendorSpec("", (65.0, 45.0, 30.0), 60.0, _NO_ALIGN, "estimate"),
    "buck_jetson": VendorSpec("", (50.0, 30.0, 20.0), 25.0, _NO_ALIGN, "estimate"),
    "bno085": VendorSpec("", (25.0, 20.0, 5.0), 3.0, _NO_ALIGN, "estimate"),
    "kill_switch": VendorSpec("", (30.0, 22.0, 25.0), 20.0, _NO_ALIGN, "estimate"),
    "fuse": VendorSpec("", (40.0, 15.0, 15.0), 10.0, _NO_ALIGN, "estimate"),
    "xt60": VendorSpec("", (16.0, 8.0, 16.0), 4.0, _NO_ALIGN, "estimate"),
}


# --- Pitch joints (Task 7) ---
# Both pitch joints (STS3250 at the hip, STS3215 at the knee) share one axial stack, measured
# along the servo's +z (out of the shaft). The servo's holder (coxa bracket at the hip, femur at
# the knee) has a plate on the housing top with a hole around the horn, slotted toward where the
# rider comes from (R19, the Assembly section), and an arm across the housing back that anchors
# the M3 idler axle (its nut in a side-loaded slot inside the arm, R21). The rider (femur at the hip, tibia at
# the knee) bolts a horn cheek to the horn through a hub that passes the plate's hole, and runs an
# idler cheek on a 623 bearing on that axle. The screw head sits on the bearing's inner race; the
# holder owns the screw and nut. The yaw joint (coxa bracket on the body) uses the same stack.
# cad.parts.femur.pitch_stack(geom) turns these into servo-z positions; the femur's datums
# expose the resulting locations. At both joints the holder is centred on the leg plane (y = 0).
SERVO_SCREW_CLEAR = 2.4    # through-hole for the supplied servo case screws (M2 self-tapping, R13; not in the BOM)
SERVO_SCREW_CBORE_D = 4.5  # counterbore for their heads (estimate: M2 pan head about 4.0); the holder's
                           # pads keep MIN_WALL round it. Deliberate MIN_WALL exception (R16): where a
                           # pad is trimmed to the STS3215 housing's bottom bump, about 1.9 mm remain
                           # beside the through-hole (below the counterbore); the servo sets that
SERVO_SCREW_GRIP = 3.0     # printed material left under a case-screw head (supplied screw length unverified)
SERVO_CLEAR = 0.5          # printed pocket to servo housing, each side
HORN_SCREW_CLEAR = M3_CLEAR  # supplied horn screws, assumed M3 (horn holes dia 2.5 = M3 tap size;
                             # unverified); counterbored for an M3 head; not in the BOM
HORN_CENTRE_HEAD_D = 5.4   # horn centre-screw head (STS3215 STEP, 1.5 proud of the horn face; STS3250 assumed the same)
HORN_CENTRE_HOLE_D = HORN_CENTRE_HEAD_D + FIT_SLIP  # = 5.7: through each rider's hub and horn cheek (R19), so
                           # the centre screw goes in last. Deliberate MIN_WALL exceptions (R16, R20), set by the
                           # horn's pattern (5.4 head inside a 14 mm bolt circle): 2.45 mm remain between this hole
                           # and the horn-screw holes in the hub, 1.25 mm between it and their M3-head counterbores
                           # in the horn cheek
PITCH_PLATE_T = 4.0        # holder plate on the housing top, servo z 0 .. 4
PITCH_HUB_D = float(math.ceil(max(STS3215_GEOM.horn_bolt_circle, STS3250_GEOM.horn_bolt_circle)
                              + HORN_SCREW_CLEAR + 2 * MIN_WALL))
                           # = 24: rider hub on the horn face: horn_bolt_circle 14 + HORN_SCREW_CLEAR 3.4
                           # + 2 MIN_WALL = 23.4, rounded up; overhangs the 20 mm horn
PITCH_HORN_CLEAR = 0.5     # radial gap from the rider's hub (and the horn) to the holder plate's hole
PITCH_ASSY_CLEAR = 0.3     # rider's axial play when slid on (R22), modelled mid-play: half of it stands the hub
                           # face off the horn face, half stands the idler cheek (bearing flush) off the holder's
                           # spacer boss. The axle screw draws the inner race onto the boss, leaving the hub the
                           # whole play off the horn; the horn screws, tightened after the axle, close it
PITCH_AXIAL_GAP = 1.0      # running gap between holder and rider faces; also the height of the
                           # holder's spacer boss under the bearing's inner race
PITCH_SPACER_D = 5.0       # that spacer boss: bears on the 623 inner race only. Deliberate MIN_WALL
                           # exception (R15): its wall round the M3 hole is 0.8 mm because its OD
                           # is bounded by the inner race
PITCH_CHEEK_T = 5.0        # rider horn cheek
PITCH_IDLER_CHEEK_T = BRG_W + MIN_WALL  # = 7: rider idler cheek; seats the bearing BRG_W deep from its
                           # inner face and keeps a MIN_WALL lip on the outside (R17)
PITCH_LIP_D = 7.0          # hole in that lip: passes the axle screw head (it sits in the hole),
                           # retains the outer race
PITCH_BACK_GAP = 3.0       # housing back (-body[2]) to the holder arm: room for the STS3215's rear
                           # boss (and the STEP's rear horn, hub at -35.3), the axle tip and the bus plugs
PITCH_ARM_T = float(math.ceil(M3_NUT_DEPTH + 2 * M3_NUT_WALL))
                           # = 7: holder arm across the back (R21): a side-loaded nut slot M3_NUT_DEPTH thick
                           # (>= M3_NUT_H + FIT_SLIP) captured by M3_NUT_WALL on each face = 6.8, rounded up
PITCH_CLEVIS_R = 20.0      # rider material between its cheeks stays this far from the joint axis;
                           # the holder keeps inside PITCH_CLEVIS_R - PITCH_CLEVIS_CLEAR wherever the rider sweeps
PITCH_CLEVIS_CLEAR = 1.0   # that running gap; the holder also keeps this far off the rider's flanks
                           # (FEMUR_HALF_H) at the ends of its range
BUS_PLUG_WINDOW = (9.0, 24.0)  # holder-arm window around a servo's cable_exit, servo x by y
                               # (connector pocket 5 x 20.2 plus the plugs; estimate)

# Servo orientation in the femur frame (= coxa frame at zero femur angle): direction of the
# servo frame's +x (toward its far end) and +z (out of the shaft, horn side).
FEMUR_SERVO_X_DIR = (-1.0, 0.0, 0.0)   # STS3250: far end toward the coxa axis, long side horizontal
FEMUR_SERVO_Z_DIR = (0.0, 1.0, 0.0)    # STS3250 horn on +y
KNEE_SERVO_X_DIR = (-1.0, 0.0, 0.0)    # knee STS3215: far end back along the femur
KNEE_SERVO_Z_DIR = (0.0, -1.0, 0.0)    # knee STS3215 horn on -y

# --- Femur (Task 7) ---
FEMUR_HALF_H = 17.0        # hip cheek radius; the femur's top is flat at z = +17
FEMUR_KNEE_UNDER = abs(STS3215_GEOM.case_holes[0][1]) + SERVO_SCREW_CBORE_D / 2 + MIN_WALL
                           # = 15.5: knee holder underside below the knee axis, MIN_WALL below the
                           # lower case-screw counterbores (housing at 12.35)
FEMUR_PLUG_BAR_T = FEMUR_KNEE_UNDER - BUS_PLUG_WINDOW[1] / 2
                           # = 3.5: the bar closing the knee's bus-plug window below (bar A, the owner's choice
                           # 2026-12-04, from the neck study): the window is cut at its nominal BUS_PLUG_WINDOW
                           # (z +-12) instead of open through the arm's underside, so the arm under it is a frame and
                           # the neck (x 107.5 to 110.45, where the hub slot meets the window) has a bottom chord. LC3
                           # neck x1.00 -> x2.34 (x2.00 with its shear 20 % up, R56's bias) for +0.28 g; the plugs go on
                           # along their pins through the window's sides. It ties the rebate's +x stop to the arm
                           # past the window (belly_plate.stub_root). Prints as a 9 mm flat bridge (the femur prints
                           # upside down): a pointed roof won't fit, the plug comes within 1.9 mm of it
FEMUR_END_WALL_T = 4.0     # far-end wall behind the knee servo
FEMUR_BRIDGE_T = 4.0       # wall joining the hip cheeks, from x = PITCH_CLEVIS_R
FEMUR_HIP_BOX_END = 40.0   # x where the closed box joining the hip cheeks ends (MIN_WALL end wall)
FEMUR_RIBS = (57.0, 69.0)  # beam rib start x, MIN_WALL thick. In the print pose the bottom flange
                           # bridges <= 17 mm (PRINT_BRIDGE_MAX) between walls (hip box end wall, ribs, far-end wall).
                           # The leg redesign's Task 4: each a ring round a window (FEMUR_FRAME_W)
FEMUR_TIE_SLOTS = (47.5, 64.5, 74.0)  # zip-tie slot pairs through the top flange into the channel's bays (clear of
                                     # the ribs), centre x: the clip points of the bus lead along the femur's top
                                     # face (R28). The first sits just past the hip box (the hip slack loop's femur
                                     # end), the last just short of where the lead drops into the last bay. The ribs
                                     # and the web have no cable holes (R28 replaced Task 7's notches and entry hole)
FEMUR_TIE_SLOT = (2.0, 4.0, 6.5)     # slot width (along the lead), length (across it), centre offset from the lead's
                                     # line (across); the coxa bracket's slots use the same size and spread
FEMUR_CABLE_GROOVE = 4.0   # bus-cable groove depth in a holder arm's servo-side face (femur knee, coxa bracket).
                           # R25: the lead turns off its plug (BUS_PLUG proud, BUS_LEAD_BEND_R) into it, so it runs
                           # 0.35 inside the floor; PITCH_ARM_T - 4 = MIN_WALL of arm stays outside it, between the
                           # lead and the rider's idler cheek (was 2, which the bent lead would not fit). In the coxa
                           # bracket it runs right through the arm, outside the femur cheek's sweep (R28)
FEMUR_GROOVE_CHAMFER = 2.0  # the femur knee groove's print-up side rises at PRINT_OVERHANG_DEG this far from its floor,
                            # so its flat ceiling overhangs at most 5 mm off that chamfer (<= PRINT_TEARDROP_MIN_D)
                            # and the lower case-screw counterbores keep MIN_WALL above it
# The leg redesign's Task 4 (spec s7.1): a Warren-truss web, ring ribs and hip-box frames, rounded and chamfered edges
FEMUR_WEB_NODES_TOP = (57.0,)        # Warren node on the top flange, 7.5 mm or more from every FEMUR_TIE_SLOTS slot
                                     # (spec: the slots stay, clear of the nodes)
FEMUR_WEB_NODES_BOTTOM = (41.0, 73.0)  # Warren nodes on the bottom flange, 16 mm either side: 60 deg across the
                                       # flanges' inner faces
FEMUR_WEB_DIAG_DEG = 60.0  # the diagonals' nominal angle from the flanges (the nodes give 60.2 and 59.2): the web's
                           # shear stiffness is taken at it (femur.web_ga, spec s9)
FEMUR_WEB_DIAG_W = 6.0     # diagonal width in the web plane
FEMUR_WINDOW_FILLET = 3.0  # every window's inside fillets; where a fillet would overhang in the print pose its arc
                           # stops at PRINT_OVERHANG_DEG and runs on straight to a point
FEMUR_FRAME_W = 3.0        # ring ribs' and hip-box frames' frame round their windows
FEMUR_SIDE_WINDOW_GAP = 0.2  # the hip cheeks' side windows end this far short of the bridge wall's hollow face
                           # (x PITCH_CLEVIS_R + FEMUR_BRIDGE_T), so the cheek past each window overlaps the wall:
                           # ending on that face, the two met on a line, a knife edge (the final review: an STL edge
                           # shared by four triangles, non-manifold to a slicer). Short of it, not past: the window
                           # shrinks
FEMUR_EDGE_R = 3.0         # the bottom flange's long edges, print-top (the hip box's end to the far-end wall: past
                           # it the knee box's walls hold the case-screw counterbores, MIN_WALL off its underside)
FEMUR_BED_CHAMFER = 1.0    # 45 deg, the flat top's outer edges, so the first layer doesn't flare
FEMUR_NECK_X = (104.0, 114.0)  # x the edge treatments leave whole: the neck (spec s7.1, R42/R43: the knee plate's hub
                               # slot meets the arm's plug window, x 107.5 to 110.45), which the leg redesign's Task
                               # 10's belly plate can't anchor (BELLY_GROOVE_END_X). With bar A (FEMUR_PLUG_BAR_T) its
                               # LC3 rows read 13.39 / 11.83 MPa walk / low (x2.34 / x2.65, s 110.25), LC2 x1.39 /
                               # x1.46. History: before the bar its LC3 row passed by 0.35 %, and a bed chamfer over
                               # it had tipped it (31.38 MPa against 31.33), hence these x
FEMUR_KNEE_CORNER_R = 12.0  # the knee box's lower front corner, side view (spec: >= 8): from the underside (z
                            # -FEMUR_KNEE_UNDER) into the round end (FEMUR_HALF_H about the knee axis), meeting it 44 deg
                            # below the axis. The round starts 3.6 mm past the axis, so the axle nut channel (M3_NUT_AF
                            # wide, x 117.1 to 122.9) still opens through the flat underside
# The leg redesign's Task 7 (spec s7.1, R48): crush ribs (cad.parts.crush_rib, the arm-grip G1 form) grip the knee
# STS3215 in the femur's knee box (femur.knee_ribs), and its housing counts in the femur's torsion
# (cad.stiffness.link_tables). Each rib's plane lies SERVO_CLEAR off the housing's face as the STS3215 STEP measures it
# (ARM_PAN_HOUSING[1] = 12.4, as main's arm ribs), not the datasheet's 12.35 the pocket is sized from: 0.05 mm into the
# top flange, so each crushes FIT_CRUSH
KNEE_RIB_X = (90.0, 104.0)  # femur x of the opposed z ribs' centres: the top flange's underside, and the belly plate's
                            # top in Task 10. Not the spec's "about x 84": a rib there lies in the far-end wall (its
                            # servo-side face at x 84.5) and on the housing's far-end corner round, flat only from about
                            # x 86.9 (STEP); at 90 the whole rib (87.5 to 92.5) bears on the flat. 104 ends short of the
                            # plate's hub slot (x 107.5)
KNEE_ARM_RIB_X = ()         # femur x of the arm side's y ribs: none (the spec put them on the arm's servo-side face
                            # at the far end). There the far-end case-screw pads already hold the housing's back
                            # (trimmed to the STEP) and the case screws pull it onto them; and a rib on the arm's face
                            # would print lying down, its lower flank atan(CRUSH_RIB_H / (CRUSH_RIB_W / 2)) = 54.5 deg
                            # from vertical, over PRINT_OVERHANG_DEG
KNEE_RIB_L = 5.0            # each rib's length along x; the servo enters from +x, so each rib's lead-in faces +x
STS3215_HOUSING_G = 1000.0  # MPa, the knee servo housing's shear modulus for its torsion: an estimate (spec s7.1)
STS3215_HOUSING_WALL = 2.0  # mm, its walls' thickness for its torsion: an estimate (spec s7.1)
# The leg redesign's Task 10 (spec s7.1, R48's locating floor): the belly plate (cad.parts.belly_plate) closes the knee
# box under the knee STS3215. The user's choice (a) (2026-12-04), as ruled: one M3 heat-set insert in the arm, and a
# hinge lip in a groove along the plate wall's inner face; the plate is locked along x without play by its ear's ends in
# the arm's rebate, held by crush ribs on the rebate's ends (femur.belly_ribs), and its lip's ends, line to line with
# the stopped groove's (femur.belly_seat)
BELLY_PLATE_T = 3.0         # the plate's thickness (spec s7.1)
BELLY_PLATE_Z = -15.9       # femur z of its outer face (spec s7.1): 0.4 below the knee box's underside, inside the
                            # flank strip the tibia keeps out of (FEMUR_HALF_H + PITCH_CLEVIS_CLEAR); its top then
                            # lies SERVO_CLEAR under the STS3215's housing as its STEP measures it (ARM_PAN_HOUSING[1])
BELLY_PLATE_X = (81.0, 116.0)  # the spec's span (s7.1): the plate stops at 116, short of the knee axle's nut channel
                               # (x 117.1 to 122.9) and of the knee-end probe at x 120; it starts at the far-end wall's
                               # servo-side face (x 84.5) plus FIT_SLIP / 2, inside the spec's 81 (which counted the
                               # wall)
BELLY_GROOVE_END_X = 106.0  # the hinge groove's +x end, stopped 1.5 mm short of the plate's hub slot (x 107.5); the
                            # groove runs from the far-end wall's servo-side face (its -x stop). The plate is anchored
                            # to the walls over that span (the stiffness sections take it there only): past it, at the
                            # neck (to the plug window's end, x 110.45), the hub slot and the window leave no wall to
                            # fix it to
BELLY_GROOVE_D = 1.0        # the hinge groove's depth into the plate wall's inner face (spec s7.1: 1 mm)
BELLY_LIP_TOP = 2.25        # the lip's top above the plate's outer face (z -13.65) beside the plate-side lower case-screw
                            # pad (the lip's lower face is the 45 deg hinge line, so its tip keeps a 0.25 flat): the
                            # groove over it (BELLY_LIP_PLAY) stops 1.9 under that screw's through-hole and 1.2 off its
                            # counterbore (named thin-wall exceptions, femur.py). Past the pad, at both ends, the groove
                            # rises to the plate's top and the plate's whole edge runs in it (femur.belly_seat's keys)
BELLY_LIP_PLAY = 0.3        # the groove's room over the lip, so the plate swings up into its seat about the lip's lower
                            # edge: the lip's top corner rises 0.29 at most (at 38 deg), the keys' 0.19 (at 25 deg)
BELLY_EAR_HALF = 3.7        # the arm's rebate the plate's ear fills, half its length either side of the insert: its
                            # -x end MIN_WALL (3.02) off the arm-side lower case-screw counterbore at the plate's top,
                            # its +x end 2.3 mm of arm short of the plug window (a named thin-wall exception, femur.py).
                            # The ear's ends stand FIT_SLIP / 2 off the rebate's, where crush ribs hold them
BELLY_EAR_CRUSH = 0.1       # those ribs' crush into the ear's ends (femur.belly_ribs; Rib.crush), half of FIT_CRUSH:
                            # their standing preload (crush_rib.preload) bears on the rebate's +x stop, 2.3 mm of arm
                            # across its layer line, and at 0.2 it held x1.08 (PLATE_ROW, the final re-review). At 0.1
                            # each still stands across the ear's FIT_SLIP / 2 into it, so the ear is held along x
                            # without play
HEAT_SET_INSERT_L = 4.0     # the user's M3 heat-set inserts (their parts list: M3, 5 mm across, 4 mm long). Short, so
                            # MIN_WALL of arm stays between its hole and the knee lead groove's ceiling (3.4)
HEAT_SET_INSERT_OD = 5.0    # their outside diameter (the user's parts list): the brass fills the hole out to it once
                            # set, so the arm's skin round the insert is measured from it (femur.belly_seat)
HEAT_SET_INSERT_D = 4.5     # the hole it melts into: the user's ASA step coupon (2026-12-06, 4.1 to 4.6, printed upright
                            # as the femur prints it) took 4.5 as the one the insert's lead-in starts into and stands
                            # up in. 4.0 (the typical figure, the fit kit's 3.9 to 4.1) was too small: it sat on top
HEAT_SET_INSERT_DEPTH = 4.5  # the hole's depth: the insert and 0.5 past it, for the plastic it pushes ahead and the
                             # screw's tip
BELLY_SCREW_CBORE = 0.9     # the screw head's counterbore into the plate (M3_HEAD_D + FIT_SLIP across), so the user's
                            # shortest M3 (M3 x 6) engages 3.9 mm of the insert and stops 0.6 short of its hole's end:
                            # the head stands M3_HEAD_H - 0.9 under the plate, to z -18 (the tibia's nearest pass,
                            # belly_plate.head_clearance)
BELLY_SCREW_PRELOAD_N = 100.0  # N, the plate screw's clamp, for its friction (PLATE_ROW): about what the head's annulus
                               # (M3_HEAD_D less M3_CLEAR, 14.7 mm^2) holds on PETG across the layers at half of
                               # PETG_STRENGTH_MPA, so the 2.1 mm of ear under it doesn't creep away: an estimate
BELLY_FRICTION = 0.2        # PETG on PETG, the ear on the rebate's ceiling, for that friction: a low, conservative
                            # figure (the head's own face adds more, not counted). It acts at the ear, on the plate's
                            # +y edge only
BELLY_SWING_DEG = 10.0      # the plate goes on lip first, tilted this far (its +y side down, clear of the arm and the
                            # pad from about 5 deg), and swings up into its seat: belly_plate.swing_overlaps checks it
BELLY_FIT_KNEE_DEG = 90.0   # the knee angle the plate goes on at, the tibia on (cad/README's assembly step 9; step 8
                            # leaves the knee here): its approach from below, tilt, slide-in and swing clear the tibia
                            # (belly_plate.tibia_overlaps). The final review: at 30 to 60 deg they hit it, at 75 a far
                            # approach grazes it

# --- Print pose (Task 7, R14) ---
PRINT_OVERHANG_DEG = 45.0  # steepest unsupported overhang, from vertical
PRINT_TEARDROP_MIN_D = 6.0  # horizontal holes this size and up get a teardrop roof (bridged flat at r)
PRINT_BRIDGE_MAX = 17.0    # longest flat bridge: the femur's rib-to-rib precedent (its bottom flange, FEMUR_RIBS)

# --- Coxa bracket (Task 8) ---
# Coxa frame = leg frame at zero yaw: origin on the yaw axis at the femur-axis height, x out to
# the femur axis, z up. The yaw joint is the pitch stack on end (pitch_stack(STS3215_GEOM),
# servo z = coxa z): the coxa STS3215 stands horn up on the yaw axis. The body is its holder
# (Task 11): the top plate lies on the housing top with the stack's plate hole round the
# bracket's hub; the bottom plate (PITCH_ARM_T, PITCH_BACK_GAP below the housing) spans the
# back and anchors the coxa idler axle, its nut in a side-loaded slot (R21; Task 11 owns that M3
# screw and nut). The bracket is the rider: a horn arm on the horn above the top plate, an idler
# arm holding a 623 on that axle below the bottom plate, the axle head sitting in its lip. This
# puts the idler arm's underside on BODY_FLOOR (bracket modelled mid-way through its PITCH_ASSY_CLEAR
# of play); body z: bottom plate -11.85..-4.85, its spacer boss -12.85..-11.85, coxa housing
# -1.85..33.15, top plate 33.15..37.15, horn arm 38.15..43.15.
COXA_SERVO_X_DIR = (-1.0, 0.0, 0.0)  # coxa STS3215 servo +x (toward its far end) at zero yaw: into the body
COXA_SERVO_Z_DIR = (0.0, 0.0, 1.0)   # coxa STS3215 horn up
COXA_SERVO_Z = (BODY_FLOOR + PITCH_IDLER_CHEEK_T + PITCH_ASSY_CLEAR / 2 + PITCH_AXIAL_GAP + PITCH_ARM_T
                + PITCH_BACK_GAP + STS3215_GEOM.body[2])
                           # = 33.15: coxa STS3215 housing top (its servo-frame origin) above the femur axis; the yaw
                           # stack's idler cheek underside lands on BODY_FLOOR
COXA_SPINE_T = 6.0         # the C's back joining the horn and idler arms; it is also the STS3250's far-end wall
COXA_SPINE_BRACE = 8.0     # buttress on the spine's outer face above the roof: this much extra thickness at the
                           # roof, tapering to nothing at the horn arm's top. Full width, so it prints off the bed
                           # as a prism across y; the clip slots run through it
COXA_SPINE_X = (COXA_LEN - (STS3250_GEOM.body[0] - STS3250_GEOM.shaft_from_end) - SERVO_CLEAR
                - COXA_SPINE_T)   # = 38.48: spine inner face. Between the arms the body keeps inside
                                  # r = COXA_SPINE_X - PITCH_AXIAL_GAP of the yaw axis wherever the spine swings
COXA_ARM_END_R = PITCH_HUB_D / 2 + MIN_WALL   # = 15: round end of the horn and idler arms about the yaw axis
COXA_FLOOR_T = 4.0         # idler arm plate beyond its bearing boss, and the floor under the STS3250 (top at
                           # the stack's idler cheek face, z -13). The boss keeps the full PITCH_IDLER_CHEEK_T
COXA_ROOF_T = MIN_WALL     # roof over the STS3250
COXA_KNEE_CABLE_X = (52.0, 58.0)  # x span on the arm for the knee-bound bus lead's exit from the lay-in slot and
                                  # its tie (R28): >= 22 from the femur axis, clear of the femur idler cheek's
                                  # sweep (r 18.4)
COXA_KNEE_EXIT_X = 53.0    # where the knee lead leaves the arm's lay-in slot outward, toward the hip loop: on the
                           # spine side of its tie pair (BUS_LEAD[1] / 2 + 0.25 clear of it), so it runs under the
                           # tie in the slot first and the tie closes round it
COXA_KNEE_TIE_X = 55.0     # centre x of the zip-tie slot pair through the arm that anchors the knee lead there
COXA_KNEE_TIE_Z = 8.0      # zip-tie slot pair (FEMUR_TIE_SLOT size) through the arm at COXA_KNEE_CABLE_X, centred
                           # this far either side of the lead line (z): the hip slack loop's coxa end. MIN_WALL of
                           # arm stays between each slot and the lead slot (BUS_CABLE_W)
COXA_TIE_Y = -12.0         # cable line of the clip points on the spine's inner face (the lead leaves the
                           # spine passage at y -17)
COXA_TIE_Z = (20.0, 28.0)  # zip-tie slot pairs through the spine above the roof (the clip points), centre z;
                           # slot size and spread from FEMUR_TIE_SLOT (slot width along the cable)
# The leg redesign's Task 8 (spec s7.3): windows, a rounded outline and crush ribs on the STS3250. Concept level: every
# window is laid out from the walls round it, and those come from the STS3250 placeholders (STS3250_GEOM, every value
# UNVERIFIED, through the pocket and pitch_stack they size), so final sizing waits for the STS3250's measurements
# (coxa_bracket._windows has the layout)
COXA_WINDOW_FRAME = MIN_WALL  # frame round each window (spec: >= 3 mm), from the walls and features it borders: in the
                              # spine below the roof the floor's top, the roof's underside, the plate's inner face and
                              # the bus lead's lay-in slot; above the roof the roof's top, the horn arm's underside, the
                              # bed face and the coxa lead's tie slots; in the roof the back case-screw pads and the
                              # buttress's foot, the plate's and the arm's inner faces and the roof's crush rib. Also
                              # the width of the diagonal strut that splits each spine window into two triangles
COXA_WINDOW_FILLET = FEMUR_WINDOW_FILLET  # the windows' inside fillets, as the femur's; past PRINT_OVERHANG_DEG
                                          # toward print-up (coxa -y) each runs on straight to a point or a short flat
COXA_EDGE_R = FEMUR_EDGE_R  # the long edges (along x) of the print-top face (coxa -y, the arm's outer face): the horn
                            # arm's top and underside, the roof's top, the floor's underside, the idler arm's top. Not
                            # the buttress's slope, which the spine's brace keeps full width to within 0.3 mm of its
                            # faces (test_spine_buttress_spans_the_width)
COXA_BED_CHAMFER = FEMUR_BED_CHAMFER  # 45 deg, the same edges on the bed face (coxa +y), so the first layer doesn't
                                      # flare
COXA_RIB_X = -5.0          # STS3250 servo x (0 on its output axis, + toward its far end) of the crush ribs' centres:
                           # at the output end (spec s7.3, R48), coxa x 85 (each rib x 82.5 to 87.5), on the
                           # placeholder housing's flat faces (its end at servo x -10.2, UNVERIFIED) and the roof's and
                           # the floor's whole wall, past the roof's window (its frame ends COXA_WINDOW_FRAME short of
                           # the ribs)
COXA_RIB_L = 5.0           # each rib's length along the STS3250's slide-in (coxa -x, as G1 has it), on the housing's
                           # mid-height (servo z -body[2] / 2), its lead-in at the +x end, where the housing enters.
                           # It prints lying down (the bracket prints on its plate face), so its apex is skewed
                           # CRUSH_RIB_SKEW toward print-up (coxa -y)
# The bracket's corner fillet and its case-screw fix (R65: the owner's choice 2026-12-04, "A with screw fix"; the
# bracket study's option A and its s6)
COXA_HORN_FILLET_R = 10.0  # a concave fillet under the horn arm where it meets the spine's inner face, tangent to the
                           # arm's underside (its toe has no corner): the study's 3-D FE put the bracket's weakest spot
                           # in that corner (x0.46 LC2 / x0.63 LC3 across the layers; x0.57 / x0.79 with it). Kept
                           # outside r = COXA_SPINE_X of the yaw axis, the body's nose disc's clearance as the spine's,
                           # so it is nothing at y = 0 and grows toward the two edges, where the hot spots are
COXA_HORN_FILLET_DROP = 6.0  # the fillet's depth below the arm's underside (z 38.15 to 32.15): the coxa lead runs up
                             # the spine's inner face to z 30.75 at y -12 (COXA_TIE_Y), 1.4 below it
COXA_CASE_SCREW_GRIP = 4.0   # printed material under the STS3250's case-screw heads in the bracket, from the housing's
                             # face (was the shared SERVO_SCREW_GRIP 3.0, which arm_base, body_top, body_servo_pad and
                             # the femur keep): the head's bearing x1.01 -> x1.35 (the study). On the plate it is the
                             # plate's whole thickness, so those two heads sit on its outer face, not counterbored. It
                             # takes 1 mm of the screw's engagement in the servo case, and the supplied screws' length
                             # is unverified (R13): check each still bites about 3 mm into the case, else use M2
                             # self-tappers 1 mm longer (cad/README)
COXA_CASE_SCREW_HOLE = 2.2   # the bracket's case-screw through-holes, snug (was the shared SERVO_SCREW_CLEAR 2.4), so
                             # the screws, not the crush ribs, carry the STS3250's reaction: the roof's strip at the
                             # rib holds x0.23 at LC2, the screw group >= x2.4 either way (the study's s6). A printed
                             # hole comes out about 0.1 under, so the supplied M2 self-tapper's 2.0 thread still
                             # clears it and its head clamps (the controller's ruling)

# --- Tibia (Task 9; the leg redesign's two pieces, spec s7.2) ---
# Tibia frame = the sim's tibia link at zero angle: origin on the knee axis, y along it, the
# tibia hanging along -z (perpendicular to the femur), x the way the foot swings at positive sim
# angles. The knee is the pitch stack (pitch_stack(STS3215_GEOM)) with the femur as holder and the
# tibia as rider: hub and horn cheek on the knee STS3215's horn, idler cheek on a 623 on the
# femur's axle. Two printed pieces: the yoke (part "tibia") from the knee, its cheeks running on as
# side walls joined by a web on the front face (a channel open at the back) leaning TIBIA_LEAN out to
# a solid end block, bolted at TIBIA_JOINT_S to the lattice shank (part "tibia_shank", below) that
# carries the spigot the TPU foot cap presses onto. The yoke prints on its front face: a plane
# tangent to the hub that runs to the shank's front at the seam (about 6.7 deg off the knee-foot
# chord, parallel to the yoke's lean).
TIBIA_FOLD_DEG = 30.0      # smallest knee angle (brief convention) the tibia is shaped for: between its cheeks
                           # it keeps PITCH_CLEVIS_CLEAR off the femur's flanks (FEMUR_HALF_H) from here to
                           # KNEE_RANGE_DEG[1]. The gait's checked poses need 26.8 since R67 (33 at the 180 mm
                           # tibia; the swing between them asks for more, decisions 8.1): below 30
                           # the margin is the measured one, not this clearance (the two-piece tibia meets the
                           # femur at about 17.5; the knee range row sweeps from KNEE_RANGE_DEG[0]); the CAD brief
                           # section 5 default of 20 is not reached
TIBIA_HALF_D = PITCH_HUB_D / 2  # = 12: the front face's distance from the knee axis (tangent to the hub, which
                           # rests on the bed in print); the back face is at x = -TIBIA_HALF_D
TIBIA_KNEE_R = 17.0        # cheek round ends about the knee axis: >= TIBIA_HALF_D * sqrt(2) = 16.97, so they meet
                           # the bed at PRINT_OVERHANG_DEG; MIN_WALL round the horn-screw counterbores (r 9.9)
TIBIA_WALL_T = 4.0         # the yoke's side walls (the channel's flanges): on the cheek planes, outer faces
                           # TIBIA_WALL_T outside the cheeks' inner faces, both sides at the idler's (the larger)
TIBIA_WEB_T = MIN_WALL     # web on the front face, between the side walls
TIBIA_END_BLOCK = 6.2      # the yoke's solid end block, s TIBIA_JOINT_S - 6.2 .. the seam (6.24 along the lean):
                           # the joint bolts' clearance holes and the key's pocket (3.15 deep) under the washers' seats
                           # on its upper face, 3.09 between the pocket's floor and that face (>= MIN_WALL: tibia.build
                           # refuses less). Lightened from 8 for the mass target (Task 6; spec s7.2's joint span is
                           # approximate): the bolts' heads sit at s 78.8, 1.8 nearer the shank, still on 16 mm screws
TIBIA_SIDE_WINDOW = (20.0, 55.0)  # s span of the rounded triangle in each side wall (spec s7.2), past the cheeks'
                           # round ends (TIBIA_KNEE_R) and above where the walls leave the cheek planes; its base on the
                           # front frame, its apex on the back one, so its two roofs stand under PRINT_OVERHANG_DEG
TIBIA_WEB_WINDOWS = ((20.0, 40.0), (47.0, 70.0))  # s spans of the front web's two inverted rounded triangles (spec
                           # s7.2), base toward the knee; the first starts MIN_WALL past the femur's sweep if that is
                           # further down, the second ends 7 short of the end block
TIBIA_WINDOW_R = 3.0       # the windows' inside fillets (as FEMUR_WINDOW_FILLET)
TIBIA_EDGE_R = 2.0         # the yoke's print-top long edges (the walls' back edges), spec s7.5: R 2-3
TIBIA_BED_CHAMFER = 1.0    # 45 deg, the yoke's bed-side long edges (the front face's), spec s7.5, so the first layer
                           # doesn't flare
HEX_KEY_D = 3.2            # the joint bolts' 2.5 mm hex key, swept round: its 2.9 mm corners plus slack
HEX_KEY_ARMS = (40.0, 20.0)  # a short-series 2.5 mm L key's long and short arms: the long one down the yoke's channel
                             # along a joint bolt, the short one out the open back
TIBIA_FOOT_BLOCK = 10.0    # the shank's foot block above the shoulder (hollow inside, Task 6); carries the spigot
TIBIA_SPIGOT_R = 9.0       # foot-cap spigot radius: FOOT_R - TIBIA_SPIGOT_R - FIT_PRESS / 2 = 2.9 of TPU round it.
                           # Flat on its bed side (the shank's bed plane), with a 45 deg hull (tibia_shank.spigot_solid)
TIBIA_SPIGOT_L = 16.0      # spigot's round length: shoulder to the foot centre, where its 45 deg end cone starts
TIBIA_CAP_BOLT_SEAT = 8.5  # the cap cross-bolt's head seat off the foot axis, along the shank's bed normal (print-up):
                           # a counterbore floor inside the spigot's round (8.52 across the head), so the head bears
                           # on PETG and sits in the cap's hole 0.5 under its surface, retaining it
TIBIA_CLIP_Z = -30.0       # cable clip: a zip-tie tunnel (FEMUR_TIE_SLOT width x height) through a boss on the
                           # idler wall's outer face, MIN_WALL bar outside it; centre z
FOOT_CAP_WALL_MIN = 2.0    # TPU foot cap walls round its socket (Task 9 brief: >= 2 mm). Deliberate exception to
                           # MIN_WALL, which is for PETG: the cap is TPU and is sized by FOOT_R round the spigot

# --- Bus cable and the leg sweep (Task 10, R25) ---
# Keep-out envelopes for the daisy-chained bus (cad.leg): a plug on each servo connector, the leads
# along the leg, a slack loop beside each pitch joint. None of these are measured.
BUS_PLUG = (5.0, 10.1, 6.0)   # one 3-pin bus plug, servo frame: across the connector pocket (x), along it (y; two
                              # side by side fill the 20.2 pocket from cable_exit), proud of the pocket's mouth along
                              # -z, the lead's strain relief included. ESTIMATE, unmeasured: a 2.5 mm pitch crimp
                              # housing (Molex 5264 style), about 7.5 long with 1.5 of it in the pocket
BUS_LEAD = (4.2, 1.5)         # flat 3-wire bus lead, width x thickness: three ~1.4 mm 24 AWG wires side by side
                              # (estimate)
BUS_CABLE_W = BUS_PLUG[0] + 1.0  # = 6: bus-lead groove and slot width, so a plug lays in sideways (R28); the
                              # grooves and slots hold a BUS_LEAD flat (two stacked in the coxa bracket's)
BUS_LEAD_BEND_R = 2.0         # centreline radius where a lead turns off its plug's rear (estimate: inner radius
                              # about one wire diameter)
CABLE_LOOP_GAP = 1.0          # the slack loop keep-out (CABLE_LOOP_D) off the rider's idler cheek outer face
COLLISION_VOL = 1.0           # mm^3: intersection volume above this is a collision (plan, Global Constraints)
ROM_RESOLUTION_DEG = 0.5      # cad.leg.rom_report refines a coupled limit to this
KNEE_MIN_AT_FEMUR_MIN = 36.5  # R27, measured (cad.checks.r27_knee_floor): with the femur at FEMUR_RANGE_DEG[0] the
                              # knee folds only to this; below it the 210 mm tibia's foot meets the body's bottom
                              # plate (R67; 34.5 at 180 mm, set by the leg). The leg alone folds to 33.5; below it the
                              # shank's foot end runs into the coxa bracket's yaw idler arm under the yaw axis. Not a
                              # gait pose; the sim's per-joint ranges can't express it. The rows "knee floor at the
                              # femur's floor (R27)" (the leg) and "R27 boundary pose vs body" print the value to set
                              # when it no longer holds

# --- Body (Task 11) ---
# Body frame: x forward, y left, z up, z = 0 at the femur axes. The hips and the legs' outward
# directions are hexapod.config.leg_mounts (cad.body.hip_location gives each leg frame). At each hip
# the yaw stack (pitch_stack(STS3215_GEOM) on end, COXA_SERVO_Z) sets the plates: the bottom plate
# is the holder arm, z -11.85..-4.85 (the coxa axle's nut in a side-loaded slot, R21), the top plate
# the holder plate on the coxa housing, z 33.15..37.15 (its hub slot open outward, R19). Both are
# flat sheets, each printed on its top face; the walls between them hang from the top plate and are bolted to the
# bottom one (the closed box, cad.body_walls).
BODY_LEG_CLEAR = PITCH_AXIAL_GAP  # the plates keep this far (plan view) off every leg's swept bracket,
                                  # STS3250 and femur over COXA_RANGE_DEG: r 37.48 where the spine passes
BODY_HIP_COLLAR_R = 22.0   # each plate's lobe round a hip keeps a collar this far from the yaw axis (past the coxa
                           # axle's nut slot and the case screws' pads), plus a tab round the coxa lead's tie (no fan
                           # over its slack loop since 2026-12-04, the user's choice: the lead is zip-tied)
BODY_LOBE_FILLET_R = 5.0   # the lobe's concave corners (collar to tie tab) are rounded to this radius
BODY_TIE_TAB_WALL = MIN_WALL + 1.0  # = 4: the tie tab is the coxa lead's two tie slots' rectangle grown by this, so
                                    # the slots keep MIN_WALL to the plates' edge with a mm to spare
BODY_FRONT_X, BODY_REAR_X = 118.0, -131.0  # the plates' x extent (bed fit: 249 mm), front at the arm pad, rear at
                                           # the battery bay's floor; the legs' sweeps trim the corners
BODY_HALF_W = 124.5        # the plates' y bound (bed fit: 249 mm); since 2026-12-04 nothing reaches it: the LR and
                           # RF hips' tie tabs set the plates' width, 246.5
BODY_BOTTOM_RIM = 6.0      # bottom plate rim round its lightening windows and thinned floor, and its webs: the
                           # isogrid's ribs between its windows (2 MIN_WALL; over the shell model's MESH sqrt 2, 5.7,
                           # so it reads every rib as an unbroken chain of cells at any angle)
BODY_PLUG_WINDOW_WALL = BODY_BOTTOM_RIM  # = 6: each lobe keeps a tab round the coxa plug window (cad.body.plug_window:
                           # the window grown by this), so the window keeps the plate's rim rule to the edge and the
                           # lobe holding the coxa idler axle joins the plate on both sides of it. Without it the
                           # corner hips' windows met the edge (the user's call, 2026-12-04: the collar alone left LF's
                           # lobe on a 1.2 mm sliver)
BODY_BOTTOM_THIN = 4.0    # bottom plate thickness (MIN_WALL + 1) away from the hip cores, the wall bolts' and the
                           # rail's pads, the IMU, the fuse panel's lap, its rim and webs: its underside steps up
                           # there, the top face stays flat
BODY_BOTTOM_THIN_MIN_W = MIN_WALL  # the thinned floor leaves out any part of it narrower than this (it stays full
                           # thickness there: no slivers of pocket), whatever its area
BODY_TOP_WEB = 8.0         # top plate rim round its lightening windows and its webs: the isogrid's ribs between its
                           # windows; and its rim round W4 (spec section 2: the plate stays whole over the bay walls)
BODY_HIP_MARGIN = MIN_WALL  # both plates stay whole this far round each hip's keep zone (cad.body.hip_keep: the
                            # nose ahead of the hip axis, the coxa servo's footprint and case-screw pads, and on
                            # the bottom plate the coxa lead and the body lead's groove), so their lightening
                            # windows keep clear of the yaw joint
BODY_HIP_CORE_MARGIN = MIN_WALL  # the bottom plate stays full thickness this far round each yaw-stack feature at a hip
                            # (cad.body.hip_core: the axle's boss and nut slot with its channel, the coxa lead's tie
                            # and strap channel, the plug window, the lead groove, the case screws' counterbores);
                            # elsewhere it is thinned to BODY_BOTTOM_THIN (spec 2026-12-02 section 4)
# Isogrid lightening windows (spec 2026-12-02 section 4, cad.body.isogrid_windows), placed zone by zone by the body
# stiffness check (window_search; the build never runs it). The ribs between windows are each plate's web rule
# (BODY_BOTTOM_RIM, BODY_TOP_WEB); windows keep MIN_WALL off every fixing, opening, wall and keep-out (BR37)
BODY_ISOGRID_PITCH = 75.0  # the triangles' side between rib centre lines, picked by geometry (BR37): every zone
                           # windowed, the most window area over both plates (ties to the smaller): 3387 mm^2 at 50,
                           # 4787 at 60, 6947 at 75. Narrow zones clip the cells, so the bigger cells keep more pieces
                           # over the 400 mm^2 a window needs (cad.body._MIN_WINDOW)
BODY_WINDOW_FILLET_R = 3.0  # every window's corners rounded to at least this, after clipping too (BR5)
# The plates' windowed zones (cad.body.window_zones names): window_search's result (2026-12-03, pitch 75): every zone
# on passes every row (twist 3.42 x, 20.3 g off the plates); only the top's main box and the bottom's bay floor hold a
# window today; the others are on but cut nothing
BODY_TOP_WINDOW_ZONES = ("noses", "tab", "side boxes", "main box")
BODY_BOTTOM_WINDOW_ZONES = ("bay floor", "noses", "tab", "side boxes")
# Arm pad (brief section 6): ARM_MOUNT_HOLES x M3_CLEAR on the ARM_MOUNT_PITCH square, on the top plate
ARM_PAD_X = 90.0           # pad centre x (y = 0), level with the front hips
ARM_PAD_T = 8.0            # top plate thickness under the pad: an M3 nut pocket from its underside under each hole
                           # keeps M3_NUT_WALL above it (arm_base's M3 screws are in the BOM; the kit's own screws aren't)
ARM_PAD_HALF = float(math.ceil(ARM_MOUNT_PITCH / 2 + (M3_NUT_AF + 2 * M3_NUT_WALL) / math.sqrt(3)))
                           # = 26: half-size of that thickened square: ARM_MOUNT_PITCH / 2 + the walled nut hex's
                           # corner, (M3_NUT_AF + 2 M3_NUT_WALL) / sqrt(3) = 25.66, rounded up; its ribs are W2's
                           # nose sides either side (ARM_PAD_RIB_Y)
ARM_PASS_D = 20.0          # cable pass-through for the arm, through the pad's centre into the body
ARM_KEEPOUT = (80.0, 80.0, 150.0)  # box kept free above the arm pad (x, y, z), centred on the pad, standing on its top
                                   # face (brief: keep the area free of other components)
# SO-101 arm checks and pick task (docs/superpowers/specs/2026-12-02-so101-arm-design.md)
ARM_SWEEP_CLEAR = 2.0      # mm: the swept arm clears everything under and beside it by this (spec D2 sweep check)
ARM_STOW_CLEAR = 3.0       # mm: the stowed arm clears the body, deck, Jetson and legs by this (spec D5)
ARM_STOW_TORQUE_FRAC = 0.25  # fraction of each arm servo's sustained torque the stowed arm may need to hold itself (spec D5)
ARM_STOW_HALF_Y = 60.0     # mm: every stowed arm part stays within |y| <= this (spec D5)
ARM_STOW_DEG = (0.0, -70.0, 45.0, -95.0, 0.0, -10.0)   # measured (cad.arm.stow_search): the stowed arm's
                           # joint angles, deg (shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll,
                           # gripper; spec D5), the gripper closed. test_stow_is_the_search_result re-runs it
ARM_PICK_X = (260.0, 340.0)  # mm: pick zone, ground points in the body frame x (27 to 107 mm ahead of the front feet; spec D6)
ARM_PICK_Y = (-60.0, 60.0)   # mm: pick zone, y
ARM_PICK_GRID = 5          # the reach check's grid is ARM_PICK_GRID x ARM_PICK_GRID over the zone
ARM_PICK_TOOL_Z = 20.0     # mm: the height above the ground of the held item's centre (the grasp point) at the pick,
                           # where the reach check (grasp_ik) and the pick hold it
ARM_PICK_TILT_MAX_DEG = 30.0  # deg: the gripper points within this of straight down at the pick
ARM_IK_TOL = 2.0           # mm: the reach check's IK position error limit
ARM_LIFT_SERVO = "sts3250"  # the arm's shoulder-lift servo (a VENDOR key; spec S1 of the 2026-12-02 grip and STS3250
                           # design, from the user's parts sheet); the other five are the official model's STS3215
ARM_ITEM_MASS_G = 150.0    # g: the item held at the tool point (a drink bottle, a few cans)
ARM_ITEM_SIZE = (60.0, 40.0, 40.0)  # mm: the item, a free box on the ground
ARM_PICK_MARGIN = 50.0     # mm: while picking, the CoM projects at least this far inside the six-foot support polygon
ARM_PICK_DRIFT = 5.0       # mm: the scripted pick keeps the body within this of where it started
ARM_PICK_TILT_DEG = 2.0    # deg: and within this of its starting tilt
ARM_LIFT = 80.0            # mm: the scripted pick lifts the item this far
ARM_GRASP_RADIUS = 15.0    # mm: the grasp weld turns on only with the tool point this close to the item's centre
ARM_BASE_EST_G = 100.0     # g: the arm base's mass in estimate mode only (no CAD mass properties for it)
# SO-101 arm base (spec D2; cad.arm places the arm, cad.parts.arm_base and arm_base_collar hold its pan STS3215). The
# arm frame of these comments: origin on the pan output (the official shoulder frame, on the pan servo's horn face),
# x forward (the arm's direction at pan 0), y left, z up. The pan servo stands output up, its far end toward -x, so
# its servo x is the arm's -x
ARM_BASE_PAN_Z = 54.2      # measured (cad.arm.lowest_pan_z): the pan output above BODY_TOP_Z, the lowest (to 0.1 mm) at
                           # which the shoulder sweep clears: the bracket's lower arm reaches 46.2 below the output,
                           # ARM_SWEEP_CLEAR over the flange. The row "arm shoulder sweep clears (D2)" fails when it
                           # no longer clears
ARM_PAN_RANGE_DEG = 104.0  # measured (cad.arm.pan_range_that_clears): the shoulder pan's range is +- this, the largest
                           # (whole deg, at most the official 110) the sweep clears: one degree past it the bracket's
                           # lower arm touches the pan servo's own connector pins (STS3215 STEP; the stock arm's fit).
                           # An upper bound: the plugs fitted over those pins (BUS_PLUG, unmeasured) aren't in the
                           # sweep; the row "arm pan servo plugs vs shoulder (BUS_PLUG estimate)" reports them
ARM_BASE_REAR_X = ARM_PAD_X - ARM_KEEPOUT[0] / 2   # = 50: the base's rear face (body x), the arm keep-out's rear edge,
                           # 1 mm ahead of the deck (DECK_FRONT_X)
ARM_BASE_FLANGE_T = M3_HEAD_H + MIN_WALL   # = 6: the flange on the pad; its four M3 heads counterbored flush, MIN_WALL
                           # of flange under them
ARM_PAN_HOUSING = (35.2, 12.4)   # measured (STS3215 STEP): the housing's far end (servo x) and half-width; the
                           # datasheet's body gives 35.0 and 12.35. Its near end is shaft_from_end
ARM_PAN_SEAT_X = 29.9      # measured (STS3215 STEP): the servo x where the bottom cover's raised middle ends; from
                           # there to the far end the underside is flat at the bottom case holes' mouths, where the
                           # tower seats it
ARM_PAN_COVER_DEPTH = 34.7  # measured (STS3215 STEP): the bottom cover's underside below the housing top; the tower
                           # steps down under it, SERVO_CLEAR clear, ahead of ARM_PAN_SEAT_X + SERVO_CLEAR
ARM_PAN_BOTTOM_CHAMFER = 1.5  # measured (STS3215 STEP), mm: the housing's bottom-edge chamfer, on its sides and far end;
                              # it is full width only from 1.49 above its underside (the seat), so the tower's crush
                              # ribs end this far above the seat (G1)
ARM_TOWER_FRONT = STS3215_GEOM.case_holes[6][0] - SERVO_SCREW_CBORE_D / 2 - MIN_WALL
                           # = 27.55: the tower behind the pan servo rises from the flange this far behind the pan axis
                           # (servo x) and back: MIN_WALL ahead of the far-end case screws' counterbores (their heads
                           # under the tower, driven from below before the base goes on the pad)
ARM_COLLAR_Z = (-26.0, -8.0)  # the collar's underside and top (arm z), the tower's top under it: inside the stock
                              # holder's envelope and ARM_SWEEP_CLEAR or more inside the bracket's arms (its lower arm's
                              # top 35, its upper arm's lip 3 below the pan output)
ARM_COLLAR_R = 20.5        # the collar's outline round the pan axis ahead of it (the output end): the bracket's side
                           # wall sweeps 22.8 from the axis (STEP) there, less ARM_SWEEP_CLEAR, rounded down
ARM_COLLAR_BOLT_Y = ARM_PAN_HOUSING[1] + SERVO_CLEAR + M3_CLEAR / 2 + MIN_WALL
                           # = 17.6: the collar's two through-bolts beside the servo (y +-), MIN_WALL off its pocket;
                           # the collar keeps MIN_WALL round them (22.3, inside the stock holder's -22.45)
ARM_COLLAR_ENVELOPE = ((-66.0, 14.2), (-22.45, 25.2), (-26.7, 4.7))
                           # measured (test_collar_envelope_is_the_stock_holders): the stock Base_motor_holder_SO101's
                           # bounding box in the arm frame, (x0, x1), (y0, y1), (z0, z1), rounded outward to 0.01; the
                           # collar stays inside it (spec D2)
# The pan servo's crush ribs (G1 of the 2026-12-02 grip and STS3250 design; cad.parts.crush_rib): thin vertical ribs on
# the tower's and the collar's pocket walls, across the SERVO_CLEAR gap and FIT_CRUSH into the housing, so the servo is
# held with no play. They run along the insertion direction, so they print upright (the tower's end short of its seat in
# CRUSH_RIB_H ledges, short bridges); each lies on a flat face of the housing (STS3215 STEP), the far end held by the
# tower's, the output end by the collar's
CRUSH_RIB_W = 1.0          # a rib's root width on its wall (G1): 2 PRINT_LINE_W (0.84), rounded up. Deliberate MIN_WALL
                           # exception (G1): the ribs are crushed by design
CRUSH_RIB_H = SERVO_CLEAR + FIT_CRUSH   # = 0.7: a rib's apex off its wall (G1), its section a triangle
CRUSH_RIB_LEAD = 2.0       # a rib's lead-in at the end the mating part enters (G1): its apex rises from the wall to
                           # CRUSH_RIB_H over this length, so the servo (or the collar over it) starts square. The
                           # collar prints with its lead-ins on the bed: atan(0.7 / 2) = 19 deg off vertical, inside
                           # PRINT_OVERHANG_DEG
CRUSH_RIB_SKEW = CRUSH_RIB_H * math.tan(math.radians(PRINT_OVERHANG_DEG)) - CRUSH_RIB_W / 2
                           # = 0.2: how far a rib that prints lying down (running across print-up on a standing wall:
                           # the coxa bracket's, along the STS3250's slide-in) shifts its apex from its root's centre
                           # toward print-up (crush_rib.Rib.skew), so its down-facing flank drops CRUSH_RIB_H over
                           # CRUSH_RIB_H, PRINT_OVERHANG_DEG from vertical; centred, it would be atan(0.7 / 0.5) =
                           # 54.5 deg. Its width at every height is the centred rib's, so its crush is too
CRUSH_RIB_FLOW_MPA = 50.0  # MPa: the pressure a crushed PETG rib stands at on the face it was flattened against, so
                           # its standing preload is its crushed area (crush_rib.contact) x this (crush_rib.preload). An
                           # estimate, the final review's figure: about printed PETG's tensile yield (the Prusament
                           # datasheet v1.1: 47 +- 2 MPa horizontal, 50 +- 1 vertical). A wedge flattened under
                           # constraint can stand somewhat higher; creep relaxes it over time. PLATE_ROW counts it
ARM_COLLAR_RIB_X = (0.0, 15.0)   # measured (STS3215 STEP; G1's crush check): the collar's side ribs, servo x, on each
                                 # side's flat housing face
ARM_COLLAR_RIB_Y = (-6.0, 6.0)   # measured (STS3215 STEP; G1's crush check): the collar's near-end ribs, arm y, on the
                                 # housing's near (output) end face, shaft_from_end ahead of the axis
ARM_TOWER_RIB_X = (29.5, 32.5)   # measured (STS3215 STEP; G1's crush check): the tower's side-wall ribs, servo x, on each
                                 # side's flat housing face. Not 33.5: that rib's root (33.0 to 34.0) straddled the far
                                 # end's corner round, which starts at about 33.2
ARM_TOWER_RIB_Y = (-9.0, -5.0, 5.0, 9.0)  # measured (STS3215 STEP; G1's crush check): the tower's rear-wall ribs, arm
                                          # y, on the housing's far end face, two either side of the bus lead's slot
                                          # (BUS_CABLE_W)
ARM_PAN_TURN_R = STS3215_GEOM.horn_d / 2 + PITCH_HORN_CLEAR   # = 10.5: the pan servo's horns turn with the shoulder:
                           # the sweep leaves its STEP out within this of the axis above ARM_PAN_HORN_UNDER and below
                           # ARM_PAN_IDLER_TOP, and checks the rest, its housing, for contact
ARM_PAN_HORN_UNDER = 0.8   # measured (STS3215 STEP): the horn disc's underside below the housing top
ARM_PAN_IDLER_TOP = 32.6   # measured (STS3215 STEP): the rear idler horn's top face below the housing top
ARM_COLLISION = {          # measured (fit from the official collision meshes, group 3): the SO-101 links' collision
                           # shapes for the sim (spec D1), mm in each link's frame, ("box", (hx, hy, hz), (x, y, z),
                           # (w, x, y, z)) or ("capsule", r, (x0, y0, z0), (x1, y1, z1)). The fit: each mesh's bounding
                           # box in its link's frame (every official mesh pose is quarter turns there, so the boxes are
                           # square to it), its centre to the nearest 0.1 and its half-sizes up to the 0.1 that still
                           # covers. The two jaws' meshes are split across their length where the two boxes' volume is
                           # least (finger, root), which leaves the gap between the jaws open for the grasp.
                           # test_collision_primitives_cover_the_meshes re-measures: every vertex within 1 mm (all
                           # inside), the volume at most 2.5 x the meshes' hulls (1.26). The stock base has none: the
                           # hexapod's arm base replaces it
    "shoulder": (
        ("box", (12.5, 19.9, 22.8), (-30.4, 0.0, -41.7), (1.0, 0.0, 0.0, 0.0)),     # the shoulder-lift STS3215
        ("box", (19.1, 27.6, 14.1), (-31.6, 1.2, -24.0), (1.0, 0.0, 0.0, 0.0)),     # its holder
        ("box", (30.0, 23.1, 42.1), (-17.7, 0.0, 4.1), (1.0, 0.0, 0.0, 0.0)),      # the bracket (rotation_pitch)
    ),
    "upper_arm": (
        ("box", (12.5, 22.8, 19.9), (-112.6, -15.5, 18.3), (1.0, 0.0, 0.0, 0.0)),  # the elbow STS3215
        ("box", (71.1, 12.3, 33.7), (-59.1, -0.2, 20.1), (1.0, 0.0, 0.0, 0.0)),    # the upper arm
    ),
    "lower_arm": (
        ("box", (65.4, 12.1, 32.3), (-53.3, 0.0, 20.2), (1.0, 0.0, 0.0, 0.0)),     # the lower arm (under_arm)
        ("box", (14.1, 18.5, 28.3), (-104.7, 3.5, 20.0), (1.0, 0.0, 0.0, 0.0)),    # the wrist servo's holder
        ("box", (22.8, 12.5, 19.9), (-122.4, 5.2, 18.3), (1.0, 0.0, 0.0, 0.0)),    # the wrist-flex STS3215
    ),
    "wrist": (
        ("box", (12.5, 19.9, 22.8), (0.0, -42.8, 30.6), (1.0, 0.0, 0.0, 0.0)),     # the wrist-roll STS3215
        ("box", (17.9, 39.0, 31.2), (-2.2, -26.9, 22.1), (1.0, 0.0, 0.0, 0.0)),    # the wrist (wrist_roll_pitch)
    ),
    "gripper": (
        ("box", (22.8, 19.9, 12.5), (7.7, 0.5, -23.4), (1.0, 0.0, 0.0, 0.0)),      # the gripper STS3215
        ("box", (13.7, 14.4, 33.6), (-21.5, -0.2, -70.9), (1.0, 0.0, 0.0, 0.0)),   # the fixed jaw: finger
        ("box", (32.6, 26.1, 19.1), (-2.6, -2.0, -18.1), (1.0, 0.0, 0.0, 0.0)),    # root (wrist_roll_follower)
    ),
    "moving_jaw_so101_v1": (
        ("box", (9.5, 25.2, 9.6), (-2.9, -56.9, 19.0), (1.0, 0.0, 0.0, 0.0)),      # the moving jaw: finger
        ("box", (10.0, 19.9, 24.1), (0.0, -9.9, 18.9), (1.0, 0.0, 0.0, 0.0)),      # root
    ),
}
ARM_LIFT_SERVO_AT = ARM_COLLISION["shoulder"][0][2]  # mm, the shoulder link's frame: the shoulder-lift servo's box
                           # centre, where the STS3250's extra mass sits (cad.so101.links, spec S1)
# The closed box (spec 2026-12-02 §1-§2, cad.body_walls): walls between the plates, hung from the top plate (printed
# with it, walls up) and bolted from below into the bottom plate, M3s up into nut slots in bosses at their feet (R21,
# R24); the deck posts' M3s and W4's spare bolts come down into bosses under the top plate
BODY_WALL_T = MIN_WALL     # = 3: every wall's thickness
BODY_WALLS = (("W1", 25.0, 50.2, 48, 51, True, True), ("W1", 50.2, 68, 48, 51, True, True),
              ("W2", 65, 118, 36.5, 39.5, True, True), ("W2", 115, 118, -39.5, 39.5, False, True),
              ("W3", -12, -9, -51, 51, False, True), ("W4", -90, -50.2, 56, 59, True, True),
              ("W4", -50.2, -25.0, 56, 59, True, True),
              ("W5", -50.2, -25.0, 79, 82, True, True), ("W6", 25.0, 50.2, 79, 82, True, True),
              ("W7", 25.0, 28.0, 51, 79, True, True), ("W7", -28.0, -25.0, 59, 79, True, True))
                           # (name, x0, x1, y0, y1, mirrored, lattice): each wall's footprint, body frame (the spec's §1
                           # table), in segments; a mirrored one stands at -y too. lattice: its web is a lattice
                           # (BODY_LATTICE_*), False where it stays solid (spec §2's fallback). W1 the main box's sides
                           # from the front side box on; W2 its nose round the arm pad (sides along the front tab's
                           # edges, the front wall); W3 its rear diaphragm, with the door; W4 the bay walls, from -90
                           # (where the trimmed outline still carries them) to the rear side box's front; W5, W6 the
                           # side boxes' outer walls; W7 their end walls at the middle hips, at x +-(25..28) so one boss
                           # at each W5/W6 corner clears the middle legs' coxa leads (BR23). W1 and W4 are split at
                           # the side boxes' bounds (W6's and W5's x), so each segment outside the side boxes is a row
                           # the wall search may cut; a wall's collinear segments that meet are one wall
                           # (cad.body_walls.walls). Task 9c's wall search (python -m cad.body_stiffness --search-walls,
                           # 2026-12-04) cut W1 behind the front side box (x -12..25, 6.3 g), W4 ahead of the rear one
                           # (x -25..-16, 1.8 g) and W2's jog (x 65..68, y 36.5..51); it cut W1 ahead of the side box
                           # (x 50.2..68) too, put back: that left W1's front end with no foot bolt (BR18)
BODY_MAIN_BOX_REAR_X = next(x0 for name, x0, *_ in BODY_WALLS if name == "W3")
                           # = -12: W3's rear face, the main box's rear end. W3's two end bolts (BODY_WALL_BOSS_MIN,
                           # flush with it; W1 no longer reaches them: the wall search cut it at x -12..25) and the
                           # window zones (cad.body.window_zones) stand on it, so they stay where they are if W3 is cut
BODY_MAIN_BOX_NOSE_X = 65.0  # where the main box steps in to its nose round the arm pad; the window zones stand on it.
                           # Pinned: it was W2's jog's rear face (next(x0 for name, x0, x1, y0, y1, *_ in BODY_WALLS
                           # if name == "W2" and x1 - x0 < y1 - y0 and y0 > 0), the jog x 65..68 y 36.5..51), which
                           # the wall search cut (Task 9c)
ARM_PAD_RIB_Y = next((y0 + y1) / 2 for name, x0, x1, y0, y1, *_ in BODY_WALLS if name == "W2" and x1 - x0 > y1 - y0)
                           # = 38: the arm pad's ribs, W2's nose sides' centre lines (y +-)
BODY_FRONT_TAB_Y = next(y1 for name, x0, x1, y0, y1, *_ in BODY_WALLS if name == "W2" and x1 - x0 > y1 - y0)
                           # = 39.5: half-width of the plates' tab ahead of the front hips, carrying the arm pad: W2's
                           # nose sides flange its edges, flush with their outer faces
BODY_ARCH_CLEAR = 0.5      # an arch at a wall's foot clears the lead or servo pad it passes over by this, all round
BODY_WALL_BOLT_PITCH = 50.0  # foot bolts at most this far apart along a wall (spec §2: "no more than about 50 mm")
BODY_WALL_BOSS = (12.0, 12.0)  # a wall bolt's boss in plan, along x across its wall: its nut slot's walled hex is
                               # 11.32 across its corners along the channel (BODY_WALL_BOSS_MIN[0]: the slot's faces
                               # reach that far both ways) and 9.8 across it; 12 is the 11.32 plus print tolerance, and
                               # square, so the channel may run either way (BR22)
BODY_WALL_BOSS_MIN = (2 * (M3_NUT_AF + 2 * M3_NUT_WALL) / math.sqrt(3), M3_NUT_AF + 2 * M3_NUT_WALL)
                           # = 11.32 x 9.8: the least boss that keeps M3_NUT_WALL round a nut (its walled hex across
                           # corners x across flats), the long way along its slot's channel, so the channel runs along
                           # its wall. Only where BODY_WALL_BOSS has no room: W3's two ends (the battery rail's front
                           # stop is 0.5 behind W3, the middle servo pads and the middle legs' leads are beside it;
                           # BR17) and each W4's rear end and middle bolts (BR22: the rear servo, its pad,
                           # the idler arm and the corner leg's riser leave no room for 12 across)
BODY_WALL_BOSS_H = (PITCH_ARM_T - M3_NUT_DEPTH) / 2 + M3_NUT_DEPTH + M3_NUT_WALL
                           # = 6.9: a boss's height, up from a wall's foot or down from the top plate's underside: the
                           # yaw stack's 2.1 mm face toward the bolt's head (R24), the side-loaded nut slot (R21) and
                           # M3_NUT_WALL past it. A foot boss tapers back to its walls at PRINT_OVERHANG_DEG above that
                           # (the foot is the wall's free end in print). The foot bolts (M3 x 10) end 6 above the foot.
                           # Under the top plate the slot sits the other way up: M3_NUT_WALL under it, the 2.1 mm face
                           # over it, then the plate
BODY_WALL_FOOT_BOLTS = (
    ("W1", 26.5, 49.5, True, (0, -1), BODY_WALL_BOSS),     # W7a's foot and W1's rear end (a T junction before Task 9c
                                                           # cut W1 behind it): centred; its channel inboard, W7a stands
                                                           # outboard
    ("W1", 66.5, 49.5, True, (0, 1), BODY_WALL_BOSS),      # W1's front end (the W1/jog corner before Task 9c cut the
                                                           # jog), centred; its channel outboard
    ("W2", 66.5, 38.0, True, (-1, 0), BODY_WALL_BOSS),     # the nose side's rear end (the jog/nose corner before Task 9c
                                                           # cut the jog), on the jog's old line; its channel inboard, the
                                                           # nose side runs forward
    ("W2", 112.0, 33.5, True, (-1, 0), BODY_WALL_BOSS),    # the nose/front wall corner, flush with the plates' front
                                                           # edge and the tab's edge; its channel inboard
    ("W2", 112.0, 0.0, False, (-1, 0), BODY_WALL_BOSS),    # the front wall's middle, flush with the plates' front edge
    ("W3", -6.0, 32.0, False, (1, 0), BODY_WALL_BOSS),     # W3's +y stretch, flush with its rear face (the rail's front
                                                           # stop is behind it), between the IMU (y 23) and LM's riser
                                                           # (y 41.25), 3 clear of each; its channel forward
    ("W4", -52.0, 61.9, True, (1, 0), BODY_WALL_BOSS_MIN),  # W4's middle, between the rear servo's pad (1.5 behind)
                                                           # and W7b; its channel forward along W4, just clear of W4's
                                                           # outer face (59 + M3_NUT_AF / 2). 9.8 across, its spare's
                                                           # boss stays 1.5 off the LR riser's plug (12 would reach it).
                                                           # (cad.body_walls adds W4's rear-end bolt, flush with the end
                                                           # and the bay's edge, its channel out of the end: that channel
                                                           # is not beside W4. 5.8 wide on the boss's centre, 4.9 off the
                                                           # bay's edge, it cuts 1.0 into W4's footprint and leaves a 2.0
                                                           # bay-side skin, which passes the nut-wall check)
    ("W4", -26.5, 62.0, True, (0, -1), BODY_WALL_BOSS),    # W7b's foot, flush with the bay's edge; its channel into the
                                                           # bay, W7b stands outboard
    ("W5", -31.0, 80.5, True, (0, 1), BODY_WALL_BOSS),     # the W5/W7b corner, centred; its channel outboard
    ("W6", 31.0, 80.5, True, (0, 1), BODY_WALL_BOSS))      # the W6/W7a corner, centred; its channel outboard
                           # (wall, x, y, mirrored, channel, boss): the foot bolts at each wall's ends and junctions and
                           # at most BODY_WALL_BOLT_PITCH apart (cad.body_walls adds W3's two ends', each W4's rear
                           # end's and the deck posts' columns). channel: the way the nut slot's channel runs (plan, at
                           # +y), across the wall on the boss's free side where the boss is BODY_WALL_BOSS (BR21,
                           # BR22), along it where it is BODY_WALL_BOSS_MIN. boss: its size round the point, along x
                           # across its wall: centred on the wall, or flush with one face, 4.5 off its line, where a
                           # centred one would meet the plates' edge, a part or a keep-out (BR18). A mirrored one
                           # stands at -y too, its channel mirrored
BODY_SPARE_BOLTS = 3       # bolt points along each W4 for approach B (a later deck bolted down onto the top plate
                           # over them), over its foot bolts: a clearance hole through the top plate into a nut slot in
                           # a boss under it. Approach A puts no bolts in them, so the BOM lists none
# The walls' lattice webs (spec §2, cad.body_walls.lattice_openings): a row of diamond openings (squares turned 45 deg)
# at each wall's mid-height, so its web is +-45 deg struts between solid strips along its top and foot. Their edges
# slope at PRINT_OVERHANG_DEG, so they print walls-up without supports. CELL and KEEP are tuned down from the plan's
# start (24, 6), which leaves room for only W1's two openings: 20 and 3 open the most (11 openings, 6.6 cm^3; BR29)
BODY_LATTICE_CELL = 20.0   # an opening's size across (both diagonals: along the wall and up it)
BODY_LATTICE_STRUT = MIN_WALL  # = 3: the 45 deg struts between neighbouring openings, across (their gap / sqrt 2)
BODY_LATTICE_RIM = 6.0     # the solid strips along each wall's top and foot are at least this deep
BODY_LATTICE_KEEP = MIN_WALL  # = 3: no opening comes within this of a boss (its shoulder and its nut channel's way out
                           # included), a wall's end, a junction, an arch or W3's door
# Battery bay (Task 12 fits the rail and latch): the pack slides out along -x between the rear legs
BATT_CLEAR = 1.0           # each side of the pack
BATT_BAY_FRONT_X = -17.0   # the bay's front end: the middle hips' coxa servos and their pads stand at |y| >= 51.95
                           # within x +-15.5, inside the pack's half-width
# Coxa lead's yaw crossing (R25; the lead runs up the bracket spine's inner face to z 30.75, Task 10).
# Body side, leg frame: from the coxa STS3215's plug 0 the lead turns in the plug window, runs out
# along the servo's -y flank on the bottom plate, is tied there through the plate past the servo's
# near end, and rises into a slack loop that reaches the spine over the coxa range. Since 2026-12-04 the plates
# don't cover the loop (no fan, the user's choice): it hangs free between this tie and the spine's (COXA_TIE_Z)
COXA_LEAD_Y = -15.5        # the lead's line along the coxa servo's -y flank (the spine's tie side, COXA_TIE_Y): its
                           # tie slots 6.5 either side keep MIN_WALL off the coxa axle's nut slot channel
COXA_LEAD_TIE_X = 13.0     # centre x of the body-side tie pair (FEMUR_TIE_SLOT size) through the bottom plate, past
                           # the servo's near end (10.2 + SERVO_CLEAR), in the lobe's tie tab (BODY_TIE_TAB_WALL)
TIE_STRAP_RECESS = 1.5     # strap channel in a plate's underside between a tie pair's slots: a zip tie's strap
                           # (about 1.1 thick, estimate) lies flush, clear of the bracket's idler arm 1.15 below
COXA_LOOP_R = (18.0, COXA_SPINE_X - PITCH_AXIAL_GAP)  # the slack loop's annular sector about the yaw axis, at the
                           # plates' height (kept clear, no longer covered): outside the coxa servo's SERVO_CLEAR
                           # envelope, inside the spine's sweep
COXA_LOOP_DEG = (-75.0, 35.0)  # its span from the leg's direction: from past the tie to past the spine's lead at
                               # +45 deg yaw (27.4 deg, plus its width); sized at the brief's +-45, so R36's +-42 coxa
                               # range stays inside it
BODY_LEAD_EXIT_X = -42.0   # the body bus lead (plug 1) runs inward in a groove under the coxa servo to here (leg
                           # frame, past the far end and its pads), where it rises into the body (Task 12 routes it)
# The leg redesign's Task 9 (spec s7.4, R48): a cradle round each coxa STS3215's output end under the top plate
# (cad.parts.body_top.cradle_ribs): a cheek hanging from the plate's underside beside each of the housing's flat side
# faces (servo +-y), a crush rib on each (cad.parts.crush_rib, G1). Each rib's plane lies SERVO_CLEAR off the housing's
# face as the STS3215 STEP measures it (STS3215_STEP_HALF_W), so each crushes FIT_CRUSH.
# Each runs along the plate's way down onto the servos (the README lowers the plate onto the servo tops), so it prints
# upright, its lead-in on top. Open toward the output end: the plate's hub slot (plate_hole_d 25 wide) runs out over it,
# so a wall across that end would start in mid-air in the print, a 25 mm bridge, over PRINT_BRIDGE_MAX.
# On the closed-box body since main merged in (R66): its walls (BODY_WALLS) and their bosses stand 24.2 mm or more from
# every hip axis, so none stands where a cheek does, and the cheeks hang free from the plate as before. They print in
# ASA with it (BODY_MATERIAL); FIT_CRUSH and the rib's form are unchanged, and no check applies CRUSH_RIB_FLOW_MPA (a
# PETG estimate) to them
STS3215_STEP_HALF_W = ARM_PAN_HOUSING[1]   # = 12.4, measured (STS3215 STEP): the housing's flat side faces off its
                           # centre plane (servo +-y). The same servo as the arm's pan servo, so the same measurement
                           # (ARM_PAN_HOUSING); named for the STEP where a leg's or the body's STS3215 takes it
CRADLE_RIB_X = -3.0        # servo x (0 on the output axis, + toward the far end) of the ribs' centre lines: at the
                           # output end, on the flat faces (STEP: flat from x -7.25, past the output end's 45 deg corner
                           # chamfers, to the far end), the cheeks (CRADLE_CHEEK_W) inside COXA_LOOP_R[0] of the hip
                           # axis, clear of the coxa lead's loop (their outer corners at r 17.4, servo +y)
CRADLE_RIB_Z = -3.0        # servo z of each rib's upper end, toward the plate: 0.4 below the housing's top face at the
                           # output end (STEP: z -2.6 out to the side faces from the chamfers to x 5; the top cover, z
                           # -1.1 to 0, starts at x 6), so the whole rib bears on the flat
CRADLE_RIB_L = 5.0         # each rib's length along the servo (servo z), as KNEE_RIB_L and COXA_RIB_L, its lead-in at
                           # the lower end, where the housing enters. Its cheek hangs CRADLE_RIB_L - CRADLE_RIB_Z = 8
                           # below the plate's underside
CRADLE_CHEEK_W = 8.0       # each cheek's length along the servo (servo x), centred on its rib: x -7 to 1, from the
                           # chamfers' end past the output axis, its outer corner inside COXA_LOOP_R[0]
CRADLE_WALL = MIN_WALL     # each cheek's thickness behind its rib's plane, away from the servo

# --- Battery and electronics (Task 12) ---
# Body frame. Bought parts are placed by COMPONENT_POS (VENDOR part frame: origin at the bottom-face
# centre, +z up, turned by yaw about z). The pack rides on a printed rail on the bay floor and slides
# out along -x; the rail moves with it (rebalancing) on slots in the floor. A printed deck on posts over
# the top plate carries the Jetson, the bucks, the servo adapter (its reserved twin stacked over it) and,
# under it, the ESP32; a printed cradle on the deck holds the kill switch at the deck's rear edge. (The
# lidar and its mast came off 2026-12-04: the arm's wrist camera is the robot's only sensor.)
BODY_FLOOR_TOP_Z = COXA_SERVO_Z - STS3215_GEOM.body[2] - PITCH_BACK_GAP   # = -4.85: the bottom plate's top face
BODY_TOP_Z = COXA_SERVO_Z + PITCH_PLATE_T                                  # = 37.15: the top plate's top face
# Battery rail and latch. Battery frame: the pack's origin (its underside's centre), x forward
BATT_RAIL_H = 11.0         # the pack's underside above the floor: the latch's pivot nut (a NutSlot, its grown hex
                           # (M3_NUT_AF + 2 M3_NUT_WALL) / sqrt(3) = 5.66 under the pivot) fits under the pack, and the
                           # open latch (LATCH_W across its pivot) lies under it with LATCH_CLEAR to spare
BATT_X_MAX = BATT_BAY_FRONT_X - BATT_L / 2   # = -52: the pack's front at the bay's front end
BATT_REAR_LIMIT_X = -122.45  # measured (cad.body.leg_sweep()): the rear legs' swept brackets and femurs reach the
                             # bay's half-width (BATT_W / 2 + BATT_CLEAR) here at full backward yaw (RR at -122.50; LR
                             # -127.31). R37: -119.7 at the brief's +-45. The row "battery rail travel and limits
                             # (R29)" prints the measured value when this no longer matches the sweep
BATT_RAIL_TRAVEL = float(math.floor(BATT_X_MAX - BATT_L / 2 - BATT_CLEAR - BATT_REAR_LIMIT_X))
                           # = 34: battery slide travel for balancing (R29, R37): the body's rear structure limits it,
                           # not the spec's 60 target. Forward, the middle hips' coxa servos and pads stop the pack's
                           # front at BATT_BAY_FRONT_X (BATT_X_MAX); rearward, the rear legs' swept brackets and femurs
                           # at full backward yaw reach the bay's half-width at BATT_REAR_LIMIT_X: 34.45 at most with
                           # BATT_CLEAR, rounded down (31.5 at the brief's +-45 coxa range). The rail's floor slots give
                           # exactly this (Task 12)
BATT_X_MIN = BATT_X_MAX - BATT_RAIL_TRAVEL   # = -86: the pack's rear 1.45 mm clear of them (>= BATT_CLEAR)
BATT_X = BATT_X_MAX        # default: fully forward, the robot's CoM as near the body centre as the bay allows
BATT_RAIL_Y = 44.0         # the rail's two ribs (and its fixing bolts), centre lines y +-, under the pack's edges:
                           # their floor slots, full-thickness zones and webs stay off the XT60's line (XT60_Y), so
                           # the floor is open under the XT60 socket over the whole travel
BATT_RAIL_RIB = MIN_WALL + 1  # = 4: rib and bar width
BATT_RAIL_BOLT_X = 25.0    # the rail's fixing bolts, x +- from the pack's centre on each rib: up from below
                           # through slots in the floor (heads counterbored flush) into NutSlots in the rail
BATT_RAIL_BOSS = 12.0      # square boss round each fixing bolt: the NutSlot's grown hex (5.66 behind the bolt,
                           # 4.9 either side), its channel out of the boss's outer face
BATT_RAIL_BAR = 10.0       # the rail's rear end along x, under the pack's rear end: the latch's pivot nut (a
                           # NutSlot M3_NUT_WALL ahead of its rear face, its channel out sideways), then the bar
                           # joining the ribs
BATT_STOP_T = MIN_WALL + 1  # = 4: the rail's front stop ahead of the pack's front face
BATT_STOP_H = 8.0          # the front stop above the pack's underside (the leads leave the front face above it)
BATT_END_GAP = 0.5         # the pack's front and rear faces to the stop and the latch
LATCH_T = 6.0              # latch paddle thickness along x; its pivot screw's grip is LATCH_T + M3_NUT_WALL
LATCH_W = M3_CLEAR + 2 * MIN_WALL  # = 9.4: paddle width round its pivot hole
LATCH_UP = 15.0            # the closed paddle's reach above the pack's underside, behind its rear face
LATCH_CLEAR = 0.5          # the open paddle under the pack's underside
# Battery holder (4S2P, 26650 cells): two printed end caps hold the cells; the cells' heat-shrink wrap is the pack's skin
CELL_D = 26.0              # a 26650 cell's diameter, nominal; the bore is CELL_D + FIT_PRESS, a snug push fit. Measure
                           # the real cells and set this: the envelope row fails when they outgrow the bay
CELL_L = 65.4              # a 26650 cell's length, nominal: the caps sit on its ends, the lip just past them
BATT_WRAP_T = 0.2          # the heat-shrink wrap's thickness: the caps stand on the pack's underside this far up
BATT_CAP_WALL = 1.2        # the cap's wall round the outer bores. Deliberately under MIN_WALL: the cells' own wrap and
                           # the neighbouring bores carry the load, and the bay has no room for 3 mm either side
BATT_CAP_WEB = 0.8         # the web between two neighbouring bores (the pitch is the bore plus this)
BATT_CAP_BORE = 5.5        # the bores' depth along x: how far the cap grips each cell's end
BATT_CAP_LIP = 1.0         # the lip closing each bore past the cell's end, with a window through it
BATT_CAP_WINDOW = 20.0     # the window through the lip: shows each cell's end (its terminal and the strip welded on)
BATT_STRIP_ALLOW = 0.5     # the least the ledge may stand proud of the lip: the nickel strips on the cells' ends need
                           # this much room before the pack's end face
BATT_CAP_WIRE_D = 3.0      # the three balance-wire holes through each cap
BATT_CAP_WIRE_DZ = 8.5     # the wire holes' height above the top row's cell axes
# Deck: an ASA plate on posts over the top plate, bridging the battery bay
DECK_T = MIN_WALL          # = 3
DECK_Z = BODY_FLOOR_TOP_Z + BATT_RAIL_H + BATT_H + BATT_CLEAR + M3_HEAD_H  # = 66.15: deck underside: the
                           # pack's top plus BATT_CLEAR, plus room for the kill cradle's M3 heads under the deck over
                           # the bay
DECK_FRONT_X = ARM_PAD_X - ARM_KEEPOUT[0] / 2 - 1.0   # = 49: 1 mm behind the arm pad's keep-out
DECK_HALF_W = 90.0         # the deck's front part (from the Jetson's rear web forward): y extent, the plates' edge
                           # between the hips (the plate outline trims it)
DECK_REAR_Y = (-78.0, 24.0)  # its rear part over the bay: y extent, the Jetson's buck (to -74) and the kill
                             # cradle's foot (to 22) with their edges, so it stays lean
DECK_WEB = 6.0             # deck rim and webs round its lightening windows (2 MIN_WALL)
DECK_POSTS = ((42.0, 80.0), (42.0, -80.0), (-42.0, 80.0), (-42.0, -80.0))  # post centres (x, y): on the top
                           # plate's side strips over W5 and W6, whose bosses take their M3s (cad.body_walls), clear of
                           # every horn arm's sweep
DECK_POST_D = float(math.ceil(M3_CLEAR + 2 * MIN_WALL))
                           # = 10: post diameter: M3_CLEAR + 2 MIN_WALL, rounded up; a counterbore at its top takes the
                           # M3 head flush with the deck's top face
DECK_NUT_BOSS_T = BODY_WALL_BOSS_H  # = 6.9: the deck nut's boss under the top plate, its column's boss in W5 or W6;
                           # the NutSlot M3_NUT_WALL off its underside, its channel outboard (BR24)
DECK_TIE_SLOT = (4.0, 2.0)  # zip-tie slot through the deck either side of a tied component (along, across its edge)
DECK_TIE_GAP = 1.0         # tie slot to the component's edge
JETSON_HOLE_PITCH = (86.0, 58.0)  # ESTIMATE (the Jetson Nano dev kit carrier's pattern): the Orin Nano dev kit's
                                  # holes await its STEP; M3_CLEAR through the deck, the kit's own screws
# Body bus leads (R25, R28): from each hip's groove exit (BODY_LEAD_EXIT_X) on edge along the floor to a riser,
# up through the top plate (a window, or an opening the plug passes) to BODY_LEAD_RUN_Z, then under the deck to
# BODY_LEAD_GATHER_Y, along it to the deck's front edge, and up as one bundle through a notch there
# (DECK_LEAD_NOTCH, open to the edge: laid in) to the servo adapter's ports on the deck
BODY_LEAD_RISE_X = 40.0    # the corner legs' risers, x +-: inside the side boxes (W1 to W6 ahead of the middle hips, W4
                           # to W5 behind them), between W7 and the deck posts' columns
BODY_LEAD_RISE_Y = 70.0    # their y +-: on the top plate's side strip, past W4's outer face + BODY_TOP_WEB (67), where
                           # the plate stays whole over W4
BODY_LEAD_MID_Y = 42.0     # the middle legs' risers, y +-: inside the main box, up through their openings in the top
                           # plate (cad.parts.body_top.lead_openings)
BODY_LEAD_IN_X = -10.0     # where the rear legs' leads turn inward under the deck, ahead of the bay
BODY_LEAD_RUN_Z = DECK_Z - VENDOR["esp32"].size[2] - BUS_LEAD[1] / 2 - 1.0   # = 51.4: 1 mm under the ESP32
                           # hanging under the deck, 7.5 over the horn arms
BODY_LEAD_GATHER_Y = -69.0  # where the leads gather under the deck (y), between the adapter's strap slot and the
                            # deck post at (42, -80)
BATT_LEAD_PASS = (20.0, 10.0)  # ESTIMATE: the battery leads' pass through the top plate (x, y): the fuse's lead
                               # to the kill switch and the bucks' leads up to the deck, with their plugs (spec 4)
BATT_LEAD_PASS_XY = (40.0, -33.0)  # its centre: inside the main box beside the fuse, MIN_WALL and more inside W1 and
                                   # W2's jog, clear of the arm pad and the deck posts; the fuse at x 37 or x 42 stands
                                   # beside it in plan (y -26.5 .. -11.5), so the leads rise straight up
DECK_LEAD_NOTCH = (43.5, -74.0, -64.0)  # the bundle's notch in the deck's front edge: x0 (open to DECK_FRONT_X), y0,
                                        # y1; beside the adapter's port end, MIN_WALL off its strap slot and the post
# Servo adapter's ports (ESTIMATE: Waveshare's pages refuse automated reads; no datasheet value): two 3-pin bus
# ports on the board's top face near its +x end, plugs pushed in from above, their long side (BUS_PLUG[1]) along x
ADAPTER_PORTS = ((26.0, -6.0), (26.0, 6.0))  # port centres (x, y) in the adapter's part frame (65 x 35 board)
PLUG_FINGER = (4.0, 15.0)  # room to push a plug home: margin round its footprint, height above its top
ADAPTER_STACK_GAP = 5.0    # the reserved twin over the adapter (standoffs, the arm's task): gap between them
# The lidar's old scan plane and place. The lidar and its mast came off 2026-12-04; these three are kept only for
# the arm's D4 shadow code until arm-finray retires it (cad.arm and its lidar-shadow rows read them; the body doesn't).
LIDAR_SCAN_Z = 138.8       # the scan plane the lidar had: the legs' highest point (128.79) + 10, rounded up to 0.1
LIDAR_XY = (-80.0, 0.0)    # the lidar's centre: on the deck right behind the Jetson (its airflow box), over the pack
LIDAR_SHADOW_SLAB = 1.0    # mm: the arm's lidar shadow is what it cuts within +- this of LIDAR_SCAN_Z (spec D4)
# Kill switch cradle (cad.parts.kill_cradle): a plate on the deck's rear part, walls round the switch
KILL_FOOT = (BODY_REAR_X, -58.0, 22.0)  # the cradle's foot on the deck: x0, x1, half-width y; the switch's walls at
                                        # its rear (the deck's rear edge). The lidar mast's foot it was, unchanged
KILL_FOOT_T = MIN_WALL     # the foot plate on the deck
KILL_BOSS_T = M3_NUT_DEPTH + M3_NUT_WALL + 0.2   # = 5.0: a boss round each foot bolt, a hex nut pocket from its
                           # top; the M3 heads sit under the deck
KILL_FOOT_BOLTS = ((-94.0, 16.0), (-94.0, -16.0), (-66.0, 16.0), (-66.0, -16.0))  # (x, y): two pairs either
                           # side of y = 0, ahead of the kill switch's cradle
KILL_CRADLE_H = 15.0       # the kill switch's cradle walls (MIN_WALL) above its foot
KILL_STRAP = (DECK_TIE_SLOT[0], TIE_STRAP_RECESS)  # the strap holding the switch down (width, thickness): over its
                           # top, down outside each wall, through a DECK_TIE_SLOT in the foot and the deck beside it,
                           # and across under the deck (in the room DECK_Z leaves over the pack)
BNO085_HOLE_PITCH = 20.0   # ESTIMATE: the IMU board's two mounting holes along x (M3 down through it into nut
                           # pockets in the floor's underside), pending the chosen breakout
BNO085_BOARD_T = 1.6       # its PCB (estimate)
# Placements: (x, y, z of the part origin, yaw deg)
_DECK_TOP = DECK_Z + DECK_T
XT60_Y = -19.0             # the pack's XT60 (on its leads at its front face) and the body's mated socket, between the
                           # plates above the front stop: over open floor (bottom-plate windows) between the y = 0 web
                           # and the rail's bolt line, off the IMU and the middle leads' risers
XT60_FINGER = 10.0         # finger room either side of the body's socket (y), up from under the robot to its top:
                           # unplugged from below, at every rail position
COMPONENT_POS: dict[str, tuple[float, float, float, float]] = {
    "battery": (BATT_X, 0.0, BODY_FLOOR_TOP_Z + BATT_RAIL_H, 0.0),
    "xt60": (BATT_X + BATT_L / 2 + VENDOR["xt60"].size[0] / 2, XT60_Y,
             BODY_FLOOR_TOP_Z + BATT_RAIL_H + BATT_STOP_H + BATT_CLEAR, 0.0),   # the pack's plug; its mate ahead
    "fuse": (42.0, XT60_Y, BODY_FLOOR_TOP_Z, 0.0),          # on its floor panel (FUSE_PANEL_*), BODY_BOTTOM_RIM +
                                                            # 2 FIT_SLIP ahead of the body's socket (pack forward),
                                                            # rounded up to the mm (BR30): the floor between the
                                                            # panel's opening and the XT60's; the unfused battery lead
                                                            # stays short (R39)
    "bno085": (5.0, 13.0, BODY_FLOOR_TOP_Z, 0.0),           # on the bottom plate 13.9 off the centre, 1.5 ahead of W3
                                                            # (BODY_WALLS), its floor zone left of the y = 0 web (the
                                                            # XT60's reach is right of it)
    "jetson": (-1.0, 0.0, _DECK_TOP, 0.0),                  # front of the deck, 1 mm behind the arm pad's keep-out
    "esp32": (14.0, 0.0, DECK_Z - VENDOR["esp32"].size[2], 0.0),   # hanging under the deck, under the Jetson
    "servo_adapter": (10.0, -59.0, _DECK_TOP, 0.0),         # beside the Jetson, 2 mm off; its ports open upward
    "buck_servo": (6.0, 64.0, _DECK_TOP, 0.0),              # beside the Jetson, 2 mm off its side (its airflow); R38
                                                            # (Task 14, the CoM): 7 mm forward of the Jetson's line, its
                                                            # front 0.6 mm short of the (42, 80) deck post's counterbore
    "buck_jetson": (-72.0, -49.0, _DECK_TOP, 90.0),         # 6 mm behind its rear face (room for the straps)
    "kill_switch": (BODY_REAR_X + VENDOR["kill_switch"].size[0] / 2, 0.0, _DECK_TOP + KILL_FOOT_T, 0.0),  # its -x
                                                            # face (the operating face) on the body's rear face
}
# The fuse's access panel (spec 2026-12-02 section 4a; the plan's call: a lap under the floor, not a flush rebate,
# BR4): a doubler under the bottom plate, printed in BODY_MATERIAL (ASA), with a plug up into the floor's opening
# under the fuse, which rides on it, strapped down; the panel drops out with the fuse on it.
FUSE_PANEL_T = M3_HEAD_H + MIN_WALL   # = 6: the panel under the floor: a flush-counterbored M3 head with MIN_WALL over
                                      # it (underside 2.15 above BODY_FLOOR)
FUSE_PANEL_LIP = 12.0      # the panel past the opening's long sides: its bolts on the lip's middle line (6 off the
                           # opening: the floor's nut pocket keeps M3_NUT_WALL to the opening, 3.35 + 2 = 5.35; the
                           # head's counterbore MIN_WALL to the panel's edge, 2.9 + 3 = 5.9). At the rear the panel
                           # stops at the XT60's opening (6.7 of floor between them, no bolt); at the front it stops at
                           # the arm pad's footprint (ARM_PAD_X - ARM_PAD_HALF, kept whole: no bolt) and leaves M3_HEAD_D
                           # / 2 + MIN_WALL round any wall foot bolt's head it would cover (W2's at (66.5, -38))
FUSE_PANEL_BOLT_PITCH = 30.0  # bolts no further apart going round the opening (spec 4a: the box's shear crosses it)
FUSE_PANEL_BOLT_DX = 14.0  # the bolts on each long side at the fuse's x +- this: 28 apart along a side, 27.6 across an
                           # end (the opening's width + FUSE_PANEL_LIP), both <= FUSE_PANEL_BOLT_PITCH (BR32)
FUSE_PANEL_NOTCH = (FEMUR_TIE_SLOT[1] + 2 * MIN_WALL, DECK_TIE_GAP + FEMUR_TIE_SLOT[0] + MIN_WALL)
                           # = (10, 6): the plug's tab past each of the fuse's long sides at its middle (along x, out
                           # from the fuse's side), carrying a FEMUR_TIE_SLOT turned 4 along x, 2 across, DECK_TIE_GAP
                           # off the fuse, with MIN_WALL round it; the floor's opening has the notch, FIT_SLIP round
                           # it (BR31)
ADAPTER_RESERVED_POS = (-10.0, -59.0, _DECK_TOP + VENDOR["servo_adapter"].size[2] + ADAPTER_STACK_GAP, 0.0)
                           # the second (arm) adapter's reserved box, the adapter's size: stacked over the first, 20 mm
                           # back so the first's ports stay open

# --- Assembly (R19) ---
# Each rider slides onto its holder at its seated axial position: its hub enters the holder
# plate's hub hole through a slot (plate_hole_d wide, cad.parts.femur.hub_slot) open toward where
# the rider comes from, and its idler cheek slides past the holder's flush spacer boss. Horns go
# on without their centre screws; those go in last, through the rider's HORN_CENTRE_HOLE_D hole.
# Each direction is the rider's motion as it slides on, in the holder's link frame.
HIP_INSERT_DIR = (-1.0, 0.0, 0.0)   # femur onto the coxa bracket (coxa frame): in along -x, femur level
HIP_INSERT_FEMUR_DEG = 0.0          # femur angle while it slides on
KNEE_INSERT_DIR = (0.0, 0.0, 1.0)   # tibia onto the femur's knee holder (femur frame): straight up from below
KNEE_INSERT_DEG = 90.0              # knee angle (brief convention) while it slides on: tibia hanging straight down
COXA_INSERT_DIR = (-1.0, 0.0, 0.0)  # coxa bracket onto the body (leg frame, zero yaw): in along -x, toward the
                                    # yaw axis; the body top plate's hub slot opens outward along the leg

# --- Leg redesign: load cases and allowables (cad.loads) ---
PETG_G = PETG_E / (2 * 1.35)  # MPa: PETG shear modulus, from E with Poisson's ratio 0.35
PETG_STRENGTH_ALONG_MPA = 47.0  # printed PETG's tensile yield along the layers, MPa: the Prusament datasheet's 47 +- 2
                                # horizontal (spec 4.3), for a section stressed along the print lines
FATIGUE_FACTOR = 3.0        # the repeated load case (LC2) must stay under strength / this
ULTIMATE_FACTOR = 1.5       # the stall load case (LC3), seen rarely, must stay under strength / this
BUCKLING_FACTOR = 1.5       # the buckling load factor a link must reach under the stall load case
FOOT_LATERAL_SIM_N = 8.13   # N: the sim survey's peak sideways foot force
LATERAL_FACTOR = 2.0        # the sideways load case takes the sim's peak times this, for bumpy ground (spec 4.1)
LATERAL_DEFLECTION_TARGET = 2.6  # mm: the foot's sideways deflection under the lateral load; reported. R67: 2.0
                                 # before; the 210 mm tibia's 2.5-odd mm accepted (approach A), not a wider shank
DEFLECTION_TARGET = 0.5     # mm: the foot's vertical deflection target of the redesign; reported

# --- Leg redesign: the tibia's bow and its lattice shank (spec s7.2; s along the knee-foot chord from the knee) ---
TIBIA_JOINT_S = 85.0       # the yoke-shank seam: the yoke's straight lean ends here
TIBIA_LEAN = 10.0          # mm out (+x) at the seam; the knob when the adjacent-leg check is tight (spec s13)
TIBIA_BOW_END = TIBIA_LEN - FOOT_R - TIBIA_SPIGOT_L  # = 182: the sweep meets the chord at the shoulder, so the
                           # spigot stays on it (the user's pick, 2026-12-03: one sweep from the knee, no bump)
SHANK_CHORD = 4.2          # chord section, square: 4.2, not the spec's 5 (Task 6, the shank lightened to the mass
                           # and swing targets); the idler face's bridges need SHANK_SIDE_DEG 62 at it. R67: 4.0 at
                           # the 180 mm tibia; the 210 mm shank's slower taper leaves it deeper at s 95, where 4.0
                           # would bridge 17.34 mm, over PRINT_BRIDGE_MAX (4.2: 16.89)
SHANK_W = (26.0, 18.0)     # shank width across y, at the seam and at the foot block's top: tapers symmetrically
SHANK_D = (24.0, 18.0)     # shank depth in the leg plane, the same two places
SHANK_DIAG = (3.0, 3.0)    # diagonal width (in its face) x thickness, 9 mm^2: both MIN_WALL (Task 6, the shank
                           # lightened; the spec's 5 x 3); the thickness is the faces' plates' too
SHANK_SIDE_DEG = 62.0      # side-face (constant y) diagonals to the axis: the idler face's bridges, chord to chord
                           # where the lattice starts (s 95), stay <= 16.9 mm (60 with the spec's 5 mm chords)
SHANK_FB_DEG = 62.0        # front and back face (constant x) diagonals to the axis. 62, not the spec's 50 (Task 5
                           # ruling): the idler chords rest on these faces' nodes in the print pose, and at 62 their
                           # bridges stay <= PRINT_BRIDGE_MAX; the faces' shear stiffness (sin^2 cos) drops 3 %
SHANK_NODE_R = 2.0         # node fillets, in the face planes: the lattice's stress raisers
SHANK_TOP_BLOCK = 10.0     # the top block, s 85-95: the joint bolts' holes, nuts and the key (its free corner pocketed,
                           # Task 6)
SHANK_EDGE_R = 2.0         # the foot block's print-top long edges (spec s7.5: R 2-3): so its 18 mm square stays inside
                           # the foot cap's r FOOT_R rim at the shoulder (a square's corner would reach 12.7)
SHANK_BED_CHAMFER = 1.0    # 45 deg, the foot block's bed-side long edges (spec s7.5), so the first layer doesn't flare;
                           # it also keeps those corners inside the cap's rim (12.3 square, 11.6 chamfered)
TIBIA_JOINT_BOLT = (5.0, 5.0)  # the two axial joint bolts at (+x, -y) and (-x, +y) off the axis: 14.1 apart; the
                               # washers stay inside the yoke's walls and front web
TIBIA_JOINT_KEY = (12.0, 4.0, 3.0)  # the locating key on the shank's seam face (FIT_SLIP in the yoke's pocket): length
                           # along the free diagonal (+x +y), width across it, height along s. Square to the bolts'
                           # line, so its pocket keeps MIN_WALL off both bolt holes (7.07 - 1.7 - 2.15 = 3.2), and its
                           # sides stand 45 deg off the bed in print

# --- Whole robot (Task 13, cad.assembly and cad.checks) ---
FK_MATCH_TOL = 0.5            # mm: the CAD foot at a stance matches the sim's forward kinematics within this (spec)
FOOT_GROUND_TOL = 0.5         # mm: every foot's contact point at the stance lies this close to the ground (brief)
COXA_SWEEP_STEP_DEG = 15.0    # the coxa sweeps (adjacent legs, legs vs body) step at most this far over
                              # COXA_RANGE_DEG in equal steps, both ends included (cad.leg.coxa_sweep)
COXA_MARGIN_SEARCH_DEG = 3.0  # reported: how far past COXA_RANGE_DEG (to the brief's +-45) the adjacent-leg margin
                              # looks for where a leg would first touch a neighbour at a stride extreme
CLEARANCE_CAP = 25.0          # mm: the sweeps measure clearances up to this; a minimum farther off is reported as
                              # "over CLEARANCE_CAP" (measuring far pairs exactly costs minutes and decides nothing)
ESP32_JETSON_MAX = 60.0   # mm: the ESP32's centre at most this far from the Jetson's (Task 12 brief)
IMU_CENTRE_MAX = 15.0     # mm: the IMU at most this far from the body centre in plan (Task 12 brief)
JOINT_SWEEP_STEP_DEG = (15.0, 10.0)  # run_all steps a rider against its holder this far over the femur and knee
                                     # ranges (cad.parts.coxa_bracket.femur_range_overlaps, tibia.femur_end_overlaps)
CABLE_SWEEP_STEP_DEG = (5.0, 4.0)  # the bus keep-out sweeps step this far over the femur and the knee ranges
BATT_RAIL_TRAVEL_TARGET = 60.0  # the spec's first battery travel target (>= 60), reported against the travel the
                                # structure allows (BATT_RAIL_TRAVEL, R29)
# Print checks shared by every part (cad.part, lifted from the part tests)
PRINT_LAYER_H = 0.2           # layer height: the first layer the print-pose checks slice at the bed, and the mass
                              # model's top and bottom skins (PRINT_TOP_LAYERS, PRINT_BOTTOM_LAYERS)
PRINT_FIRST_LAYER_MIN = 100.0  # mm^2: run_all's least first-layer area for a part to stand on a flat face (the part
                               # tests ask more of the big parts)
PRINT_OVERHANG_SLACK_DEG = 1.0  # the overhang scan's slack over PRINT_OVERHANG_DEG for tessellation
# Task 12's checks, lifted from its tests into cad.body for run_all (the tests' numbers)
CLEAR_VOL = 0.01              # mm^3: an overlap no bigger than this is no contact, for parts that must not touch
REACH_MARGIN = 1.0            # a check's reach box starts this far outside what it tests (below BODY_FLOOR, past
                              # the body's rear edge, round the kill switch's height)
BATT_SLIDE_STEP = 4.0         # the battery slide-out check moves the pack this far per step
XT60_PULL = 10.0              # room ahead of the body's XT60 socket to pull it off the pack's plug
KILL_FACE_TOL = 1.0           # the kill switch's operating face lies this close to the body's outer bounding box
KILL_REACH = 50.0             # free room behind the kill switch's operating face for a hand

# --- Mass report (Task 14, cad.mass_report) ---
COM_CENTRE_MAX = 15.0      # mm: without the arm, at the walk stance, the robot's CoM lies at most this far off the body
                           # centre along x and along y. R39 (was the brief's 10): the spec asks for the no-arm CoM to be
                           # reported; its stability requirement is the tripod margin; the robot carries a 1 kg arm
                           # forward, so a slightly rearward no-arm CoM is wanted
