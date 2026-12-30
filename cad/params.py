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
                           # horizontal. A part loaded along its layers is held to this, not to PETG_STRENGTH_MPA (the
                           # gripper's teeth, the pan coupling's discs)
PETG_FRICTION = 0.25       # estimate: the friction coefficient of printed PETG on PETG (the pan coupling's discs on
                           # their bosses, cad.pan_coupling)

ASA_E = 1965.0             # Polymaker ASA's Young's modulus, MPa: its technical data sheet (wiki.polymaker.com,
                           # technical data sheets, ABS/ASA, Polymaker ASA; read 2026-12-04), ISO 527, Z 1965 +- 136
                           # (X-Y 2379 +- 157). The lower, Z: the walls print upright, and the shell model has one E
                           # for every direction
ASA_NU = 0.35              # ASA's Poisson's ratio (typical datasheet value; Polymaker doesn't list it)
ASA_STRENGTH_MPA = 30.0    # printed ASA's tensile strength, MPa: the same data sheet (read 2026-12-04), Z 32 +- 1.8
                           # (X-Y 43.8 +- 0.8), taken at its low end, as PETG_STRENGTH_MPA takes PETG's interlayer one
ASA_E_XY = 2379.0          # printed ASA's modulus along its layers, MPa: the same sheet's X-Y figure. Only a part that
                           # bends in its layers reads it (why the pan coupling's discs stay PETG)
ASA_STRENGTH_ALONG_MPA = 43.0  # printed ASA's strength along its layers, MPa: the same sheet's X-Y 43.8 +- 0.8, at its
                           # low end. The gripper's jaws stay PETG (TWIN_MODULE's comment)
ASA_G = ASA_E / (2 * (1 + ASA_NU))   # MPa: ASA's shear modulus (the pan coupling's spacer)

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
M3_CSK_D, M3_CSK_H = 6.72, 1.86  # ISO 10642 M3 countersunk head (90 deg), maximum: diameter and height (the PDB's
                                 # screws, flush in the deck's top)
M3_PROTRUDE = 0.5          # thread past the nut
M3_NYLOC_H = 4.0           # M3 nyloc (nylon-insert lock) nut height, ISO 10511: jaw B's pin (twin-jaw design R9)
M3_WASHER_OD, M3_WASHER_T = 7.0, 0.5  # ISO 7089 M3 washer: under each tibia joint bolt's head (the leg redesign),
                                      # and the two on jaw B's pin (twin-jaw design R9)
M3_LENGTHS = (6, 8, 10, 12, 16, 20, 25, 30, 35, 40)  # stocked screw lengths
M3_CLAMP_N = 500.0         # estimate: an M3's clamp force, N, snugged into a captured nut in a printed part (the pan
                           # turntable's bolts, in ASA since 2026-12-28)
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
# The body (the torso's printed parts) prints in Polymaker ASA (the user's decision, 2026-12-04), and so do the wrist
# camera's bracket (the user's print, 2026-12-07), the arm's own parts, the pan turntable and the gripper's palm among
# them (the user's "Switch to ASA", 2026-12-28), and the legs (the user's prints; "Merge and switch", 2026-12-28; PETG
# before). In PETG: the gripper's two jaws (their teeth's stall stress is over ASA_STRENGTH_ALONG_MPA) and the pan
# coupling's two discs (in ASA they push over TT_COUPLING_SIDE_N and TT_COUPLING_FLOAT_N). The feet are TPU. The body's
# shell check (cad.body_stiffness, cad.checks) reads the body material's figures, the legs' beam check (cad.stiffness,
# R42) the LEG_* ones.
BODY_MATERIAL = "ASA"
ARM_MATERIAL = "ASA"          # the turntable unit (but its discs), the shoulder's bracket and holder, the gripper's palm
ARM_LAYER_MPA = ASA_STRENGTH_MPA / 2   # = 15: what the arm's ASA parts may take across their layers, MPa: halved for
                              # margin, as the camera bracket's root is. (PETG's 14 scaled by the makers' own Z figures,
                              # 32 / 42.8, would be 10.5; the worst of these parts takes 2.6)
LEG_MATERIAL = "ASA"          # the coxa bracket, the femur, the belly plate, the tibia's yoke and its shank
LEG_E, LEG_G = ASA_E, ASA_G   # MPa: the beam check's moduli, the sheet's lower (Z) one for every direction (cad.stiffness)
LEG_LAYER_MPA = ASA_STRENGTH_MPA / 2   # = 15: the legs' strength across their layers, MPa, before the load case's own
                              # factor (cad.loads.allowable_mpa): halved, as ARM_LAYER_MPA is. PETG's was 14, its sheet's
                              # interlayer figure; Polymaker lists none for ASA, only the Z tensile strength
LEG_ALONG_MPA = ASA_STRENGTH_ALONG_MPA  # = 43: along their layers, MPa (PETG's 47)
SHANK_NUT_ACCEPTED_MPA = 31.0  # the shank joint's nuts' bearing at LC3 the user accepted with ASA (2026-12-28): 30.8,
                              # over the 28.7 allowed (43 / ULTIMATE_FACTOR); PETG allowed 31.3. checks.NUT_ROW reports
                              # the miss, and checks.JOINT_ROW holds the nuts to this figure
BODY_PART_NAMES = ("body_bottom", "body_top", "body_servo_pad", "fuse_panel", "battery_rail", "battery_latch",
                   "battery_cap", "deck", "deck_post", "adapter_frame")     # cad.parts names: the torso's printed parts
MATERIAL_DENSITY = {"PETG": PETG_DENSITY, "ASA": ASA_DENSITY, "TPU": TPU_DENSITY}      # g/cm^3
MATERIAL_E = {"PETG": PETG_E, "ASA": ASA_E}                                            # MPa
MATERIAL_NU = {"PETG": PETG_NU, "ASA": ASA_NU}
MATERIAL_STRENGTH_MPA = {"PETG": PETG_STRENGTH_MPA, "ASA": ASA_STRENGTH_MPA}
PRINT_LINE_W = 0.42           # extrusion line width
PRINT_SETTINGS = {"link": (5, 0.40), "frame": (4, 0.20), "foot": (3, 1.00), "pad": (3, 0.15),  # (walls,
                  "arm_link": (3, 0.20)}  # infill); the frame (the body's ASA parts) at 4 walls since 2026-12-05, as
                              # the user prints it (was 3); the foot caps solid since R72 (was 15 %), so pavement
                              # wears through TPU and not into infill; "pad": the arm's rest pad, in the feet's class
                              # until then; "arm_link": the SO-101's stock links (cad.stock_links; the user, 2026-12-28);
                              # "claw" is set with the claw gripper's params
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
M3X20_MASS_G = 1.6         # estimate: a DIN 912 M3x20 steel screw; a recorded figure, kept for M3_SCREW_G_PER_MM and for
                           # TWIN_MASS_TARGET_G's 114.6 g (the Fin-Ray gripper's eight bolts, spec F5)
M3_NYLOC_MASS_G = 0.5      # estimate: an M3 steel nyloc nut (ISO 10511)
M3_NUT_MASS_G = 0.3        # estimate: an M3 plain steel hex nut (DIN 934): the wrist camera bracket's two boss nuts
M3_WASHER_MASS_G = 0.12    # estimate: an M3 steel flat washer (ISO 7089)
M3_SCREW_G_PER_MM = M3X20_MASS_G / 20  # estimate: g per mm of an M3 screw's length, from the M3x20's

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


# --- The Jetson's case (the 2026-12-06 jetson-case design; cad.jetson_case) ---
# The user's downloaded cover, its four screws into heat-set inserts swapped for magnets. Case frame: the origin at the
# outer box's plan centre on the rim's plane, +z to the cover's top, +y toward the port face. The values marked measured
# come from the user's mesh (never committed): cad.jetson_case's function named with each re-measures it, and
# tests/cad/test_jetson_case.py checks them all (test_measures_match_params, test_cover_mass_matches_params) when the
# mesh is in cad/vendor/orin_case/. Before the bought parts: VENDOR's "jetson" is sized from the case's inside.
MAGNET_D, MAGNET_T = 6.0, 2.0  # the N52 disc magnets: 4 in the deck (glued, standing 1.0 proud), 4 in the cover
MAGNET_MASS_G = 0.42       # ESTIMATE: NdFeB at 7.5 g/cm^3 times the disc (56.5 mm^3)
CASE_MAGNETS = 4           # magnet pairs (deck and cover) holding the cover down
CASE_COVER_POCKET = (6.4, 3.2)  # the cover's pockets (diameter, depth): the deck magnet's proud 1.0 slides in with 0.2
                           # a side; 2.0 of cover magnet, 1.0 of the deck magnet's, 0.2 of glue
CASE_DECK_POCKET = (6.2, 1.0)  # the deck's pockets (diameter, depth): each magnet glued in, 1.0 proud
CASE_POCKET_WALL = 1.2     # the least wall round each cover pocket, inside (to the post's fillet) and out (the ear).
                           # Deliberately under MIN_WALL: the case's own walls are about 2
CASE_EAR_PAST = 1.0        # the ears (bosses round the cover's pockets) run this far past the pockets' floors, a 45 deg
                           # cone over them so they print rim up
CASE_OUTER = (114.0, 103.0, 34.77)  # measured (measure().outer): the cover's box (x, y, z)
CASE_INNER = (103.6, 91.1)  # measured (measure().inner): the inside at the rim (x, y), 0.5 above it: the kit's
                            # footprint plus about 0.3 a side; the walls step inward higher up
CASE_INNER_R = 2.6         # measured (measure().inner_r): the inside's corner radius at the rim, the least of the four
                           # corners' fits, rounded down to 0.1
CASE_CEILING = 31.77       # measured (measure().ceiling): the inside's ceiling (the top's underside) above the rim
CASE_INSERT_XY = (53.28, 47.78)  # measured (measure().insert_xy): the heat-set insert holes' centres (x, y +-)
CASE_INSERT_HOLE = (4.5, 5.0)  # measured (measure().insert_hole): the insert holes (diameter, depth from the rim);
                               # filled in the magnet cover
CASE_POCKET_XY = (53.76, 48.21)  # measured (pocket_centres()): the cover pockets' centres (x, y +-): the insert holes
                                 # moved out from the centre (0.65) until each keeps CASE_POCKET_WALL to the inside
CASE_PLAN = (116.33, 105.23)  # measured (measure().plan): the magnet cover's plan size, its ears included (1.16 past
                              # the box at each x end, 1.11 at each y end)
CASE_PORT_SPAN = (-51.5, 52.0)  # measured (measure().port_span): the port face's (+y) openings along x, where its outer
                                # skin breaks 2 mm above the rim (0.25 toward +x; the plan's (-51.3, 51.3) was rounder)
CASE_COVER_MASS_G = 67.6   # measured (cover_mass_g()): the printed magnet cover (ASA, the frame's print class,
                           # slicer-like skin), without its magnets
CASE_KIT_CLEAR = 0.3       # the kit's clearance a side inside the case at the rim (CASE_INNER: its footprint plus about
                           # this): VENDOR's "jetson" box is the inside less it
CASE_RECESS_D = 1.0        # the deck's recess for the kit (the spec): CASE_INNER at the case's place, corners
                           # CASE_INNER_R, this deep; the kit's flat bottom drops into it, the cover's rim stands on the
                           # deck round it
BOX_CORNER_R = {"jetson": CASE_INNER_R - CASE_KIT_CLEAR}  # datasheet boxes with their vertical corners rounded
                           # (cad.vendor_parts): the kit's, concentric with the recess's, CASE_KIT_CLEAR inside them


# --- Bought parts (Task 6) ---
# Servos use the servo frame; other parts: origin at the bottom-face centre, +z up, size (x, y, z).


class VendorSpec(NamedTuple):
    file: str                          # in cad/vendor/, "" if none
    size: tuple[float, float, float]   # datasheet box
    mass_g: float
    align: tuple[tuple[float, float, float], tuple[float, float, float]]  # STEP -> part frame: translate mm, rotate deg XYZ
    source: str                        # where the numbers come from; "estimate" when guessed


BEARING_6808 = (40.0, 52.0, 7.0)   # the turntable's bearings: bore, OD and width
BEARING_6808_MASS_G = 25.0         # an estimate, a typical 6808's; unverified
BEARING_6808_C0_N = 3450.0         # the static rating: SKF 61808's catalogue value, standing in for the AXK listing; unverified
BEARING_6808_RING_D = 46.0         # where the model splits the inner ring from the outer

_NO_ALIGN = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))   # set from the STEP when it arrives

VENDOR: dict[str, VendorSpec] = {
    # STS3215 STEP: output axis at (12.5, 0), housing top at z = 17.0, output end toward +x;
    # turn 180 deg about z, then shift the axis and housing top to the origin.
    "sts3215": VendorSpec("STS3215_03a.step", STS3215_GEOM.body, STS3215_MASS_G,
                          ((12.5, 0.0, -17.0), (0.0, 0.0, 180.0)),
                          "datasheet 45.2 x 24.7 x 35, 55 g; geometry from the SO-ARM100 STEP"),
    "6808": VendorSpec("", (52.0, 52.0, 7.0), BEARING_6808_MASS_G, _NO_ALIGN,
                       "AXK 6808-2RS listing 40 x 52 x 7; mass a typical 6808's; unverified"),
    "sts3250": VendorSpec("", STS3250_GEOM.body, STS3250_MASS_G, _NO_ALIGN,
                          "placeholder from STS3215, unverified; retailer 45.22 x 24.72 x 35, 74.5 g"),
    "battery": VendorSpec("", (BATT_L, BATT_W, BATT_H), BATT_MASS_G, _NO_ALIGN, "brief"),
    "jetson": VendorSpec("",
                         (CASE_INNER[0] - 2 * CASE_KIT_CLEAR, CASE_INNER[1] - 2 * CASE_KIT_CLEAR, CASE_CEILING + 1.0),
                         175.0, _NO_ALIGN,
                         "estimate: the case's inside at the rim, an envelope wanted as is (no STEP of the kit); the "
                         "height to its ceiling, unmeasured"),
    # The parts sheet's bus adapters (2026-12-06): two Feetech URT-2s on the Jetson's USB, the legs' bus and the arm's
    "urt2": VendorSpec("", (55.8, 36.6, 11.5), 12.5, _NO_ALIGN,
                       "Evelta listing (Feetech FE-URT-2): 55.8 x 36.6 x 11.5 mm and 12.5 g; M3 holes 48.8 x 28.8"),
    # The parts sheet's power (2026-12-06): no buck converters; the PDB feeds the servos and the Jetson from the pack.
    "pdb": VendorSpec("", (58.0, 36.0, 10.5), 11.0, _NO_ALIGN,
                      "GetFPV and Flymod listings (Matek PDB-XPW): 36 x 58 x 10.5 mm and 11 g with its XT60PW socket; "
                      "M3 holes 30.5 x 30.5"),
    "jetson_diode": VendorSpec("", (28.0, 25.0, 13.0), 8.0, _NO_ALIGN,
                               "estimate: the XL0401 ideal diode (15 x 12.8 x 3.4, an OnBuy listing) beside its 1000 uF "
                               "35 V capacitor lying down; the parts sheet's Weight tab gives 5 to 10 g"),
    "bno085": VendorSpec("", (25.0, 20.0, 5.0), 3.0, _NO_ALIGN, "estimate"),
    "fuse": VendorSpec("", (40.0, 15.0, 15.0), 10.0, _NO_ALIGN, "estimate"),
    "xt60": VendorSpec("", (16.0, 8.0, 16.0), 4.0, _NO_ALIGN, "estimate"),
    # The wrist camera is on the arm, not the body. file="" (R1): cad.wrist_camera owns its STEP, whose 20 solids
    # (FOV markers included, in some versions) vendor_parts would otherwise fuse on every mass report.
    "gemini_336": VendorSpec("", (90.0, 25.0, 30.7), 99.0, _NO_ALIGN,
                             "Orbbec's store and Seeed's wiki: 90 x 25 x 30.7 mm, 99 g; geometry from Orbbec's STEP, "
                             "read by cad.wrist_camera"),
}


# --- The wrist camera: the Orbbec Gemini 336 (spec C1 of the 2026-12-03 wrist-camera design) ---
# Camera frame (the STEP's): +z the optical axis, out of the front window; x the length, the USB-C receptacle toward +x;
# y the height. The measured values are read from Orbbec's STEP by cad.wrist_camera (mm); tests keep them equal.
CAMERA_HOUSING = (89.46, 25.02, 30.65)   # measured: the kept solids' bounding-box size (Orbbec's drawing: 89.5 x 25 x 30.7)
CAMERA_RGB_LENS = (11.0, 0.0, 12.0)      # measured: the RGB lens's centre on the front window (z 12.0; edge radius 5.2)
CAMERA_DEPTH_LENSES = ((-25.0, 0.0, 12.0), (25.0, 0.0, 12.0))   # measured: the depth imagers' centres, -x first (radius 7.0)
CAMERA_HOLE_SPACING = 46.0               # mm: the back holes' centres apart on the user's camera: their test plate
                                         # fitted at 46 on 2026-12-07 (45 was too close). Orbbec's STEP and drawing
                                         # say 45.0
CAMERA_BACK_HOLES = ((-CAMERA_HOLE_SPACING / 2, 0.0, -18.65), (CAMERA_HOLE_SPACING / 2, 0.0, -18.65))  # the two
                                         # mounting holes' axes on the back face: y and z measured (the STEP's, radius
                                         # 1.32), x CAMERA_HOLE_SPACING apart about the STEP's holes' middle
CAMERA_HOLE_THREAD = 3.0                 # mm: the back holes' thread (M3; Orbbec's drawing)
CAMERA_USB_PORT = (32.5, 0.0, -13.54)    # measured: the USB-C receptacle's mouth, facing +x; recessed in the +x end's notch
CAMERA_RGB_FOV_DEG = (86.0, 55.0)        # datasheet: the RGB imager's field of view along camera x, then y
CAMERA_DEPTH_FOV_DEG = (90.0, 65.0)      # datasheet: the depth imagers' field of view along camera x, then y
CAMERA_DEPTH_MIN = 100.0                 # mm: the depth range's near limit (datasheet)
CAMERA_PLUG_RA = (12.0, 12.0, 25.0, 7.0)  # mm: estimate: a typical 90 deg USB-C head; re-measure from the bought part
                                         # (ruling P14). Its envelope in the camera frame, (reach, width, length,
                                         # thickness): reach out of CAMERA_USB_PORT along +x, width along y and the
                                         # thickness along z centred on the port's axis, and the length from that axis
                                         # along -z (the camera's back, up toward the wrist), where the cable leaves it
CAMERA_PLUG_HEAD_T_MAX = 5.0             # mm: measured (the wrist-camera plan's C1; spec C8, ruling P14): a right-angle
                                         # USB-C head this thick fits the camera's +x notch (a 12 x 7 mm overmould,
                                         # CAMERA_PLUG_RA's, meets the housing): the BOM's cable row names it
CAMERA_CABLE_D = 4.5                     # mm: estimate: the USB-C cable's diameter
CAMERA_CABLE_RUN = 30.0                  # mm: the cable's straight run past the head along -z, CAMERA_CABLE_D square
                                         # on the head's middle (ruling P14); its bend up the arm comes after (spec C8)
CAMERA_CABLE_LOOP_R = 30.0               # mm: chosen: the radius of the cable's slack loop round a joint (cable_route's
                                         # "loop: <joint>" legs are the joint's range in rad times this): about the STS3215's
                                         # half-length plus the cable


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
SERVO_SCREW_CLEAR = 2.2    # through-hole for the supplied servo case screws (M2 self-tapping, R13; not in the BOM): snug (2.4
                           # until 2026-12-29, the joint-fits design), so a relaxed screw lets the servo shift by 0.2 at
                           # most, not 0.4. The screws are unverified: measure one before printing
SERVO_SCREW_CBORE_D = 4.5  # counterbore for their heads (estimate: M2 pan head about 4.0); the holder's
                           # pads keep MIN_WALL round it. Deliberate MIN_WALL exception (R16): where a
                           # pad is trimmed to the STS3215 housing's bottom bump, about 2 mm remain
                           # beside the through-hole (below the counterbore); the servo sets that
SERVO_SCREW_GRIP = 3.0     # printed material left under a case-screw head (supplied screw length unverified)
SERVO_CLEAR = 0.5          # printed pocket to servo housing, each side
HORN_SCREW_CLEAR = 3.2     # supplied horn screws, assumed M3 (horn holes dia 2.5 = M3 tap size;
                           # unverified: measure one before printing); counterbored for an M3 head; not in the BOM. Snug,
                           # under M3_CLEAR (3.4 until 2026-12-29, the joint-fits design): the horn joints hold by the
                           # screws' friction, and the hole's slack is the joint's play once their clamp relaxes
HORN_CENTRE_HEAD_D = 5.4   # horn centre-screw head (STS3215 STEP, 1.5 proud of the horn face; STS3250 assumed the same)
HORN_CENTRE_HOLE_D = HORN_CENTRE_HEAD_D + FIT_SLIP  # = 5.7: through each rider's hub and horn cheek (R19), so
                           # the centre screw goes in last. Deliberate MIN_WALL exceptions (R16, R20), set by the
                           # horn's pattern (5.4 head inside a 14 mm bolt circle): 2.55 mm remain between this hole
                           # and the horn-screw holes in the hub, 1.25 mm between it and their M3-head counterbores
                           # in the horn cheek
PITCH_PLATE_T = 4.0        # holder plate on the housing top, servo z 0 .. 4
PITCH_HUB_D = float(math.ceil(max(STS3215_GEOM.horn_bolt_circle, STS3250_GEOM.horn_bolt_circle)
                              + HORN_SCREW_CLEAR + 2 * MIN_WALL))
                           # = 24: rider hub on the horn face: horn_bolt_circle 14 + HORN_SCREW_CLEAR 3.2
                           # + 2 MIN_WALL = 23.2, rounded up; overhangs the 20 mm horn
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
FEMUR_PLUG_WINDOW_R = 2.0  # that window's four corners' radius (the joint-fits design, 2026-12-29; square before): it is
                           # cut through the neck, the femur's most stressed section, and a sharp corner is where a crack
                           # starts. The plugs stay 1.9 mm clear of the round. The neck's LC2 peak 11.1 -> 10.6 MPa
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
                               # (M3_HEAD_D less M3_CLEAR, 14.7 mm^2) holds across the layers at half of
                               # LEG_LAYER_MPA, so the 2.1 mm of ear under it doesn't creep away: an estimate
BELLY_FRICTION = 0.2        # ASA on ASA, the ear on the rebate's ceiling, for that friction: a low, conservative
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
                             # face (was the shared SERVO_SCREW_GRIP 3.0, which body_top, body_servo_pad and
                             # the femur keep): the head's bearing x1.01 -> x1.35 (the study). On the plate it is the
                             # plate's whole thickness, so those two heads sit on its outer face, not counterbored. It
                             # takes 1 mm of the screw's engagement in the servo case, and the supplied screws' length
                             # is unverified (R13): check each still bites about 3 mm into the case, else use M2
                             # self-tappers 1 mm longer (cad/README)
COXA_CASE_SCREW_HOLE = SERVO_SCREW_CLEAR   # = 2.2: the bracket's case-screw through-holes, snug (R65; every servo mount's
                             # since 2026-12-29), so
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
TIBIA_SPIGOT_TIP_CUT = 2.9  # R72: the end cone stops in a flat this far short of its point, and the cap's socket with
                           # it, so 5.8 mm of TPU lies under the tip, where the foot lands (2.8 with the point). At 3.0
                           # the socket's ceiling bridges 6.08 mm in the print, over PRINT_TEARDROP_MIN_D
TIBIA_CAP_BOLT_SEAT = 8.5  # the cap cross-bolt's head seat off the foot axis, along the shank's bed normal (print-up):
                           # a counterbore floor inside the spigot's round (8.52 across the head), so the head bears
                           # on the shank and sits in the cap's hole 0.5 under its surface, retaining it
TIBIA_CLIP_Z = -30.0       # cable clip: a zip-tie tunnel (FEMUR_TIE_SLOT width x height) through a boss on the
                           # idler wall's outer face, MIN_WALL bar outside it; centre z
FOOT_CAP_WALL_MIN = 2.0    # TPU foot cap walls round its socket (Task 9 brief: >= 2 mm). Deliberate exception to
                           # MIN_WALL, which is for PETG and ASA: the cap is TPU and is sized by FOOT_R round the spigot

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
# Arm pad (the 2026-12-10 arm turntable spec 5.8): the pan turntable unit's flange on the top plate, its window through
# the pad (cad.turntable.window) and the flange's bolts (cad.turntable.flange_bolts) round it
ARM_PAD_X = 90.0           # pad centre x (y = 0), level with the front hips: the pan axis
ARM_PAD_T = 8.0            # top plate thickness under the flange (cad.turntable.flange_outline, less the window): an M3
                           # nut pocket from its underside under each flange bolt keeps M3_NUT_WALL above it
ARM_PAD_HALF = 26.0        # the stock base's thickened square's half-size round (ARM_PAD_X, 0), kept as a number for
                           # the layout it set: the plates' cross web, the bottom plate kept whole under it, the foot
                           # bolts kept under it, the fuse panel's front edge and the sim's estimated arm base box; its
                           # ribs are W2's nose sides either side (ARM_PAD_RIB_Y)
ARM_KEEPOUT = (80.0, 80.0, 150.0)  # box kept free above the arm pad (x, y, z), centred on the pad, standing on its top
                                   # face (brief: keep the area free of other components)
# SO-101 arm checks and pick task (docs/superpowers/specs/2026-12-02-so101-arm-design.md)
ARM_SWEEP_CLEAR = 2.0      # mm: the swept arm clears everything under and beside it by this (spec D2 sweep check)
ARM_STOW_CLEAR = 3.0       # mm: the stowed arm clears the body, deck, Jetson and legs by this (spec D5)
ARM_STOW_SEAT_MIN_NM = 0.05  # N*m: the least the stowed elbow's gravity must push the forearm into its rest (rule 5,
                           # SR4): the rest holds the forearm down against the walking bounces, not just balances it
ARM_STOW_TORQUE_FRAC = 0.25  # fraction of each arm servo's sustained torque the stowed arm may need to hold itself (spec D5)
ARM_STOW_HALF_Y = 60.0     # mm: every stowed arm part but the jaw links stays within |y| <= this (spec D5; rule 4 of
                           # the 2026-12-04 arm stow fold design)
ARM_STOW_JAW_HALF_Y = 120.0  # mm: the jaw links' (cad.so101.JAW_LINKS: both jaws and their claws) stowed |y| band, the
                           # user's decision of 2026-12-06 (rule 4, pre-flight F1): past ARM_STOW_HALF_Y only above
                           # the legs' top + ARM_STOW_CLEAR (cad.body.leg_max_z), and within this. Measured 111.9 fully
                           # open at roll -90 (pre-flight F1), plus 8
ARM_STOW_FRONT_REACH = 80.0  # mm: the stowed gripper link and what rides on it (cad.so101.GRIPPER_LINKS: the jaws, the
                           # claws, the camera and its bracket) may reach this far past the front feet
                           # (cad.arm.stow_front_x); every other part stays behind them (rule 4: the measured 75 mm,
                           # plus 5 for the twin jaw and the camera)
ARM_STOW_APPROACH_YAW_DEG = 15.0  # deg: the stowed gripper's approach axis points down and, in plan view, lies within
                           # this of +x, at any pitch (rule 2; cad.arm.forward_ok)
ARM_STOW_LOOK_DEG = 30.0   # deg down: the stowed camera's pitch on its optical axis (cad.arm.look_pitch_deg) that the
                           # stow search's ranking aims at, the user's choice (rule 2): an aim, not a rule. 30 since
                           # 2026-12-07 (it was 15, out of reach: ~20 at the least, F2): the ground shows from 206 mm
                           # past the front feet (304 at 20 deg) and the 0.5-2 m look-ahead (C4) still holds; the
                           # steepest that passes every rule is ~34 (the open jaws then reach the legs' top + 3)
ARM_STOW_LIFT_DEG = -83.0  # deg: the stowed shoulder lift, the user's choice (2026-12-07): the stow search screens it
                           # beside its STOW_STEP_DEG grid and ranks it first after the opening (cad.arm._rank_key). The
                           # lowest whole degree that keeps ARM_STOW_CLEAR from the Jetson's AIRFLOW_GAP (3.05 mm; -84
                           # comes 1.83 mm near); 13 deg below the search's own pick, -70, it eases the shoulder's
                           # holding torque from 0.260 to 0.219 N*m and drops the elbow 23 mm. None: the search ranks
                           # every lift alike (the pitch, then the lowest CoM)
ARM_STOW_DEG = (0.0, -83.0, 88.28, 5.0, -87.21, 96.0)   # measured (cad.arm.stow_search;
                           # test_stow_is_the_search_result re-runs it): the stowed arm's joint angles, deg
                           # (shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll, gripper; spec D5 as the
                           # 2026-12-04 fold design amends it). The SO-101 fold at ARM_STOW_LIFT_DEG: the elbow at the
                           # seat (ARM_REST_SEAT_DEG itself, the forearm on its rest pad), the wrist rolled to the level
                           # root near -90 (cad.arm.stow_rolls_deg: the official model's roll zero sits 2.79 deg off, so a
                           # bare -90 rolled the camera's frame ~3 deg) and the gripper fully open (TWIN_GRIPPER_RANGE_DEG's
                           # open end, ruling SR10); the camera 30.28 deg down, nearest ARM_STOW_LOOK_DEG (the user's
                           # 30, 2026-12-07), the approach 10.28 deg down. Before it: (0, -83, 88.28, -5, -90, 96), the
                           # camera 20.26 deg down, the least the approach allows
ARM_PICK_X = (260.0, 340.0)  # mm: pick zone, ground points in the body frame x (27 to 107 mm ahead of the front feet; spec D6)
ARM_PICK_Y = (-60.0, 60.0)   # mm: pick zone, y
ARM_PICK_GRID = 5          # the reach check's grid is ARM_PICK_GRID x ARM_PICK_GRID over the zone
ARM_PICK_TOOL_Z = 20.0     # mm: the height above the ground of the held item's centre (the grasp point) at the pick,
                           # where the reach check (grasp_ik) and the pick hold it
ARM_TIP_CLEAR = 5.0        # mm: the lower fingertip above the ground at a pick, at the walk stance (spec F4 of the
                           # Fin-Ray design, kept for the twin jaws by spec G8: the fingertips clear the ground), over
                           # both jaws' claws and their finger boxes in ARM_COLLISION: the tool point sits
                           # CLAW_GRIP_DEPTH back from the fingertips so that it does (cad.twin_jaw.tip_clearance_mm;
                           # the two finger boxes bind, 1.36 mm under the claws). It covers the sim's settle and sag
                           # under the held item at the zone's near edge, x 260 (measured on the claws at
                           # test_holding_150g_every_zone_point's hold: the torso 1.25 mm below WALK_HEIGHT, the arm
                           # 2.4 to 2.7 mm, its grasp point under where its targets put it), with 0.9 to 1.3 mm of
                           # clear air. The arm's sag grows with reach, to 7.1 mm at x 340 (the jaw links' contacts
                           # off), so from x 300 on the loaded arm rests its finger boxes on the floor (up to 0.09 mm
                           # in, the contacts on; the claws stay 1.27 mm clear); the holding test leaves the jaw links'
                           # contacts out. Spec F4 set 3 mm; the 5 mm is the controller's own call (ruling R19), and
                           # raising it tightens that rule and relaxes nothing protected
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
# The carry pose (spec 2026-12-11-arm-carry-pose-design.md): the arm folded with a 150 g item held in the jaws.
ARM_CARRY_TORQUE_FRAC = 0.50  # each arm servo's carry cap, of its sustained torque (spec "The caps")
ARM_CARRY_GRIP_G = 2.0     # multiples of g: the grip holds the item at this times gravity (1 g of the walk's jolts
#                            on top of gravity; spec: the grip)
ARM_CARRY_GRIP_MU = 0.5    # friction between the TPU claws and the item (spec: the grip)
ARM_CARRY_HIDE_TOL = 5.0   # percentage points: carry poses within this of the least hidden share count as ties
ARM_CARRY_ROLL_STEP_DEG = 15.0  # deg: the carry search's wrist-roll sampling, over +-90 from the level gripper
ARM_CARRY_STAND_GRIP = 20.0     # mm: a standing item is gripped this far below its top end
ARM_CARRY_CAN = (66.0, 122.0)     # mm: diameter, length: a 330 ml drink can (spec "The items")
ARM_CARRY_BOTTLE = (65.0, 205.0)  # mm: diameter, length: a 500 ml drink bottle (spec "The items")
# Where the closing claws first touch each item (cad.carry.contact_deg: the last gripper angle clear of it, closing from
# the open end, 0.01 deg; the TPU claw meshes, gap tolerance CONTACT_TOL 0.05 mm), measured 2026-12-12:
ARM_CARRY_CONTACT_DEG = {"box": 10.72, "can": 19.14, "bottle": 18.73, "can standing": 22.52, "bottle standing": 22.04}
# The grip's lever, mm (cad.carry.grip_lever_mm): the largest, over the box, can and bottle, of a claw facet touching
# the item at its contact angle, from its own jaw's hinge axis; measured 2026-12-12 (the claw's reach is 90.4):
ARM_CARRY_GRIP_LEVER_MM = 74.2
ARM_CARRY_DEG = (0.0, -85.0, -10.0, 89.0, -87.21, -4.5)   # measured (cad.carry.carry_search, 2026-12-12;
                           # test_carry_is_the_search_result re-runs it): the carrying arm's joint angles, deg
                           # (ARM_JOINTS order), the raised carry (spec amendment 2026-12-12): the forearm off its
                           # rest, the elbow gridded every 5 deg, the gripper's target its closed end. Of the 2,427
                           # poses the screen keeps, the least hidden that passes every rule hides 91.1 %; within
                           # ARM_CARRY_HIDE_TOL of it this one loads the servos least, tied since 2026-12-28 with
                           # (0, -90, -5, ...), the search's pick now (decisions section 22). Hidden by the item and
                           # jaws: box 76.8 %, can 95.5 %, bottle 95.5 % of the 112 look-ahead points; load 91.1 % of
                           # the wrist flex's carry cap (no rest force); CoM 224.8 mm inside the feet
ARM_BASE_EST_G = 100.0     # g: the arm base's mass in estimate mode only (no CAD mass properties for it)
# The wrist camera's pose, grasp view and clearances (spec C2, C3, C5 of the 2026-12-03 wrist-camera design;
# cad.wrist_camera's camera_pose_search, grasp_view, jaw_clearance_mm and wrist_roll_clearance_mm). The camera's own
# CAMERA_* constants are in its section above
CAMERA_GAP_PAST = 30.0     # mm: the gap between the fingers that the grasp view checks runs this far past the
                           # fingertips (spec C3)
CAMERA_GAP_HALF = 30.0     # mm: the gap's grid of ray targets reaches this far either side of the jaws' mirror plane
                           # (the tool point's x) where no finger bounds a row (my call: half the item's 60 mm)
CAMERA_GRIP_BLOCK_MAX = 0.25  # at the grip, the palm and both fingers block at most this share of the rays to the
                           # item, the three lenses' pooled (spec C3's quarter; ruling R5)
CAMERA_RGB_HIDE_MAX = 0.25  # the most of the RGB lens's rays the fingers may hide: to the gap, at a degree where they
                           # are apart, or to a pick's item, at a degree where it fits, each pick on its own (the user's
                           # quarter, 2026-12-05: spec C3, M4). The depth imagers' shares are reported only
CAMERA_TILT_MAX_DEG = 30.0  # deg: the camera's optical axis leans toward the gap by 0 to this (spec C2)
CAMERA_BRACKET_T = MIN_WALL  # mm: the bracket's foot, and its plate under the camera screws' heads (spec C2; the pose
                           # search's slab adds M3_HEAD_H for the screws' heads: ruling R9)
CAMERA_PLATE_T = 5.0       # mm: the bracket's plate on the camera's back face, the user's call (2026-12-07): thicker
                           # than CAMERA_BRACKET_T so the web joins it on more
CAMERA_HEAD_SINK = CAMERA_PLATE_T - CAMERA_BRACKET_T  # = 2.0 mm: the camera screws' heads sit this deep in
                           # counterbores (cad.fasteners.counterbore's width), so the plate and the heads stand
                           # no taller than the slab (CAMERA_BRACKET_T + M3_HEAD_H) and the camera keeps its pose
CAMERA_BOSSES = ((-0.5, 24.0, -10.25), (13.5, 24.0, -10.25))  # mm: chosen, not measured: the camera bracket's two
                           # M3 bosses on the palm's +y face (cad.parts.gripper_palm.camera_bosses; spec C2, C5, [M6]),
                           # each an axis point on that face (gripper y 24.0) with its axis along +y. 14 mm apart, so
                           # the bracket's web stands between the two screws' heads. x -0.5 keeps the -x boss's head
                           # (its walled nut's corner, 5.71 out along x) 0.59 off the face's counterbore (x -8.8 +- 2.0,
                           # z -13.15): the gripper servo's case screw there keeps a straight driver's path along -y
                           # (test_palm_leaves_the_case_screws_driver_paths); the head reaches x 19.2, 5.3 mm off jaw
                           # A (its stem stops at x 8.5: CAMERA_STEM_X). z -10.25 keeps the bosses, the
                           # bracket's foot and the boss screws' heads ARM_STOW_CLEAR off the wrist over the roll's
                           # range and off both jaws, and out of the RGB lens's frame (hard: the bosses,
                           # test_bosses_clear_the_wrist_and_jaws; the bracket and its four screws' heads, ruling P19:
                           # cad.wrist_camera.bracket_tris in camera_package's "part" and the ray tests,
                           # tests/cad/test_wrist_cam_bracket.py) and the depth imagers' (reported only: their shares
                           # of the frame covered, CAMERA_VIEW_ROW's text)
CAMERA_BOSS_H = 12.0       # mm: the bosses' height out of the palm's +y face. Each holds its M3 nut in a slot
                           # (M3_NUT_DEPTH) M3_NUT_WALL under its top, with M3_NUT_WALL round it, the slot's channel
                           # opening outward along x (-x on the -x boss, +x on the +x one); its screw's hole is blind,
                           # M3_PROTRUDE past the tip. The head stands M3_NUT_WALL under its slot; under the -x boss the stem
                           # (cad.parts.gripper_palm.CAMERA_STEM_X) is solid from the +y face to it, but the +x boss
                           # (x 13.5) lies past the stem's end (x 8.5): its head hangs from the one head across both,
                           # with nothing under it
CAMERA_BRACKET_G_LOAD = 5.0  # g (multiples of gravity): the bracket holds the camera and itself at this, in its worst
                           # direction, within ASA_STRENGTH_MPA / 2 at its root (spec C2's 5 g, [M6]; PETG_YIELD_MPA / 2
                           # until it went ASA, 2026-12-07)
CAMERA_STANDOFF_Y = 65.0   # mm: chosen, not measured: the camera's inner face (its hull's least y) stands this far from
                           # the wrist-roll axis along the gripper's y (spec C2, M3). 55.0 first, the spot the user was
                           # first shown and approved (2026-12-05); then 65.0, the user's choice (ruling P17): there,
                           # with the jaws open, the colour frame is clear of the gripper and the wrist (M8), and the
                           # grasp view is better than at 55; it costs about 1 N.cm more on the wrist roll
# The camera's pose on the raised SO-101-style mount, measured by cad.wrist_camera.camera_pose_search (spec C2, C3;
# M1 to M5, M8; test_camera_pose_is_params re-runs it): the depth pair over the jaws' mirror plane, the inner face at
# CAMERA_STANDOFF_Y, the package's top at the wrist-flex axis (61.1 mm up the gripper frame; the roll clears there, so
# it isn't lowered)
CAMERA_SIDE = 1            # measured (camera_pose_search): the gripper's +y side, away from the gear band (M1: the only
                           # side it tries)
CAMERA_PORT = -1           # measured: the USB-C end toward the gripper's -x. Port +1 at the same tilt ties on M5's
                           # first rank (172 item points out of view, with the claws) and loses on the second (its
                           # worst depth item share 0.100, against 0.093)
CAMERA_TILT_DEG = 20.0     # measured: the optical axis leans this far from the gripper's -z toward the gap. Tilts 7 to
                           # 20 pass, either port; under 7 gap points fall out of view, and from 21 up the open
                           # gripper is in the colour frame, its edges included (M8, ruling P18: 0.17% at 21; at 20.5
                           # still clear, at 20.75 30 of its 19203 rays, on the gripper body). Every passing tilt has
                           # RGB item points out of view, fewest at 20 (172; 306 at 19, with the claws), so M5's first
                           # rank takes the top of the band
CAMERA_POSE = ((-0.5, 78.64, 22.83), (0.0, 0.0, 0.984808, -0.173648))  # measured: mm, the camera frame's origin in
                           # the gripper frame (z rounded down, keeping the top under the flex axis), and its rotation
                           # (w, x, y, z), camera_rotation's. The C3 report at it, with the claws (the depth imagers at
                           # camera -x, the gripper's +x at this port, then +x; cad.wrist_camera.grasp_view and
                           # open_view_hidden):
                           # - the item 112.2 mm from the RGB lens along its axis, past CAMERA_DEPTH_MIN (100); item
                           #   points out of view: 172 RGB, 0 and 0 depth (reported)
                           # - hidden by the fingers, the worst degree: the RGB lens's gap 0.000 (no open degree hides
                           #   any) and item 0.033 (pick (320, 30), gripper 14 deg), against CAMERA_RGB_HIDE_MAX; the
                           #   depth imagers' gap 0.250 and 0.250, item 0.067 and 0.093. Pooled over every degree: RGB
                           #   gap 0.000, item 0.001; depth gap 0.004 and 0.004, item 0.009 and 0.004
                           # - palm_block 0.000; grip_block 0.073 (pick (320, 30) at 13 deg) against
                           #   CAMERA_GRIP_BLOCK_MAX
                           # - the open frame (M8, ruling P18; jaws at 96 deg, the wrist at every roll, each lens's
                           #   whole field on a 0.5 deg grid): RGB 0 (the rule; 0 on a 0.25 deg grid too); depth
                           #   0.027 and 0.026, reported (fingers 0.012 and 0.006, gripper body 0.019 and 0.021, the
                           #   wrist 0)
                           # - clearances, the camera and its plug and cable without the bracket: the wrist's roll 26.48 mm
                           #   over its -92 to 97 deg, the jaws 50.43 mm (jaw A at 96 deg), against ARM_STOW_CLEAR. With
                           #   the bracket and its screw heads too (camera_package "part", what CAMERA_JAW_ROW and
                           #   CAMERA_WRIST_ROW hold): the wrist 3.75 mm and the jaws 12.1 mm (cad/README.md)
                           # - stow_half_width_mm 105.9 at roll 0 (reported only, ruling R11); stow_band_mm 44.9 at
                           #   roll -87.5 deg, within ARM_STOW_HALF_Y (60), so D5's |y| band can hold the camera
# The stowed camera's look-ahead view (spec C4 of the 2026-12-03 wrist-camera design; cad.arm.look_ahead, a stow rule in
# cad.arm.stow_passes): the RGB lens sees the ground ahead, and nothing of the robot hides it
CAMERA_LOOK_YAW_MAX_DEG = 15.0  # deg: the stowed camera's optical axis points down and, in plan view, lies within this
                           # of the body's +x (spec C4)
CAMERA_LOOK_X = (500.0, 2000.0)  # mm: the ground it must see runs from this far to this far past the front feet's x at
                           # the walk stance (cad.arm.stow_front_x; spec C4, the spec's call on the numbers)
CAMERA_LOOK_HALF_Y = 300.0  # mm: ... within this of the centre line (spec C4)
CAMERA_LOOK_GRID = 100.0   # mm: that ground's points (cad.arm.look_ground_points) every this along x and y, ends
                           # included: 16 x 7 = 112 (the plan's call)
# SO-101 arm base (spec D2; cad.arm places the arm on the pan turntable unit, cad.turntable, which holds its pan
# STS3215). The arm frame of these comments: origin on the pan output (the official shoulder frame), x forward (the
# arm's direction at pan 0), y left, z up
ARM_BASE_PAN_Z = 54.2      # a design value: kept from the stock base's measurement so the arm's poses hold (turntable
                           # spec 5.9): the pan output above BODY_TOP_Z; the stock base's lowest (to 0.1 mm) at
                           # which the shoulder sweep clears: the bracket's lower arm reaches 46.2 below the output,
                           # ARM_SWEEP_CLEAR over the flange. The row "arm shoulder sweep clears (D2)" fails when it
                           # no longer clears
ARM_PAN_RANGE_DEG = 104.0  # a design value: kept from the stock base's measurement so the arm's poses hold (turntable
                           # spec 5.9): the shoulder pan's range is +- this, the stock base's largest (whole deg, at
                           # most the official 110) its sweep cleared. The row "arm pan range (D2)" reports how far the
                           # unit's sweep would clear (cad.arm.pan_range_that_clears)
ARM_BASE_REAR_X = ARM_PAD_X - ARM_KEEPOUT[0] / 2   # = 50: the arm keep-out's rear edge (body x), where the stock
                           # base's rear face stood, 1 mm ahead of the deck (DECK_FRONT_X)
ARM_PAN_HOUSING = (35.2, 12.4)   # measured (STS3215 STEP; cad.arm.pan_housing_extent): the housing's far end (servo x)
                           # and half-width; the datasheet's body gives 35.0 and 12.35. Its near end is shaft_from_end
# Crush ribs (G1 of the 2026-12-02 grip and STS3250 design; cad.parts.crush_rib): thin ribs on a servo pocket's walls
# (the leg servos' holders, the top plate's cradles, the pan servo's carrier), across the SERVO_CLEAR gap and FIT_CRUSH
# into the housing, so the servo is held with no play. They run along the insertion direction where they can, so they
# print upright; each lies on a flat face of the housing (STS3215 STEP)
CRUSH_RIB_W = 1.0          # a rib's root width on its wall (G1): 2 PRINT_LINE_W (0.84), rounded up. Deliberate MIN_WALL
                           # exception (G1): the ribs are crushed by design
CRUSH_RIB_H = SERVO_CLEAR + FIT_CRUSH   # = 0.7: a rib's apex off its wall (G1), its section a triangle
CRUSH_RIB_LEAD = 2.0       # a rib's lead-in at the end the mating part enters (G1): its apex rises from the wall to
                           # CRUSH_RIB_H over this length, so the servo (or the part slid over it) starts square. A
                           # part printed with its lead-ins on the bed: atan(0.7 / 2) = 19 deg off vertical, inside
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
                           # constraint can stand somewhat higher; creep relaxes it over time. PLATE_ROW counts it on
                           # the ear's ribs, ASA since 2026-12-28 and softer along its layers (43): kept, so it errs high
ARM_PAN_TURN_R = STS3215_GEOM.horn_d / 2 + PITCH_HORN_CLEAR   # = 10.5: the pan servo's horn turns with the
                           # shoulder: the turntable's running check leaves its STEP out within this of the axis from
                           # its housing top up through the coupling's room (cad.turntable._servo_without_horn)
FINRAY_PART_MASSES_G = {   # a recorded figure (measured from the Fin-Ray gripper's 3MF; spec F5 of the 2026-12-02
                           # Fin-Ray design, then at 6 walls and 25 % infill): g, to 0.1, each printed part, the jaws PETG
                           # and the blade TPU. Kept for TWIN_MASS_TARGET_G's 114.6 g row; the 3MF is no longer read, so
                           # nothing re-measures it
    "finray_fixed_jaw": 55.5,
    "finray_moving_jaw": 14.7,
    "finray_blade": 7.9}
# --- The twin-jaw gripper (the 2026-12-03 twin-jaw design; cad.twin_jaw) ---
# Both jaws turn: jaw A on the gripper STS3215's shaft (the gripper joint, where the Fin-Ray design's moving jaw turned,
# §6 of the arm decisions), jaw B on an M3 pin in the palm, 2 TWIN_PITCH_R along -x from the shaft, and a 1:1 pair of
# spur-gear sectors ties them (spec G1). Each jaw carries a TPU claw (cad.claw, TWIN_CLAW_POSES).
# Gripper frame, mm. cad.so101.links() carries it (G10 of its plan).
TWIN_PITCH_R = 20.7        # measured (cad.twin_jaw.pitch_radius; spec G2): mm, each gear sector's pitch radius. Jaw B's
                           # pin is at x 20.2 - 2R = -21.2 and the jaws mirror about x 20.2 - R = -0.5, 0.5 mm off the
                           # wrist's twist axis. The search starts at the hinge's x, 20.2 (the mirror plane on the
                           # axis), and grows by TWIN_R_STEP until jaw B's pin bosses (TWIN_PIN_BOSS_R) clear the
                           # servo by SERVO_CLEAR and the follower's bore by MIN_WALL: the servo's -x end is at
                           # x -15.0, the bosses come 0.0 mm from it at 20.2, 0.14 at 20.5 and 0.54 at 20.7.
                           # test_pitch_radius_is_the_search_result re-measures
TWIN_R_STEP = 0.5          # mm: pitch_radius's step (spec G2)
TWIN_PITCH_R_MAX = 25.0    # mm: pitch_radius's bound (my call): past it the search stops with an error
TWIN_PRESSURE_DEG = 20.0   # the gears' pressure angle: involute teeth, 20 deg full depth (spec G2)
TWIN_MODULES = (1.0, 1.25, 1.5, 2.0)  # mm: the modules gear_choice tries, smallest first (spec G2)
TWIN_FACE_MIN = 6.0        # mm: the narrowest gear face gear_choice tries (spec G2)
TWIN_FACE_STEP = 1.0       # mm: gear_choice's face width step, up to cad.twin_jaw.max_face_mm (spec G2)
TWIN_MODULE = 2.0          # measured (cad.twin_jaw.gear_choice; spec G2, G6, D2): mm, the module whose teeth, at the
                           # narrowest face that fits, take the least stress, within PETG_YIELD_MPA, at the gripper
                           # servo's full stall (2.94 N m: an off-centre item meets one jaw alone). The stress is Lewis's
                           # scaled for the tooth as cut, thinned by TWIN_GEAR_THIN and profile-shifted
                           # (cad.twin_jaw.tooth_stress_mpa, ruling S17). At face 6, the only face that fits
                           # (max_face_mm 6.2): module 1 (41 teeth) 60.4 MPa, 1.25 (33) 56.8, 1.5 (27) 38.3, 2 (20)
                           # 28.6; jaw B's half share when both jaws bear is 14.3. With 21 teeth, until 2026-12-29 (the
                           # joint-fits design), 45.9. Lewis's 28.6 is under ASA's 43 along its layers too, but it
                           # leaves out the root corner's stress peak, about 55 MPa with TWIN_ROOT_FILLET (a 2-D
                           # finite-element tooth loaded at its tip; 40 averaged over 0.25 mm; 109 and 73 with 21
                           # square-cornered teeth). The peak is over PETG's 47 too, so the jaws keep the stronger of
                           # the two plastics. test_gear_choice_is_params re-measures, test_teeth_within_the_in_layer_yield checks
TWIN_TEETH = 20            # measured (cad.twin_jaw.gear_choice): each sector's tooth count on the full circle,
                           # 2 TWIN_PITCH_R / TWIN_MODULE (20.7) rounded down, so the equal profile shift both gears take
                           # for the 2 TWIN_PITCH_R centre distance (R2; cad.twin_jaw.profile_shift) is positive, +0.391
                           # modules, and widens the teeth (21, the nearest count until 2026-12-29, took -0.141, which
                           # narrowed them). A 21-tooth jaw doesn't mesh with a 20-tooth one: print both.
                           # test_gear_choice_is_params re-measures
TWIN_ROOT_FILLET = 0.6     # mm: the fillet in each tooth's root corners (cad.twin_jaw.root_fillet; the 2026-12-29
                           # joint-fits design; square before). The gap between the teeth is the same with fillets up to
                           # 0.8 mm: they end under the part of the flank the other gear's teeth touch
TWIN_FACE = 6.0            # measured (cad.twin_jaw.gear_choice): mm, the gears' face width along the pin.
                           # test_gear_choice_is_params re-measures; test_face_fits_inside_the_housing
TWIN_GEAR_Y = -18.1        # measured (cad.twin_jaw.gear_inner_y; R1): mm, the gear band's servo-side face. The servo's
                           # -y face over any module's teeth about either hinge is at y -17.6, less SERVO_CLEAR, down to
                           # 0.1. The band runs out from it to TWIN_HOUSING_MIN_Y. It and TWIN_PITCH_R are measured
                           # from each other (the rings sit about both hinges, 2 TWIN_PITCH_R apart; the pin's inner
                           # boss ends past this face) and are a fixed point: the servo's face is -17.6 at every R from
                           # 20.2 to 20.7, and R is 20.7 with this face at -17.6, -18.1 or -18.6.
                           # test_gear_band_clears_the_servo re-measures
TWIN_HOUSING_MIN_Y = -28.0  # measured (cad.twin_jaw.housing_min_y): mm, the stock follower's -y outline, where the
                           # band ends. test_housing_width_is_measured re-measures
TWIN_RELIEF_R = 17.5       # measured (cad.twin_jaw.peg_relief; ruling S19): mm, the radius about jaw A's hinge of the
                           # relief in its gear sector's web, on the servo's side. The STS3215 has six 2 mm pegs on its
                           # -y face (at x 6.15, from y -17.6 to -19.3) that stand 1.2 mm into the gear band, 13.3 to
                           # 16.97 mm from the shaft: inside the web (from rf - 2 m, 14.3, to the root, rf 18.3), which
                           # turns over them at every gripper angle. 16.97 + SERVO_CLEAR = 17.47, rounded up to 0.1.
                           # The teeth and the root ring (17.5 to 18.3) keep the full face; jaw B, whose hinge is
                           # 26.5 mm and more from the pegs, has none. test_peg_relief_is_measured re-measures
TWIN_RELIEF_Y = -19.8      # measured (cad.twin_jaw.peg_relief; S19): mm, the relief's floor in the gripper's y: the
                           # pegs' least y, -19.3, less SERVO_CLEAR, rounded down to 0.1. The relief runs from
                           # TWIN_GEAR_Y down to it, 1.7 of the face's 6 mm. test_peg_relief_is_measured re-measures
TWIN_PIN_BORE = 3.2        # mm: jaw B's hub bore, turning on the M3 pin bolt (spec G4)
TWIN_PIN_BOSS_R = max(M3_CLEAR / 2 + MIN_WALL, (M3_NUT_AF + 2 * M3_NUT_WALL) / math.sqrt(3))  # mm, 5.66: the palm's
                           # round bosses that carry jaw B's pin. The inner boss must contain the grown hex that
                           # cad.fasteners' nut-wall check probes round its nyloc slot (M3_NUT_AF + 2 M3_NUT_WALL across
                           # flats, so that over sqrt 3 across the corners' radius), and the shank needs MIN_WALL round
                           # its M3_CLEAR bore: the larger
TWIN_BOSS_T = MIN_WALL     # mm: the outer pin boss's thickness along the pin, under the bolt's head (my call)
TWIN_AXIAL_PLAY = 0.2      # mm: the bosses stand this much wider than jaw B's hub and its two washers, so the nyloc
                           # nut never clamps the hub (R9)
TWIN_GEAR_THIN = 0.15      # mm: each tooth thinned by this for backlash (R3; the spec allows 0.1 to 0.2)
TWIN_SECTOR_EXTRA_TEETH = 2  # each sector covers TWIN_TRAVEL_DEG and this many more teeth at each end (spec G2)
TWIN_TRAVEL_DEG = (-5.0, 100.0)  # measured (cad.twin_jaw.closing_bound_deg; S24, spec K4 of the 2026-12-06 claw
                           # design): deg, the gripper angles the jaws turn through, which the sectors cover (R4) and the
                           # servo is cleared over (R14). Closed: jaw A's claw (at TWIN_CLAW_POSES) reaches the mirror
                           # plane at -4.540 (cad.claw.meet_deg: CLAW_MEET_AT_DEG), where jaw B's, its mirror image,
                           # meets it, so the jaws close no further; rounded down to the whole degree (the Fin-Ray
                           # blades met at -4.820).
                           # Open: the official 100. test_travel_starts_where_the_claws_meet re-measures
TWIN_GRIPPER_RANGE_DEG = (-4.5, 96.0)  # measured (cad.twin_jaw.gripper_range_deg; spec G5, K4 of the 2026-12-06
                           # claw design): deg, the twin gripper's joint range, (closed, open), inside TWIN_TRAVEL_DEG.
                           # Closed: the claws' tips touch on the mirror plane (cad.claw.meet_deg, -4.540, off the 0.1
                           # deg grid: CLAW_MEET_AT_DEG; their gap is 0.123 mm here, 0 at -4.6), the first clear 0.1
                           # deg, as the Fin-Ray range's (the blades' was -4.8). Open: the palm's top plate stops jaw
                           # B's claw carrier at its -x edge (S26): jaw B touches the palm at 97 deg, so 96 is the last
                           # clear whole degree, short of the 100 travel, as with the blades.
                           # test_gripper_range_is_measured re-measures
TWIN_WRIST_CLEAR = 1.0     # mm: over the wrist roll's window (TWIN_WRIST_ROLL_DEG) each jaw link's meshes, the jaw and
                           # its claw, clear the wrist link's (its STS3215 and bracket) by this (rulings S30, S31)
TWIN_WRIST_ROLL_DEG = (-92.0, 97.0)  # measured (cad.twin_jaw.wrist_roll_range_deg; ruling S31): deg, the wrist_roll
                           # joint's range, narrowed from the official (-157.21, 162.79): the widest whole-degree window
                           # about 0 at every degree of which, at every gripper angle of TWIN_GRIPPER_RANGE_DEG (its
                           # ends and every whole degree), each jaw link's meshes clear the wrist link's by
                           # TWIN_WRIST_CLEAR and the palm doesn't touch them. A degree past each end a jaw at or near
                           # closed comes within 1 mm of the wrist bracket (jaw A at 98, jaw B at -93; their gear sectors
                           # reach under it); inside, the least clearance is jaw B's 1.044 mm at -92 (gripper -1), jaw A's
                           # 1.366 at 97 (gripper 5), re-measured with the 20-tooth gears (the 2026-12-29 joint-fits
                           # design; 1.018 and 1.344 with 21). 189 deg: the twin gripper is the same turned a half turn (its jaws
                           # swap), so every grasp has a roll inside it, the picks' (-87.2; the other level root +92.8)
                           # among them. cad.so101.links() carries it. test_wrist_roll_range_is_measured re-measures;
                           # test_wrist_roll_window_is_a_half_turn and test_wrist_clearance_is_the_measured check
TWIN_HOLD_MARGIN = 2.0     # the hold check's least margin: the squeeze's friction over the item's weight (spec G6)
TWIN_HOLD_LEVER = 90.4     # measured (cad.twin_jaw.hold_lever_mm; R7, spec K5 of the 2026-12-06 claw design): mm, the
                           # farthest point of jaw A's claw from its hinge axis (cad.claw.lever_mm: its tip corner, put
                           # at CLAW_LEVER_TARGET), 90.400 rounded up to 0.1 (the longer the lever, the smaller the
                           # margin; the blades' was 90.33). The hold margin (cad.twin_jaw.hold_margin) is then 1.0 x
                           # 2.94 N m / (0.0904 m x 0.150 kg x 9.81) = 22.1: the sim's friction and gripper torque cap
                           # (15.49 with the faces' V counted: mu cos 15.3 - sin 15.3 for mu, CLAW_HOLD_FACE_DEG).
                           # test_hold_lever_is_measured re-measures, test_hold_margin_at_least_two checks
TWIN_HUB_CUT_Y = -15.0     # mm, in jaw A's mesh frame (my call; spec G4): jaw A keeps the stock moving jaw from this y
                           # up (its horn seat and back pivot, the U's two side plates) and builds its claw carrier
                           # below it. The stock jaw's bridge, which joins the side plates, has its top here (it runs
                           # y -15 to -22), so the cut keeps the side plates whole and drops the bridge and fingers,
                           # which the carrier replaces. Jaw B mirrors the carrier, so its carrier starts 15 from its pin,
                           # clear of the servo's -x corner (13.9 from it)
TWIN_PALM_CUT_Z = -37.5    # mm, gripper frame (my call; spec G3): the palm keeps the stock follower from this z up and
                           # drops the finger below. Higher than the spec's -48.4 (where the Fin-Ray fixed jaw ends):
                           # jaw B now swings where the finger hung. The follower's floor under the servo's -x end (x
                           # -19.9 to 1.7) has its top at z -35.75, where the servo sits on it, and its underside at
                           # -37.05; the cut stands 0.45 under that, so the servo pocket stays whole. Jaw B's carrier,
                           # 15 from its pin (TWIN_HUB_CUT_Y), comes down to z -38.4 at gripper 0, and the palm leaves
                           # it its swing room (cad.twin_jaw.swing_room) above.
                           # test_palm_keeps_the_servo_pocket_but_the_band checks
TWIN_COLLISION = {         # measured (cad.twin_jaw.fit_collision; spec G9): the twin gripper's three links' collision
                           # shapes for the sim, in ARM_COLLISION's form, mm in each link's frame, fitted to the parts
                           # as built (not their STLs). Each box as ARM_COLLISION's: its centre to the nearest 0.1, its
                           # half-sizes up to the 0.1 that still covers. `gripper`: the STS3215's box as it is
                           # (ARM_COLLISION's, the stock fit), then the palm's bounding box, square to the link. Each
                           # jaw's link: the jaw's bounding box, square to the link, then its finger, one box over its
                           # claw turned to lie along its ridged face (plan P4 of the 2026-12-06 claw design:
                           # cad.twin_jaw._crest_axes, the best-fit plane through cad.claw.crest_points; along the
                           # crests, the hinge, the plane's normal), so its inner face, toward the mirror plane, sits on
                           # the ridge crests (test_finger_box_faces_lie_on_the_crests). Jaw B's finger box is jaw A's mirrored
                           # (test_finger_boxes_mirror); their roots differ, as the jaws do (jaw A keeps the stock hub).
                           # ARM_COLLISION takes them up. test_collision_fit_is_params re-measures;
                           # test_collision_primitives_cover_the_meshes (tests/test_arm_kinematics.py): every vertex of
                           # the STLs within 1 mm, the volume at most 2.5 x the meshes' hulls
    "gripper": (
        ("box", (22.8, 19.9, 12.5), (7.7, 0.5, -23.4), (1.0, 0.0, 0.0, 0.0)),      # the gripper STS3215
        ("box", (32.6, 32.0, 19.3), (-2.6, 4.0, -18.3), (1.0, 0.0, 0.0, 0.0)),     # the palm, its camera bosses
    ),
    "moving_jaw_so101_v1": (
        ("box", (18.3, 26.5, 24.0), (-4.4, -3.8, 18.9), (1.0, 0.0, 0.0, 0.0)),     # jaw A: root
        ("box", (34.5, 10.0, 10.2), (-1.2, -55.7, 18.9), (0.4829851, 0.4829851, -0.5164546, -0.5164546)),  # its finger
    ),
    "jaw_b": (
        ("box", (17.9, 26.4, 19.8), (4.6, -3.9, 23.2), (1.0, 0.0, 0.0, 0.0)),      # jaw B: root
        ("box", (34.5, 10.0, 10.2), (1.2, -55.7, 18.9), (0.5164546, -0.5164546, 0.4829851, -0.4829851)),  # its finger
    ),
}
TWIN_TOOL_POS = (-0.5, -0.1, -101.96)  # measured (cad.twin_jaw.tool_pos_mm(CLAW_GRIP_DEPTH); spec G8, K3 of the
                           # 2026-12-06 claw design): the twin gripper's tool point, mm in the gripper frame, to 0.01, at
                           # gripper 0: on the mirror plane (x = cad.twin_jaw.mirror_x(), 20.2 - TWIN_PITCH_R), midway
                           # across the two claws (their y extent, -10.1 to 9.9) and CLAW_GRIP_DEPTH (10.8) back from
                           # the fingertips (cad.twin_jaw.tip_z_mm, -112.761) along the approach axis, the gripper's -z:
                           # -101.961.
                           # cad.so101.site's `gripperframe` (the official site's orientation).
                           # test_tool_point_is_measured re-measures; test_tool_point_on_the_mirror_plane checks
TWIN_PART_MASSES_G = {     # measured (cad.twin_jaw.part_masses_g; spec G7, K6 of the 2026-12-06 claw design): g, to 0.1, each
                           # printed part at cad.part.effective_density (R68's slicer rule: a solid skin, the print class's
                           # walls and the top and bottom layers) in its material: the palm ASA and the jaws PETG at "link", the
                           # claw TPU at "claw" (one of the two). Palm 34.1 (38.3 in PETG, to 2026-12-28), jaw A
                           # 18.3 (17.7 before its shoulder, 2026-12-29: cad.parts.gripper_jaw_a.shoulder), jaw B 14.7,
                           # claw 11.2 (the every-face rule the arm used before the claws read 45.7, 18.5, 17.8 and
                           # 11.2).
                           # test_part_masses_are_params re-measures them to 0.05 g, test_part_masses_are_the_slicer_rule
                           # checks the rule
    "gripper_palm": 34.1,
    "gripper_jaw_a": 18.3,
    "gripper_jaw_b": 14.7,
    "gripper_claw": 11.2}
TWIN_MASS_TARGET_G = (FINRAY_PART_MASSES_G["finray_fixed_jaw"] + FINRAY_PART_MASSES_G["finray_moving_jaw"]
                      + 4 * FINRAY_PART_MASSES_G["finray_blade"] + 8 * M3X20_MASS_G)  # g, 114.6 (spec G7): the
                           # printed parts and bolts the twin gripper replaces (the Fin-Ray's two jaws, four blades, eight
                           # screws), what cad.twin_jaw.gripper_mass_g (103.04 on the slicer rule: palm 34.1, jaws 18.3 and
                           # 14.7, two claws 22.4, four M3x35 11.2, pin stack 2.34) is read against. Over it is not a stop
                           # (G7): G13 notes it. The eight stands for the Fin-Ray's M3x20 bolts (M3X20_MASS_G)
TWIN_FINRAY_SLICER_G = 120.9  # measured (twin_jaw._built at effective_density, the blades, the eight M3x20 and the pin stack;
                           # spec K6 of the 2026-12-06 claw design): g, 120.944 unrounded, rounded down to 0.1. The Fin-Ray twin
                           # gripper (palm, two jaws, four blades, eight M3x20, pin stack), measured before the claws replaced the
                           # blades and since recorded: test_finray_slicer_baseline_is_recorded pins it, and the claw gripper is
                           # read against it (checks.GRIPPER_LIGHTER_ROW, hard)
TWIN_INERTIALS = {       # measured (cad.twin_jaw.link_inertials; spec G7, G9): the twin gripper's three links' inertials from
                           # their parts at cad.part.effective_density (R68's slicer rule), {link: (mass kg, CoM m (3),
                           # fullinertia kg m^2 (6: Ixx Iyy Izz Ixy Ixz Iyz))}, in the link's body frame: SI, the units
                           # cad.so101 uses, unlike the rest of this
                           # file. `gripper`: the STS3215 (STS3215_MASS_G spread through its STEP), the palm and the
                           # pin stack (cad.twin_jaw.pin_stack_g, a point mass on the pin at the middle of the stack's
                           # span); `moving_jaw_so101_v1`: jaw A, its TPU claw (at TWIN_CLAW_POSES, cad.part.
                           # effective_density's "claw" class) and its two claw screws (cad.twin_jaw.claw_screw_g each,
                           # point masses at their middles, claw_screw_points); `jaw_b`: jaw B, its claw and screws.
                           # cad.so101.links() carries them. test_link_inertials_are_params re-measures them
    "gripper": (0.0914127913,
            (2.63413352e-05, 0.000803468739, -0.0205511991),
            (2.0562252e-05, 3.33725833e-05, 3.92848537e-05, -1.50242834e-06, 1.7898008e-07, -3.30552903e-07)),
    "moving_jaw_so101_v1": (0.035099558,
            (-0.00142296012, -0.0255454555, 0.0220041418),
            (2.16008195e-05, 7.01146574e-06, 1.78204323e-05, -8.49546486e-07, 2.29906496e-07, -2.240503e-06)),
    "jaw_b": (0.0315521556,
            (0.00158545873, -0.0268059503, 0.0245837389),
            (1.9008904e-05, 5.02189295e-06, 1.69847333e-05, 7.7780189e-07, -1.4521678e-07, -3.84277557e-06)),
}
CAMERA_INERTIAL = (        # measured (cad.wrist_camera.camera_inertial; spec C6 of the 2026-12-03 wrist-camera design):
                           # (mass kg, CoM m (3), fullinertia kg m^2 (6: Ixx Iyy Izz Ixy Ixz Iyz)) in the `gripper` link's
                           # frame, SI like TWIN_INERTIALS. The wrist camera's parts, each once: the Gemini 336 (VENDOR's
                           # 99 g spread through its STEP's solids, at CAMERA_POSE), its bracket (cad.parts.wrist_cam_bracket
                           # in ASA at the palm's print class), its four screws (M3_SCREW_G_PER_MM per mm: two M3x6 into the
                           # camera, two M3x8 into the bosses; point masses at their mid-lengths) and the two boss nuts
                           # (M3_NUT_MASS_G, at their slots' middles). The palm's bosses are in TWIN_INERTIALS' palm, not
                           # here. cad.so101.links() adds it to `gripper`'s TWIN_INERTIALS (so101._combine).
                           # test_camera_inertial_is_params re-measures it
    0.112925427,
    (-5.54780712e-05, 0.0781580998, 0.0264448811),
    (2.88674724e-05, 8.03076705e-05, 7.83997256e-05, 1.43559167e-06, 9.8273424e-07, -7.10226643e-06))
CAMERA_COLLISION = (("box", (44.8, 21.5, 37.4), (-0.5, 65.9, 13.9), (0.0, 0.0, 0.9848078, -0.1736482)),
                    ("box", (6.0, 6.1, 29.3), (-39.0, 92.1, 59.7), (0.0, 0.0, 0.9848078, -0.1736482)))
                           # measured (cad.wrist_camera.fit_collision_box; spec C7 of the 2026-12-03 wrist-camera design,
                           # ruling P24): the wrist camera's two collision boxes, ARM_COLLISION's form, mm in the gripper
                           # frame: A the hull with the built bracket and its screws' heads, B the right-angle plug's head
                           # with the cable's straight run. Each is fitted over its parts of camera_package(CAMERA_POSE,
                           # "part") in the camera's own axes: its centre to the nearest 0.1 and its half sizes up to the
                           # 0.1 that still covers. Two, not one: the one box over all of it has an empty corner at the
                           # camera's -x end that met the lower arm's box at pick xy2 (phase "above", 0.6 mm), while the
                           # real parts stand 24+ mm clear of it. test_camera_box_is_params re-measures; ARM_COLLISION
                           # appends both to the gripper's entries
ARM_COLLISION = {          # the SO-101 links' collision shapes for the sim (spec D1), mm in each link's frame, ("box",
                           # (hx, hy, hz), (x, y, z), (w, x, y, z)) or ("capsule", r, (x0, y0, z0), (x1, y1, z1)). The
                           # four arm links' are measured (fit from the official collision meshes, group 3): each mesh's
                           # bounding box in its link's frame (every official mesh pose is quarter turns there, so the
                           # boxes are square to it), its centre to the nearest 0.1 and its half-sizes up to the 0.1
                           # that still covers. The twin-jaw gripper's three links are TWIN_COLLISION's
                           # (cad.twin_jaw.fit_collision), fitted to its parts as built.
                           # test_collision_primitives_cover_the_meshes re-measures: every vertex within 1 mm (all
                           # inside), the volume at most 2.5 x the meshes' hulls. The stock base has none: the hexapod's
                           # arm base replaces it. The shoulder's third, the new bracket's (the 2026-12-10 arm turntable
                           # design, spec 5.6: the stock rotation_pitch's was (30.0, 23.1, 42.1) at (-17.7, 0.0, 4.1)),
                           # is measured the same way (cad.turntable.bracket_box; test_bracket_box_is_params)
    "shoulder": (
        ("box", (12.5, 19.9, 22.8), (-30.4, 0.0, -41.7), (1.0, 0.0, 0.0, 0.0)),     # the shoulder-lift STS3215
        ("box", (19.1, 27.6, 14.1), (-31.6, 1.2, -24.0), (1.0, 0.0, 0.0, 0.0)),     # its holder
        ("box", (35.4, 23.2, 23.5), (-12.2, 0.0, -14.5), (1.0, 0.0, 0.0, 0.0)),    # the new bracket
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
    **TWIN_COLLISION,
}
ARM_COLLISION["gripper"] = (*TWIN_COLLISION["gripper"], *CAMERA_COLLISION)   # the camera's two boxes last (spec C7): code
                           # that wants the twin gripper's own boxes takes TWIN_COLLISION's, not a position here
STOCK_LINK_INERTIALS = {   # measured (cad.stock_links.link_inertials; python -m cad.stock_links prints it): the stock
                           # printed links' inertials as the user prints them, ASA at PRINT_SETTINGS["arm_link"], each
                           # with its STS3215, without the rest pad (ARM_REST_INERTIAL); the form and units are
                           # SHOULDER_INERTIAL's. The official model's are 0.103, 0.104 and 0.079 kg
    "upper_arm": (0.108795584,
        (-0.0868528177, -0.00748399313, 0.0183873555),
        (4.43147001e-05, 0.000165730585, 0.000158102091, -2.11348869e-05, -1.08744207e-07, 2.06722118e-08)),
    "lower_arm": (0.109864992,
        (-0.0948857178, 0.00298332571, 0.0182451352),
        (3.22145974e-05, 0.000178168164, 0.00016132362, 8.1060863e-06, 1.42953865e-06, -5.0009099e-08)),
    "wrist": (0.0805372972,
        (-0.000123225832, -0.0376293091, 0.0274027607),
        (4.03041375e-05, 2.72769876e-05, 2.30935019e-05, 1.19811583e-08, -5.71939976e-08, 4.36486596e-06)),
}
SHOULDER_INERTIAL = (      # measured (cad.turntable.shoulder_inertial; the 2026-12-10 arm turntable design, spec 5.11;
                           # python -m cad.turntable --inertial prints it): the shoulder link's inertial from its parts,
                           # (mass kg, CoM m (3), fullinertia kg m^2 (6: Ixx Iyy Izz Ixy Ixz Iyz)) in its body frame, SI
                           # like TWIN_INERTIALS. Each at its mesh pose: the new bracket
                           # (cad.parts.arm_shoulder_bracket) and the stock holder, ASA at the "link" class
                           # (cad.part.effective_density); the STS3250 (its VENDOR mass spread through the STS3215
                           # STEP); the turning parts (cad.turntable.TURNING_PARTS, at their densities); both bearings'
                           # inner rings (BEARING_6808_MASS_G over the two rings' volume); the fasteners those parts
                           # book (cad.turntable.shoulder_fasteners, point masses at their middles). The official
                           # model's shoulder (100.006 g, the STS3215 in it) isn't used. cad.so101.links() carries it.
                           # test_shoulder_inertial_is_params re-measures it
    0.186994909,
    (-0.0199626168, -6.98790253e-06, -0.01262393),
    (0.000189795756, 0.000225463495, 8.99102978e-05, -1.89938433e-07, -6.84188346e-05, 1.54832138e-07))
# The stowed arm's rest (spec "The rest" of docs/superpowers/specs/2026-12-04-arm-stow-fold-design.md; rulings SR1, SR2)
ARM_REST_LINK = "upper_arm"  # the link the rest pad is bonded to (ruling SR1): the folding forearm lands on the upper
                           # arm, its parent, so the seat doesn't move with the lift
ARM_REST_PAD_T = 4.0       # mm: the rest pad's TPU over its cheek's flat face (ruling SR2): over MIN_WALL, so it gives a
                           # little under the walking bounces; it prints in the "pad" class (the foot caps' until R72)
ARM_REST_PAD_BOND = "flexible polyurethane adhesive (shoe-repair type)"   # (my call; F13) bonds the pad to the printed
                           # upper arm: TPU is itself a polyurethane, so it takes the TPU and the printed PLA/ASA alike,
                           # and it cures flexible, so the joint gives with the pad instead of cracking under the bounces
ARM_REST_BARE = ((1.8706, -11.8522, -2.2976), (0.0, -0.970641, 0.2405328))
                           # measured (cad.arm_rest.fold_contact(pad=False); test_rest_contacts_are_params): where the
                           # folding forearm meets the bare upper arm, (point mm, unit normal out of the part toward the
                           # forearm) in ARM_REST_LINK's frame: its wrist-servo holder on the upper arm's low cheek's
                           # inner round, at an elbow of 90.72 deg, on the exact solids (SR1's ~92 was a tessellated
                           # estimate: ruling S2-1)
ARM_REST_PAD_NORMAL = (0.0, -1.0, 0.0)
                           # measured (cad.arm_rest.pad_normal; test_pad_normal_is_params): the pads' outer faces' unit
                           # normal in ARM_REST_LINK's frame, ARM_REST_BARE's normal less its part along the elbow axis
                           # (the frame's z): square to that axis, so the forearm, closing about it, meets a line across
                           # both pads (ruling S2-2)
ARM_REST_PAD_SIZE = ((20.5, 9.2), (20.5, 11.3))
                           # mm: each pad's outer face (along, across), the low cheek's (-z) then the high cheek's (ruling
                           # S2-2, F13); along is across x ARM_REST_PAD_NORMAL (+x), across the elbow axis (z). Along:
                           # from 3 mm past the forearm's wrist-servo holder's far end at the seat (x -22.5) to x -5.0,
                           # short of where the shoulder's lift servo and its holder sweep past the cheeks' rounded ends
                           # as the lift turns (ARM_REST_LIFT_MAX_DEG). Across: on the low cheek from 3 mm past the holder's
                           # edge (z -8.2) to -2.0, on the high cheek from 38.6 to the cheek's edge (49.9): each inner
                           # edge stops short of the shoulder's lift servo, which turns between the cheeks (a low pad out
                           # to its cheek's inner edge, z 0.93, comes under ARM_SWEEP_CLEAR from it at every lift)
ARM_REST_PAD_AT = ((-15.25, -12.0, -6.6), (-15.25, -12.0, 44.25))
                           # mm, ARM_REST_LINK's frame: each pad's back centre, in its ARM_REST_PAD_SIZE's middle on its
                           # cheek's flat -y face (y -12.0, the upper arm's STEP: flat for x <= 0, z -8.5 to -3.5 low,
                           # 39.9 to 44.9 high); its outer face's centre lies ARM_REST_PAD_T out along ARM_REST_PAD_NORMAL.
                           # The two differ only along the elbow axis, so the outer faces share one plane
ARM_REST_SEAT_DEG = 88.28  # measured (cad.arm_rest.fold_contact().seat_deg; test_seat_is_inside_the_official_range):
                           # the elbow angle at which the folding forearm first touches the pad (its wrist-servo holder,
                           # on the low pad; 0.1 mm off the high one), to 0.05 deg; within the elbow's official range
                           # (<= 96.8). Bare, it would be 90.72 (ARM_REST_BARE)
ARM_REST_CONTACT = ((-20.7435, -16.0, 18.3), (0.0, -1.0, 0.0))
                           # measured (cad.arm_rest.fold_contact(); test_rest_contacts_are_params): the rest's contact,
                           # (point mm, unit normal out of the pad toward the forearm) in ARM_REST_LINK's frame: the
                           # mid-point of the two pads' contact points (on their shared outer plane: the holder's rounded
                           # edges land on the pads' inner edges, z -2.0 and 38.6), and that plane's normal (ruling
                           # S2-2). S3's statics and S6's sim take it as the one contact
ARM_REST_LIFT_MAX_DEG = 65.0  # measured (cad.arm_rest.pad_lift_max; test_lift_max_is_params): the highest shoulder lift
                           # (deg) at which the pad keeps ARM_SWEEP_CLEAR to the shoulder, every degree from the lift's
                           # lower limit up, floored to 5 (ruling S2-3). Every pick waypoint lifts less
                           # (test_pick_waypoints_lift_within_the_max); the lift's joint limit stays +-100
ARM_REST_INERTIAL = (      # measured (cad.arm_rest.rest_inertial; test_rest_inertial_is_params): the pad's two solids at
                           # the "pad" class's printed TPU density (cad.part.effective_density), (mass kg, CoM m (3),
                           # fullinertia kg m^2 (6: Ixx Iyy Izz Ixy Ixz Iyz)) in ARM_REST_LINK's frame, SI.
                           # cad.so101.links() adds it to that link's (so101._combine). Re-measured on main's slicer
                           # skin (R68) at the merge of main (Task 10): 2.125 g before, with the walls on every face
    0.001725134,
    (-0.0152498243, -0.0138937931, 0.0220835782),
    (1.12995411e-06, 1.18774754e-06, 6.30338744e-08, -6.04386007e-13, 2.3707268e-12, -2.72933752e-09))
ARM_REST_COLLISION = (("box", (10.3, 4.6, 2.4), (-15.2, -13.6, -6.6), (0.7071068, 0.7071068, 0.0, 0.0)),
                      ("box", (10.3, 5.7, 2.5), (-15.2, -13.5, 44.2), (0.7071068, 0.7071068, 0.0, 0.0)))
                           # measured (cad.arm_rest.fit_collision_box; test_rest_box_is_params): the pad's two collision
                           # boxes, ARM_COLLISION's form, mm in ARM_REST_LINK's frame, the low cheek's first: each fitted
                           # over its pad's tessellation in the pads' axes (along, across, normal), its centre to the
                           # nearest 0.1 and its half sizes up to the 0.1 that still covers
ARM_COLLISION[ARM_REST_LINK] = (*ARM_COLLISION[ARM_REST_LINK], *ARM_REST_COLLISION)   # the pad's two boxes last (ruling
                           # S2-2, as the camera's, P24): code that wants the upper arm's own boxes takes the first two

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

# --- The claw gripper (the 2026-12-06 claw design; cad.claw, cad.parts.gripper_claw) ---
# One TPU 95A claw per twin jaw in place of its two Fin-Ray blades (spec K1): the stock SO-101 moving jaw's side
# outline, stretched and grown toward the other claw, a ribbed shell over a root block. mm in jaw A's mesh frame (z the
# hinge, -y toward the tip; the mirror plane TWIN_PITCH_R along -x at gripper 0) but where a name says otherwise. Jaw B
# carries the same part turned a half turn about its mesh y (plan P1).
CLAW_STOCK_OUTLINE = (     # measured (cad.claw.stock_finger_outline; spec K1): the stock moving jaw's finger
                           # (Moving_Jaw_SO101.step below TWIN_HUB_CUT_Y) seen along the hinge, (x, y): its front (least x)
                           # at y -30, -40 ... -80 (cad.claw.STOCK_STATIONS_Y), its tip, then its back (most x) at the
                           # same stations bottom to top. Each station's x is the extent of the finger's section by the
                           # plane y = station over all z (its mid-plane has 1.5 mm slots across it); the tip is the
                           # middle of its lowest edge, the line at y -82 across it. The front is the stock face (x
                           # -8.3) down to y -60, then the lip; the back is a line out to the knee near y -59, then the
                           # steeper taper to the tip. To 0.01; test_stock_outline_is_measured re-measures
    (-8.3, -30.0), (-8.3, -40.0), (-8.3, -50.0), (-8.3, -60.0), (-10.3, -70.0), (-12.3, -80.0),
    (-10.24, -82.0),
    (-6.32, -80.0), (-1.43, -70.0), (3.45, -60.0), (4.76, -50.0), (5.82, -40.0), (6.88, -30.0))
CLAW_TIP_Z_TARGET = -113.375  # mm, gripper frame (spec K3): at gripper 0 the claws' lowest point lands within
                           # CLAW_TARGET_TOL of the Fin-Ray blade tips' (cad.twin_jaw.tip_z_mm on the blades)
CLAW_LEVER_TARGET = 90.4   # mm (spec K3): and the claw's farthest point from its hinge within CLAW_TARGET_TOL of the
                           # blades' (TWIN_HOLD_LEVER on them). cad.claw puts the tip corner this far out
CLAW_TARGET_TOL = 2.0      # mm (spec K3)
CLAW_MEET_DEG = (-4.9, -4.1)  # deg (spec K4): the claws meet on the mirror plane inside this window, so the travel's
                           # closed end, the meeting rounded down to the whole degree, stays TWIN_TRAVEL_DEG's -5.
                           # cad.claw puts the tip corner on the plane at CLAW_MEET_AT_DEG
CLAW_MEET_AT_DEG = -4.54   # deg (spec K4; the task 4 review's ruling): where cad.claw puts the tip corner on the
                           # mirror plane, inside CLAW_MEET_DEG and off the 0.1 deg grid cad.twin_jaw.gripper_range_deg
                           # scans (0.04 past -4.5, 0.06 short of -4.6), so the range's closed end, the first clear 0.1
                           # deg, stands a real gap off the meeting, not float noise (at the window's middle, -4.5, the
                           # tips met on a grid point, 3e-7 mm apart there)
CLAW_WIDTH = 20.0          # mm (spec K1): the claw along the hinge, centred on mesh z 0 (the blades' pair spans 27)
CLAW_SLOT_CLEAR = 0.5      # mm: the root clears each wall of the jaw's slot by this along z
CLAW_CREST_FLAT = 1.0      # mm (plan P4): the ridge crests lie within this of their best-fit plane, the finger box's
                           # cover tolerance
CLAW_THREAD_MIN = 6.0      # mm (spec K2): the far ear's tapped thread at least the Fin-Ray mount's tapped engagement
                           # (its centre rib's, -3 to 3)
CLAW_THREAD_FLOOR = 1.0    # mm: each screw's tip stops at least this short of the far ear's outer face
CLAW_TAP_R = 1.2645        # mm: the far ear's M3 tapped bore radius, the Fin-Ray mount's centre rib's
CLAW_CLEAR_R = 1.7         # mm: the M3 clearance bore radius through the near ear and the claw's root, the Fin-Ray
                           # mount's ears'
CLAW_MOUNT = {             # mm, jaw A's mesh frame (spec K2): where the claw's root seats in the jaw's carrier
    "slot": (-(CLAW_WIDTH / 2 + CLAW_SLOT_CLEAR), CLAW_WIDTH / 2 + CLAW_SLOT_CLEAR),   # the slot along z
    "roof": -22.0,         # the slot's inner end in y, where the root seats: the Fin-Ray mount's slots'
    "ears": (-15.5, 21.0),  # the carrier's outer z faces: the near ear's under the screws' heads (my call: 5.0 thick,
                           # so an M3x35 threads 9.0 into the far ear, 6 needed, and stops 1.5 short of its face, 1.0
                           # needed; at -13.5, 3.0 thick, an M3x30 would thread exactly 6.0), the far ear's 21, as in
                           # the Fin-Ray mount, where it fuses with the band arm (plan P2). The screws' heads stand
                           # M3_HEAD_H proud of the near ear (z -15.5 to -18.5) and are in no clash mesh: they sit inside
                           # the Fin-Ray carrier's envelope (to z -21), which cleared. Move the near ear and re-check them
    "lines": ((-6.0, -25.5), (6.0, -25.5)),   # the two screws' (x, y), along z: the Fin-Ray mount's bore lines
}
TWIN_CLAW_POSES = {        # the claw's pose on each twin jaw, ((x, y, z) mm, (w, x, y, z)) in its mesh frame, one each
                           # (plan P1): jaw A's as built (cad.parts.gripper_claw is drawn in jaw A's mesh frame), jaw B's
                           # a half turn about its mesh y, which is jaw A's mirrored in x (the claw is its own mirror
                           # image through its mid-width, z 0): one part, printed twice.
                           # test_jaw_b_claw_is_jaw_as_mirrored checks it on the solids
    "gripper_jaw_a": (((0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),),
    "gripper_jaw_b": (((0.0, 0.0, 0.0), (0.0, 0.0, 1.0, 0.0)),),
}
CLAW_SCREWS = 4            # the claws' M3 screws, two per claw along the hinge (CLAW_MOUNT["lines"]; plan P2), each
                           # cad.twin_jaw.claw_screw_length() long
CLAW_GRIP_DEPTH = 10.8     # measured (cad.twin_jaw.tip_clearance_mm: spec F4 of the Fin-Ray design on the twin jaws,
                           # spec G8 of the twin-jaw design, K3 of the claw design): mm, the tool point (TWIN_TOOL_POS)
                           # back from the fingertips along the approach axis, to 0.1, so that the lower fingertip clears
                           # the ground by ARM_TIP_CLEAR at every pick pose: both jaws' claws and their finger boxes,
                           # the gripper at the poses' 0, where the two finger boxes are the lowest (5.07 mm here; the
                           # claws 6.43). Newton steps, depth += (clearance - ARM_TIP_CLEAR) / cos(hexapod.arm.
                           # IK_LEAN_DEG), find 10.876 (5.00 mm), and that is rounded down, not to the nearest: to the
                           # 0.1 that keeps the clearance at or above ARM_TIP_CLEAR, a floor (the task 4 review's ruling;
                           # 10.9 leaves 4.98 mm, 11.0 4.89). It replaces the blades' FINRAY_GRIP_DEPTH (10.7).
                           # tests/cad/test_twin_jaw.py test_tips_clear_the_ground re-measures
CLAW_GROW = 1.40           # measured (cad.claw.grow_mm; spec K1), mm: the gripping face's crest line stands this far
                           # proud of the stock face (CLAW_STOCK_OUTLINE's front at y -30, x -8.3) where it meets the
                           # root, at the carrier's -y face (y -30.2). K1's 8 to 12 was an estimate and gave way to the
                           # 2026-12-06 ruling, the face as near parallel at the 40 mm hold as the jaw allows
                           # (CLAW_HOLD_FACE_DEG): cad.claw draws the face from the tip corner (fixed by K3, K4:
                           # CLAW_MEET_AT_DEG) tangent to the front bore's ring, and this is what that leaves (1.403;
                           # 1.41 with the corner at -4.5; the first drawing's was 8.0). To 0.01; test_grow_is_measured
                           # re-measures
CLAW_HOLD_FACE_DEG = 15.3  # measured (cad.claw.hold_face_deg; spec K1), deg: each gripping face's angle to the mirror
                           # plane at the gripper angle that holds the 40 mm item (cad.claw.hold_deg, 19.1: the crests'
                           # nearest point ARM_ITEM_SIZE[1] / 2 from the plane), as near parallel as the jaw allows (the
                           # 2026-12-06 ruling). The face runs from the tip corner tangent to CLAW_WALL round the front
                           # screw's CLAW_CLEAR_R bore, so it leans in as far as that wall lets it (a 3-line wall would
                           # give 14.0, a 2-line 12.7); the root's front above it recedes along the 20 mm line, so the
                           # face's top is the first contact. 15.276 with the tip corner at CLAW_MEET_AT_DEG (15.220 at
                           # -4.5). The first drawing's, with the face 8 proud, was 26.2. The faces' V when the tips
                           # meet: 16.8 (the first drawing's 3.5). To 0.1; test_face_angle_at_the_40mm_hold re-measures
CLAW_WALL = 4 * PRINT_LINE_W  # mm, 1.68 (spec K1, >= 2 lines): the back wall, the gripping wall (behind the grooves'
                           # floors) and the tip, four extrusion lines, so each prints as whole perimeters
CLAW_RIB_T = 3 * PRINT_LINE_W  # mm, 1.26 (spec K1, >= 2 lines): the ribs, three lines: thinner than the walls, so the
                           # cells fold before the walls buckle, as a Fin-Ray's crossbeams
CLAW_RIBS = 5              # the ribs across the inside (my call): five, evenly spaced 9.3 mm apart down the 56 mm
                           # cavity, so six cells 8 mm tall, each backing about two ridges. Fewer let the face bow
                           # between ribs under a pinch, more stiffen the claw: the squeeze test's other knob
CLAW_RIB_DEG = 0.0         # deg from mesh x: the ribs run square to the claw's length, parallel to its root, as the
                           # Fin-Ray's crossbeams run parallel to its base; a tilt is the squeeze test's knob
CLAW_RIDGE_PITCH = 4.0     # mm: a ridge every 4 mm along the gripping face (crests two lines wide, cad.claw.RIDGE_CREST),
                           # a little finer than the blades' ridged edge (theirs 4.9 apart, on the blade mesh), for the
                           # tip pinch of small trash
CLAW_RIDGE_H = 0.8         # mm: each ridge's height over the grooves' floors, about the blades' (0.6) and under half the
                           # wall behind it
PRINT_SETTINGS["claw"] = (4, 0.25)  # (walls, infill) of the claws' print class: four walls, so the CLAW_WALL walls and
                           # ribs print solid as perimeters; the root block's inside at the Fin-Ray blades' designer's
                           # 25 %

# --- Battery and electronics (Task 12) ---
# Body frame. Bought parts are placed by COMPONENT_POS (VENDOR part frame: origin at the bottom-face
# centre, +z up, turned by yaw about z). The pack rides on a printed rail on the bay floor and slides
# out along -x; the rail moves with it (rebalancing) on slots in the floor. A printed deck on posts over
# the top plate carries the Jetson, the two URT-2 bus adapters (the arm's stacked over the legs' on a printed
# frame), the power board (PDB) and the Jetson's ideal diode with its capacitor. (The lidar and its mast came off
# 2026-12-04: the arm's wrist camera is the robot's only sensor. The ESP32, the buck converters, the kill switch with
# its cradle and the Waveshare servo adapter came off 2026-12-06: the parts sheet has none; the XT60 switches the
# robot on and off.)
BODY_FLOOR_TOP_Z = COXA_SERVO_Z - STS3215_GEOM.body[2] - PITCH_BACK_GAP   # = -4.85: the bottom plate's top face
BODY_TOP_Z = COXA_SERVO_Z + PITCH_PLATE_T                                  # = 37.15: the top plate's top face
# The pan turntable (spec 5.1): two 6808 bearings in a hub through the arm pad, the pan servo hanging under the plate
TT_BEARING_GAP = 10.0      # between the two bearings: the user's 10-20, the least, to leave the coupling the most height
TT_FLANGE_T = 5.0          # the new bracket's flange, fused under its cut (Task 5), on the hub's top face
TT_BRACKET_CUT_Z = -4.0    # the shoulder bracket's cut, in the arm frame
TT_HUB_LIP_T = MIN_WALL    # the hub's own shoulder under the lower bearing's inner race (R8: the hub goes in from below)
TT_CLAMP_T = MIN_WALL      # the clamp ring over the upper bearing's inner race, the hub's web beside it (R8)
TT_SERVO_YAW_DEG = 5.0     # the hanging servo's far end turned toward +y about the pan axis
TT_NOSE_CLEAR = 1.0        # the servo's plugs and lead bends clear the floor by this
TT_RUN_CLEAR = 1.0         # the turning parts clear the fixed ones by this
TT_HUB_TOP_Z = BODY_TOP_Z + ARM_BASE_PAN_Z + TT_BRACKET_CUT_Z - TT_FLANGE_T   # = 82.35: the hub's top face, torso z
TT_BEARING_Z = (TT_HUB_TOP_Z - TT_CLAMP_T - 2 * BEARING_6808[2] - TT_BEARING_GAP,
                TT_HUB_TOP_Z - TT_CLAMP_T - BEARING_6808[2])               # = (55.35, 72.35): lower, upper bottoms
TT_HUB_BOTTOM_Z = TT_BEARING_Z[0] - TT_HUB_LIP_T                            # = 52.35: the shoulder's underside
TT_SERVO_TOP_Z = math.ceil((BODY_FLOOR_TOP_Z + TT_NOSE_CLEAR - STS3215_GEOM.cable_exit[2] + BUS_PLUG[2]
                            + BUS_LEAD_BEND_R + BUS_LEAD[1] / 2) * 10) / 10   # = 37.8: the housing top, plugs off the floor
TT_HORN_Z = TT_SERVO_TOP_Z + STS3215_GEOM.horn_h                            # = 39.5: the horn face
# The pan coupling (spec 5.5): two flat PETG flexure discs and a floating spacer between the horn and the hub
TT_COUPLING_TWIST_DEG = 0.25   # the most the coupling twists at the servo's sustained torque (the spec's)
TT_COUPLING_SIDE_N = 20.0      # the most side load the horn takes from the pan axis's offset (the spec's)
TT_COUPLING_OFFSET = 0.3       # the pan axis's assumed offset between servo and hub, mm (the spec's)
TT_COUPLING_FLOAT = 0.5        # the axial float the coupling must allow, mm (the spec's)
TT_COUPLING_FLOAT_N = 12.5     # the most axial force across that float: the user's call 2026-12-11 (was 5, then 10):
                               # 1.0 mm discs so the twist holds with the spacer counted
TT_DISC_BOSS_D = M3_HEAD_D + 1.0   # a disc's boss round each M3 bolt
TT_DISCS = (12.75, 10.0, 1.0, 17.0)   # measured (cad.pan_coupling.discs_search): bolt circle R, link width b, thickness t, spacer L, mm;
                           # the spacer's twist counted (R9), so the search stops where the discs' and the spacer's sum to
                           # the twist limit (was (12.75, 11.0, 0.8, 27.0), the discs alone). With the spacer in ASA the
                           # search's tie-break would take L 18 (14.1 N of side load for 15.8, the float force the same);
                           # kept at 17, so the material moved no part's shape (test_discs_are_the_searchs)
# The turning parts (spec 5.4, 5.5; R8): the hub (cad.parts.arm_pan_hub) goes up through both inner races from below
# and holds them by its own shoulder; the clamp ring (cad.parts.arm_pan_clamp) over the upper race, under the bracket's
# flange; the coupling in the hub's bore. Torso z. The coupling's A axes join the horn adapter to the lower disc and the
# upper disc to the hub's web, its B axes the discs to the spacer
TT_HUB_SEAT_D = BEARING_6808[0]   # = 40: the hub's seats in both inner races, at their bore: FIT_PRESS is a printed
                           # hole's allowance, and a printed outside comes out at or a little over nominal, so this is spec
                           # 5.4's light press (R14; unverified until printed). Above its shoulder nothing of the hub is
                           # wider, so it passes the races from below
TT_HUB_RELIEF = FIT_PRESS / 2   # the tube between the two seats stands this far (radial) inside them, so each race
                           # presses on its own seat's width only, and passes the relief as a slip
TT_HUB_BORE_D = TT_HUB_SEAT_D - 2 * (MIN_WALL + TT_HUB_RELIEF)   # = 33.8: the hub's bore, MIN_WALL inside the relief:
                           # r 16.9, the coupling's room (r 16) and 0.9 more
TT_RACE_FACE_D = 43.0      # the shoulder's and the clamp ring's foot's outside, where they bear on an inner race: its
                           # abutment (R17). A 40x52x7's inner ring shoulder d1 is about 43.1 and its abutment da max about
                           # 43; the 2RS seal lies outside it, and a 44 mm face may ride the seal. UNVERIFIED: measure the
                           # inner ring's land on the bearings in hand. Past it, what turns clears the seals' faces by
                           # TT_RUN_CLEAR
TT_CLAMP_BORE_D = TT_HUB_SEAT_D + FIT_SLIP   # = 40.3: the clamp ring slides over the hub's top
TT_CLAMP_GAP = CRUSH_RIB_H - FIT_CRUSH   # = 0.5: the clamp ring's top under the hub's top (R13), so the bracket's flange
                           # stops on the hub and flattens the ring's crush ribs (the repo's CRUSH_RIB_H) by FIT_CRUSH
TT_CLAMP_D = min(TT_CLAMP_BORE_D + 2 * MIN_WALL,
                 TT_RACE_FACE_D + 2 * (TT_HUB_TOP_Z - TT_CLAMP_GAP - TT_BEARING_Z[1] - BEARING_6808[2] - TT_RUN_CLEAR))
                           # = 46.0: the clamp ring's outside at its top face. Over its foot (TT_RACE_FACE_D) it steps out
                           # at PRINT_OVERHANG_DEG from TT_RUN_CLEAR over the upper race to its top face, 1.5 higher, so
                           # it reaches 46.0, not the 46.3 that would put MIN_WALL round its bore: its wall there is 2.85,
                           # a named exception (R17's foot, ruled R19: the ring carries only the ribs' ~100 N in
                           # compression; cad.parts.arm_pan_clamp)
TT_CLAMP_RIB_DEG = (0.0, 60.0, 120.0, 180.0, 240.0, 300.0)   # arm-frame angles of the clamp ring's radial crush ribs:
                           # six, evenly round, about 17 N each crushed (cad.parts.arm_pan_clamp.clamp_n): the upper race's
                           # clamp in the tens of N, not the kN the flat ring would take
TT_BED_CHAMFER = FEMUR_BED_CHAMFER   # 45 deg lead-in on each press fit's bed edge, so the first layer's flare stays
                           # off the press: the hub's top outer edge, also the edge that enters the races, and the
                           # housing's lower seat's mouth on its flange's underside, where the lower race goes in
TT_BORE_BOLT_R = TT_HUB_BORE_D / 2 - (M3_HEAD_D + FIT_SLIP) / 2   # = 14: the hub bolts' circle, their heads under
                           # the web a counterbore's clearance inside the bore
TT_HUB_BOLT_DEG = (90.0, 180.0, 270.0)   # arm-frame angles of the hub's bolts up into the bracket (R10): the stock
                           # bracket leaves their nuts room only behind and beside the axis (75-285 deg at r 10-14); 45, 135,
                           # 225 and 315 are the coupling's, whose B' heads share the bolts' heads' height (R15)
TT_COUPLING_DEG = 45.0     # arm-frame angle of the coupling's A axes (and +180); its B axes are 90 on, the horn's screws
                           # midway (R10: the horn holes at 0, 90, 180 and 270)
TT_DISC_BOSS_H = TT_RUN_CLEAR   # a disc's bosses stand this proud of its links on its lower face, and the spacer's and
                           # the web's pads under the faces the bosses don't stand on, so the links clear what they bolt to
TT_WEB_BOSS_Z = TT_HUB_TOP_Z - TT_CLAMP_T - M3_NUT_DEPTH - M3_NUT_WALL   # = 74.55: the underside of the web's bosses
                           # on the coupling's A axes, a walled NutSlot under the web's underside (R15: so the nut slides in
                           # under the web, with no groove past the hub's bolts); their pads stand TT_DISC_BOSS_H under it,
                           # on the upper disc's top face
TT_DISC_Z = (TT_WEB_BOSS_Z - TT_DISC_BOSS_H - TT_DISCS[2] / 2 - TT_DISCS[3],
             TT_WEB_BOSS_Z - TT_DISC_BOSS_H - TT_DISCS[2] / 2)   # the lower and upper discs' mid-planes, torso z: the
                           # upper disc's flat top on the web's pads (R16: the stack takes the pads' 1 mm), the lower
                           # TT_DISCS[3] under it
TT_HORN_PLATE_T = SERVO_SCREW_GRIP + M3_HEAD_H   # = 6: the horn adapter's plate on the horn face, its horn screws'
                           # heads counterbored into it over SERVO_SCREW_GRIP of plate
TT_NUT_DRIVER_D = TT_HUB_BORE_D - 2 * TT_DISCS[0]   # = 8.3: the most a 5.5 mm nut driver's OD can be, to put the
                           # coupling's B nuts on from below (cad.pan_coupling's order): on the B axis it reaches up into
                           # the hub's bore
# The unit's fixed parts (spec 5.3): the housing (cad.parts.arm_pan_housing) and the servo's carrier
# (cad.parts.arm_pan_carrier); the flange's bolts, the window and the lead's route in cad.turntable. "Servo" x, y, z
# are the pan servo's VENDOR frame (cad.turntable.servo_location: x to the far end, z 0 on the housing top)
TT_HOUSING_FLANGE_T = M3_HEAD_H + MIN_WALL   # = 6: the housing's flange on the pad, its M3 heads counterbored flush with
                           # MIN_WALL under them, as the stock base's flange had
TT_HOUSING_WALL = MIN_WALL  # the tube round the two outer races' seats: r 29.1 outside the Ø52.2 bore
TT_LEDGE_D = BEARING_6808_RING_D + 2 * TT_RUN_CLEAR   # = 48: the bore between the seats, so each ledge bears on its
                           # outer race alone and clears the inner rings, which turn, by TT_RUN_CLEAR
TT_FLANGE_BOLTS = ((107.0, 28.5), (107.0, -28.5), (90.0, 33.0), (90.0, -33.0), (73.0, 28.5), (73.0, -28.5))
                           # torso xy of the flange's six M3s down into the pad's nuts: 33 or more off the pan axis, so a
                           # hex key (Ø M3_HEAD_D + 2) passes the housing's tube (r 29.1); a pad nut's room ahead of the
                           # front wall (x <= 111.6) and inside W2 (|y| <= 33.1); MIN_WALL + M3_NUT_AF / 2 or more outside
                           # the window (the nearest, (73, 28.5), 7.1 off its +y lug)
TT_SERVO_STRIP_HALF_W = 7.0  # measured (STS3215 STEP): the top cover's raised strip (z 0) is |y| <= this, from x 8.9 to
                           # 34.5; beside it the shoulders lie at the top case holes' mouths (z -1.1), where the carrier's
                           # screw pads bear
TT_CARRIER_REAR_X = ARM_BASE_REAR_X + FIT_SLIP   # = 50.3: the carrier's rear face (torso x), flat on the bed in print;
                           # the window's rear edge, FIT_SLIP behind it, on the keep-out's rear edge
TT_CARRIER_BOLT = (31.5, 21.5)   # servo (x, +-y) of the carrier's two M3s up into nuts in the flange: their nuts' walls
                           # (M3_NUT_AF / 2 + M3_NUT_WALL) 0.4 outside the flange's throat round the carrier; back far
                           # enough that the lugs' window clears the flange's rear bolts, forward enough that the nuts'
                           # walls stay on the flange (its rear edge on ARM_BASE_REAR_X)
TT_CARRIER_SCREW = 16      # the carrier's M3s: its lugs' undersides lie this screw's grip below the nuts' faces, so its
                           # walls reach 10.55 down the servo's sides (under the pad), room for the crush ribs
TT_CARRIER_RIB_X = (CRADLE_RIB_X, 30.0)   # servo x of each side wall's two crush ribs: at the output end, as the coxa
                           # cradles' (on the flats past the corner chamfers), and at the far end, 1.2 ahead of the top's
                           # corner notches (STEP: x 31.2)
TT_RIB_SKEW = CRUSH_RIB_H * math.tan(math.radians(PRINT_OVERHANG_DEG + TT_SERVO_YAW_DEG)) - CRUSH_RIB_W / 2
                           # = 0.334: CRUSH_RIB_SKEW for the carrier's ribs, which print lying down on walls the servo's yaw
                           # tilts TT_SERVO_YAW_DEG off vertical: the down-facing flank at PRINT_OVERHANG_DEG on the wall
                           # that leans out over the bed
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
                           # pack's top plus BATT_CLEAR, plus room for M3 heads under the deck over the bay (the
                           # kill cradle's until 2026-12-06; the URT-2 boards' bolts since)
DECK_FRONT_X = ARM_PAD_X - ARM_KEEPOUT[0] / 2 - 1.0   # = 49: 1 mm behind the arm pad's keep-out
DECK_HALF_W = 90.0         # the deck's front part (from the Jetson's rear web forward): y extent, the plates' edge
                           # between the hips (the plate outline trims it)
DECK_WEB = 6.0             # deck rim and webs round its lightening windows (2 MIN_WALL)
DECK_POSTS = ((42.0, 80.0), (42.0, -80.0), (-42.0, 80.0), (-42.0, -80.0))  # post centres (x, y): on the top
                           # plate's side strips over W5 and W6, whose bosses take their M3s (cad.body_walls), clear of
                           # every horn arm's sweep
DECK_POST_D = 12.0         # post tube diameter: a tube on its end prints on at least PRINT_FIRST_LAYER_MIN (was 10, from
                           # M3_CLEAR + 2 MIN_WALL rounded up, while the posts were part of the deck)
DECK_HEAD_SINK = 1.0       # the posts' M3 heads sit in counterbores this deep in the deck's top, the rest proud of it
DECK_POST_PRELOAD = ()     # posts whose M3 can't go in from above once the deck's boards are on, dropped into the post
                           # before what blocks it goes on (cad.body.post_screw_problems): none now, every post's M3 is
                           # driven from above before the adapter frame and the arm's URT-2 go on (DECK_AFTER_POSTS)
DECK_AFTER_POSTS = ("adapter_frame", "urt2_arm")  # body solids that go on after the deck's post screws are driven, so
                           # the post-screw checks skip them (cad.body.post_screw_hits, post_key_hits): the frame drops
                           # over its four bolts' tips (held in the deck by their lower nuts) and the arm's board goes
                           # on it; the frame's outer rail and the board both cover the (-42, -80) post's head
DECK_NUT_BOSS_T = BODY_WALL_BOSS_H  # = 6.9: the deck nut's boss under the top plate, its column's boss in W5 or W6;
                           # the NutSlot M3_NUT_WALL off its underside, its channel outboard (BR24)
PDB_PLUG_ROOM = 16.0       # room at the PDB's XT60PW end for the pack's XT60 plug (16 long) to go in, along the board
                           # (the "pdb_plug" keep-out, cad.body.component_keep_outs)
PDB_HOLE_PITCH = 30.5      # the PDB's four M3 holes, square (the GetFPV and Flymod listings)
PDB_BOARD = 36.0           # ESTIMATE: the square board the holes centre on, at the box's end away from the XT60PW (the
                           # VENDOR frame's -x end)
PDB_PCB_T = 1.6            # ESTIMATE: its PCB
PDB_SPACER = M3_NUT_H      # the PDB hangs under the deck on its four screws, a nut on each between the deck and the board
DECK_TIE_GAP = 1.0         # tie slot to the component's edge: the fuse panel's tie slots, off the fuse's long sides
                           # (cad.parts.fuse_panel.tie_slots, FUSE_PANEL_NOTCH)
CASE_X = DECK_FRONT_X - CASE_PLAN[0] / 2   # = -9.165: the Jetson's case's centre (x; its ports toward +y), its ears'
                           # front on the deck's front edge
CASE_Y = 0.5               # the case's centre (y): 0.5 toward +y (the user's call, 2026-12-08), so the cover's -y ears
                           # clear the arm's URT-2 when it is lifted off (CASE_LIFT_CLEAR) and the deck keeps MIN_WALL at
                           # its edge round the URT-2s' outer bolts (they stay where they were)
CASE_LIFT_CLEAR = 0.3      # mm: the cover lifted straight up off its magnets clears every body solid but the kit and the
                           # deck by this, all the way up (cad.checks.cover_lift)
# Body bus leads (R25, R28): from each hip's groove exit (BODY_LEAD_EXIT_X) on edge along the floor to a riser,
# up through the top plate (a window, or an opening the plug passes) to BODY_LEAD_RUN_Z, then under the deck to
# BODY_LEAD_GATHER_Y, along it to the deck's front edge, and up as one bundle through a notch there
# (DECK_LEAD_NOTCH, open to the edge: laid in) to the legs' URT-2's ports on the deck
BODY_LEAD_RISE_X = 40.0    # the corner legs' risers, x +-: inside the side boxes (W1 to W6 ahead of the middle hips, W4
                           # to W5 behind them), between W7 and the deck posts' columns
BODY_LEAD_RISE_Y = 70.0    # their y +-: on the top plate's side strip, past W4's outer face + BODY_TOP_WEB (67), where
                           # the plate stays whole over W4
BODY_LEAD_MID_Y = 42.0     # the middle legs' risers, y +-: inside the main box, up through their openings in the top
                           # plate (cad.parts.body_top.lead_openings)
BODY_LEAD_IN_X = -10.0     # where the rear legs' leads turn inward under the deck, ahead of the bay
BODY_LEAD_DROP = 13.0      # the leads' run this far under the deck (and 1 mm more): where it was checked under the
                           # ESP32 that hung there; the ESP32 went 2026-12-06 (the parts sheet has none), the run stayed
BODY_LEAD_RUN_Z = DECK_Z - BODY_LEAD_DROP - BUS_LEAD[1] / 2 - 1.0   # = 51.4, 7.5 over the horn arms
BODY_LEAD_GATHER_Y = -69.0  # where the leads gather under the deck (y), under the legs' URT-2's port end, inside
                            # the deck post at (42, -80)
BATT_LEAD_PASS = (20.0, 10.0)  # ESTIMATE: the battery leads' pass through the top plate (x, y): the fuse's lead
                               # up to the PDB on the deck, with its XT60 plug (spec 4; the kill switch went
                               # 2026-12-06)
BATT_LEAD_PASS_XY = (40.0, -33.0)  # its centre: inside the main box beside the fuse, MIN_WALL and more inside W1 and
                                   # W2's jog, clear of the arm pad and the deck posts; the fuse at x 37 or x 42 stands
                                   # beside it in plan (y -26.5 .. -11.5), so the leads rise straight up
DECK_LEAD_NOTCH = (43.5, -74.0, -64.0)  # the bundle's notch in the deck's front edge: x0 (open to DECK_FRONT_X), y0,
                                        # y1; ahead of the legs' URT-2's port end, beside the post
# The URT-2s (VENDOR "urt2"; COMPONENT_POS "urt2_legs" on the deck and "urt2_arm" on the adapter frame over it, one hole
# pitch behind, so the boards share two bolts). M3 bolts up from under the deck, heads in the room DECK_Z keeps, nuts on
# the boards' tops
URT2_HOLE_PITCH = (48.8, 28.8)  # its four M3 holes (x, y), centred on the board (the Evelta listing)
URT2_HOLE_KEEP = 6.5       # the room its envelope (a datasheet box) keeps round each hole, top to bottom: the frame's
                           # ADAPTER_FRAME_D tubes stand in it on the lower board's PCB
URT2_PCB_T = 1.6           # its PCB (estimate)
BOX_HOLES = {"urt2": (URT2_HOLE_PITCH, URT2_HOLE_KEEP)}  # datasheet boxes with holes through them: (x, y) pitch, the
                           # room kept round each (cad.vendor_parts)
# The URT-2's ports (ESTIMATE: the listing gives the board, not its headers; the Waveshare's were estimates too): two
# 3-pin bus ports on the board's top face near its +x end, plugs pushed in from above, their long side (BUS_PLUG[1])
# along x
ADAPTER_PORTS = ((21.4, -6.0), (21.4, 6.0))  # port centres (x, y) in the URT-2's part frame, 6.5 from its +x end
PLUG_FINGER = (4.0, 15.0)  # room to push a plug home: margin round its footprint, height above its top
ADAPTER_STACK_GAP = 5.0    # the arm's URT-2 over the legs': gap between their envelopes (the frame's rails in it)
ADAPTER_FRAME_D = 6.0      # the adapter frame's tubes round the arm board's bolts, and its rails' width (2 MIN_WALL)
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
    "jetson": (CASE_X, CASE_Y, _DECK_TOP - CASE_RECESS_D, 0.0),  # in its case, the case's front (its ears) on the
                                                            # deck's front edge, 1 mm behind the arm pad's keep-out; the
                                                            # kit in the deck's recess (cad.parts.deck.recess)
    "urt2_legs": (10.0, -70.9, _DECK_TOP, 0.0),             # the legs' URT-2: beside the case, 2 mm off its -y face or
                                                            # with its outer holes MIN_WALL in from the deck's edge,
                                                            # whichever is nearer the case; its ports open upward at its
                                                            # +x end, MIN_WALL and more short of the lead notch, and
                                                            # further back (rounded down to 0.1) until its front edge is
                                                            # 0.5 behind the (42, -80) post's counterbore and its front
                                                            # holes' heads under the deck 0.5 off that post's tube
    "urt2_arm": (10.0 - URT2_HOLE_PITCH[0], -70.9, _DECK_TOP + VENDOR["urt2"].size[2] + ADAPTER_STACK_GAP, 0.0),
                                                            # the arm's: one hole pitch behind the legs', at its y, on
                                                            # the adapter frame ADAPTER_STACK_GAP over it
    "pdb": (16.0, 57.24, DECK_Z - PDB_SPACER - VENDOR["pdb"].size[2], -90.0),
                                                            # under the deck on PDB_SPACER nuts, turned (its XT60PW end
                                                            # toward -y, the plug's room along it): 2 mm behind the
                                                            # (42, 80) post's tube; its outer hole row's countersink
                                                            # MIN_WALL in from the deck's +y edge
    "jetson_diode": (14.0, -15.0, DECK_Z - VENDOR["jetson_diode"].size[2], 0.0),
                                                            # lying down under the deck, taped to a solid pad in it
                                                            # (nothing through the case's recess): ahead of the battery
                                                            # bay, behind the battery leads' pass, over the body leads'
                                                            # run; no rule, placed by hand
}
COMPONENT_PART = {"urt2_legs": "urt2", "urt2_arm": "urt2"}  # COMPONENT_POS names that aren't VENDOR names: their part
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
                              # the body's rear edge)
BATT_SLIDE_STEP = 4.0         # the battery slide-out check moves the pack this far per step
XT60_PULL = 10.0              # room ahead of the body's XT60 socket to pull it off the pack's plug

# --- Mass report (Task 14, cad.mass_report) ---
COM_CENTRE_MAX = 15.0      # mm: without the arm, at the walk stance, the robot's CoM lies at most this far off the body
                           # centre along x and along y. R39 (was the brief's 10): the spec asks for the no-arm CoM to be
                           # reported; its stability requirement is the tripod margin; the robot carries a 1 kg arm
                           # forward, so a slightly rearward no-arm CoM is wanted
