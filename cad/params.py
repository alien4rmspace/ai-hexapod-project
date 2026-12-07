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
TIBIA_LEN = 180.0          # knee axis -> foot contact point
FOOT_R = 12.0              # foot cap tip radius = sim foot sphere

# --- Stances (brief section 2): reach = femur axis -> foot, horizontal; height = femur axis -> ground ---
WALK_REACH, WALK_HEIGHT = 85.0, 120.0
LOW_REACH, LOW_HEIGHT = 100.0, 94.0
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
KNEE_RANGE_DEG = (28.0, 160.0)    # knee included angle. R26: the CAD brief section 5 default was (20, 160);
                                  # the tibia clears the femur and knee servo from 27.1 (Task 9), 28 leaves
                                  # margin. The sim's tibia_range_deg derives from this

# --- Loads and stiffness (brief section 4): worst of walking and low stance ---
FEMUR_LOAD_NM = 1.65       # femur joint torque
TIBIA_LOAD_NM = 0.3        # knee joint torque
SHOCK_FACTOR = 2.0         # dynamic load multiplier
DEFLECTION_MAX = 1.0       # allowed foot deflection under the governing load, mm (cad.stiffness)
PETG_E = 1800.0            # PETG Young's modulus, MPa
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

# --- 623 bearing ---
BRG_ID, BRG_OD, BRG_W = 3.0, 10.0, 4.0   # bore, outer diameter, width

# --- Fasteners and fits (brief section 7) ---
M3_CLEAR = 3.4             # M3 clearance hole diameter
M3_NUT_AF = 5.8            # nut pocket across flats
M3_NUT_DEPTH = 2.8         # nut pocket depth; a side-loaded nut slot's thickness (>= M3_NUT_H + FIT_SLIP)
M3_NUT_WALL = 2.0          # wall left behind a nut pocket; on both faces of a nut slot
M3_NUT_H = 2.4             # nut height
M3_HEAD_D = 5.5            # screw head diameter
M3_D = 3.0                 # screw shank diameter (nominal): the axle screws' fit checks model the screw this thick
M3_HEAD_H = 3.0            # screw head height
M3_PROTRUDE = 0.5          # thread past the nut
M3_NYLOC_H = 4.0           # M3 nyloc (nylon-insert lock) nut height, ISO 10511: jaw B's pin (twin-jaw design R9)
M3_WASHER_T = 0.5          # M3 flat washer thickness, ISO 7089
M3_WASHER_OD = 7.0         # M3 flat washer outer diameter, ISO 7089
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
PRINT_LINE_W = 0.42           # extrusion line width
PRINT_SETTINGS = {"link": (5, 0.40), "frame": (3, 0.20), "foot": (3, 0.15),
                  "finray": (6, 0.25)}  # (walls, infill); finray: the Fin-Ray gripper's designer's profile (spec F5)

# --- Servo masses, g ---
STS3215_MASS_G = 55.0      # datasheet
STS3250_MASS_G = 74.5      # retailer listing
M3X20_MASS_G = 1.6         # estimate: a DIN 912 M3x20 steel screw; the Fin-Ray gripper's bolts (spec F5)
FINRAY_BLADES = 4          # the Fin-Ray gripper's blades: two per jaw, each on its own plate
FINRAY_BOLTS = 2 * FINRAY_BLADES   # the Fin-Ray gripper's M3x20 screws: two per blade plate
M3_NYLOC_MASS_G = 0.5      # estimate: an M3 steel nyloc nut (ISO 10511)
M3_NUT_MASS_G = 0.3        # estimate: an M3 plain steel hex nut (DIN 934): the wrist camera bracket's two boss nuts
M3_WASHER_MASS_G = 0.12    # estimate: an M3 steel flat washer (ISO 7089)
M3_SCREW_G_PER_MM = M3X20_MASS_G / 20  # estimate: g per mm of an M3 screw's length, from the M3x20's

# --- Arm mount (brief section 6) ---
ARM_MOUNT_PITCH = 40.0     # square bolt pattern side
ARM_MOUNT_HOLES = 4        # bolt count

# --- Battery (brief section 6) ---
BATT_W, BATT_L, BATT_H = 110.0, 70.0, 56.0   # battery pack envelope
BATT_MASS_G = 690.0
# The battery's slide travel for balancing, BATT_RAIL_TRAVEL, follows from the bay (Task 12, below)

# --- Other design calls ---
MASS_WIRING_ALLOWANCE_G = 150.0   # wiring, fasteners, bearings (estimate)
LIDAR_CLEARANCE = 10.0            # the lidar's scan plane above the legs' highest point over the gait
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
    "d500": VendorSpec("ldrobot_d500.step", (54.0, 46.29, 35.0), 45.0, _NO_ALIGN,
                       "vendor (Waveshare D500 wiki); STEP pending"),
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
CAMERA_BACK_HOLES = ((-22.5, 0.0, -18.65), (22.5, 0.0, -18.65))  # measured: the two mounting holes' axes on the back face (45.0 apart, radius 1.32)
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
FEMUR_END_WALL_T = 4.0     # far-end wall behind the knee servo
FEMUR_BRIDGE_T = 4.0       # wall joining the hip cheeks, from x = PITCH_CLEVIS_R
FEMUR_HIP_BOX_END = 40.0   # x where the closed box joining the hip cheeks ends (MIN_WALL end wall)
FEMUR_RIBS = (57.0, 69.0)  # beam rib start x, MIN_WALL thick. In the print pose the bottom flange
                           # bridges <= 17 mm between walls (bridge wall, hip box end wall, ribs)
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

# --- Print pose (Task 7, R14) ---
PRINT_OVERHANG_DEG = 45.0  # steepest unsupported overhang, from vertical
PRINT_TEARDROP_MIN_D = 6.0  # horizontal holes this size and up get a teardrop roof (bridged flat at r)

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

# --- Tibia (Task 9) ---
# Tibia frame = the sim's tibia link at zero angle: origin on the knee axis, y along it, the
# tibia hanging along -z (perpendicular to the femur), x the way the foot swings at positive sim
# angles. The knee is the pitch stack (pitch_stack(STS3215_GEOM)) with the femur as holder and the
# tibia as rider: hub and horn cheek on the knee STS3215's horn, idler cheek on a 623 on the
# femur's axle. Below the knee the cheeks run on as side walls joined by a web on the front face
# and ribs (a channel open at the back) down to a solid block, the shoulder, and the spigot the TPU
# foot cap presses onto. The tibia prints on its front face: a plane tangent to the hub that runs
# to the spigot's flat at the shoulder (about 2 deg off the tibia axis).
TIBIA_FOLD_DEG = 30.0      # smallest knee angle (brief convention) the tibia is shaped for: between its cheeks
                           # it keeps PITCH_CLEVIS_CLEAR off the femur's flanks (FEMUR_HALF_H) from here to
                           # KNEE_RANGE_DEG[1]. The gait needs 33; measured, the tibia clears the femur and
                           # knee servo from about 27; the CAD brief section 5 default of 20 is not reached
TIBIA_HALF_D = PITCH_HUB_D / 2  # = 12: the front face's distance from the knee axis (tangent to the hub, which
                           # rests on the bed in print); the back face is at x = -TIBIA_HALF_D
TIBIA_KNEE_R = 17.0        # cheek round ends about the knee axis: >= TIBIA_HALF_D * sqrt(2) = 16.97, so they meet
                           # the bed at PRINT_OVERHANG_DEG; MIN_WALL round the horn-screw counterbores (r 9.9)
TIBIA_WALL_T = 4.0         # side walls (the channel's flanges), inner faces on the cheeks' inner faces
TIBIA_WEB_T = MIN_WALL     # web on the front face, between the side walls
TIBIA_RIB_T = MIN_WALL     # ribs across the channel, web to back face
TIBIA_RIBS = (-45.0, -75.0, -100.0, -122.0)  # rib centre z
TIBIA_FOOT_HALF_W = FOOT_R  # side walls' outer faces at the foot block: flush with the cap's sleeve
TIBIA_FOOT_BLOCK = 10.0    # solid block closing the channel above the shoulder; carries the spigot
TIBIA_SPIGOT_R = 9.0       # foot-cap spigot radius: FOOT_R - TIBIA_SPIGOT_R - FIT_PRESS / 2 = 2.9 of TPU round it.
                           # Flat on its front (the bed plane), whose edges rise at PRINT_OVERHANG_DEG
TIBIA_SPIGOT_L = 16.0      # spigot's round length: shoulder to the foot centre, where its 45 deg end cone starts
TIBIA_CAP_BOLT_SEAT = 8.5  # the cap cross-bolt's head seat, |y| off the foot axis: a counterbore floor inside the
                           # spigot's round (8.52 across the head), so the head bears on PETG and sits in the cap's
                           # hole 0.5 under its surface, retaining it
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
KNEE_MIN_AT_FEMUR_MIN = 34.5  # R27, measured (Task 10, cad.leg): with the femur at FEMUR_RANGE_DEG[0] the knee
                              # folds only to this; below it the foot cap runs into the coxa bracket's yaw idler arm
                              # under the yaw axis (the body is there too). Not a gait pose; the sim's per-joint
                              # ranges can't express it. The rows "knee floor at the femur's floor (R27)" and "R27
                              # boundary pose vs body" print the value to set when it no longer holds

# --- Body (Task 11) ---
# Body frame: x forward, y left, z up, z = 0 at the femur axes. The hips and the legs' outward
# directions are hexapod.config.leg_mounts (cad.body.hip_location gives each leg frame). At each hip
# the yaw stack (pitch_stack(STS3215_GEOM) on end, COXA_SERVO_Z) sets the plates: the bottom plate
# is the holder arm, z -11.85..-4.85 (the coxa axle's nut in a side-loaded slot, R21), the top plate
# the holder plate on the coxa housing, z 33.15..37.15 (its hub slot open outward, R19). Both are
# flat sheets, each printed on its top face; printed spacer walls between them are bolted to both.
BODY_LEG_CLEAR = PITCH_AXIAL_GAP  # plates and spacers keep this far (plan view) off every leg's swept bracket,
                                  # STS3250 and femur over COXA_RANGE_DEG: r 37.48 where the spine passes
BODY_FRONT_X, BODY_REAR_X = 118.0, -131.0  # the plates' x extent (bed fit: 249 mm), front at the arm pad, rear at
                                           # the battery bay's floor; the legs' sweeps trim the corners
BODY_HALF_W = 124.5        # the plates' y extent (bed fit: 249 mm): it trims the middle hips' noses
BODY_BOTTOM_RIM = 6.0      # bottom plate webs and rim round its lightening windows (2 MIN_WALL)
BODY_BOTTOM_THIN = 4.0     # bottom plate thickness (MIN_WALL + 1) away from the hips, the spacer walls, its rim and
                           # webs: its underside steps up there, the top face stays flat
BODY_TOP_WEB = 8.0         # top plate webs and rim round its lightening windows
BODY_HIP_MARGIN = MIN_WALL  # both plates stay whole this far round each hip's keep zone (cad.body.hip_keep: the
                            # nose ahead of the hip axis, the coxa servo's footprint and case-screw pads, and on
                            # the bottom plate the coxa lead and the body lead's groove), so their lightening
                            # windows keep clear of the yaw joint
# Arm pad (brief section 6): ARM_MOUNT_HOLES x M3_CLEAR on the ARM_MOUNT_PITCH square, on the top plate
ARM_PAD_X = 90.0           # pad centre x (y = 0), level with the front hips
ARM_PAD_T = 8.0            # top plate thickness under the pad: an M3 nut pocket from its underside under each hole
                           # keeps M3_NUT_WALL above it (arm_base's M3 screws are in the BOM; the kit's own screws aren't)
ARM_PAD_HALF = float(math.ceil(ARM_MOUNT_PITCH / 2 + (M3_NUT_AF + 2 * M3_NUT_WALL) / math.sqrt(3)))
                           # = 26: half-size of that thickened square: ARM_MOUNT_PITCH / 2 + the walled nut hex's
                           # corner, (M3_NUT_AF + 2 M3_NUT_WALL) / sqrt(3) = 25.66, rounded up; its local ribs are the
                           # two spacer walls either side (ARM_PAD_RIB_Y)
ARM_PAD_RIB_GAP = 0.5      # those walls' inner faces off the thickened square
ARM_PASS_D = 20.0          # cable pass-through for the arm, through the pad's centre into the body
ARM_KEEPOUT = (80.0, 80.0, 150.0)  # box kept free above the arm pad (x, y, z), centred on the pad, standing on its top
                                   # face (brief: keep the area free of other components)
# SO-101 arm checks and pick task (docs/superpowers/specs/2026-12-02-so101-arm-design.md)
ARM_SWEEP_CLEAR = 2.0      # mm: the swept arm clears everything under and beside it by this (spec D2 sweep check)
ARM_STOW_CLEAR = 3.0       # mm: the stowed arm clears the body, deck, Jetson, mast and legs by this (spec D5)
ARM_STOW_SEAT_MIN_NM = 0.05  # N*m: the least the stowed elbow's gravity must push the forearm into its rest (rule 5,
                           # SR4): the rest holds the forearm down against the walking bounces, not just balances it
ARM_STOW_TORQUE_FRAC = 0.25  # fraction of each arm servo's sustained torque the stowed arm may need to hold itself (spec D5)
ARM_STOW_HALF_Y = 60.0     # mm: every stowed arm part but the jaw links stays within |y| <= this (spec D5; rule 4 of
                           # the 2026-12-04 arm stow fold design)
ARM_STOW_JAW_HALF_Y = 120.0  # mm: the jaw links' (cad.so101.JAW_LINKS: both jaws and their blades) stowed |y| band, the
                           # user's decision of 2026-12-06 (rule 4, pre-flight F1): past ARM_STOW_HALF_Y only above
                           # the legs' top + ARM_STOW_CLEAR (cad.body.leg_max_z), and within this. Measured 111.9 fully
                           # open at roll -90 (pre-flight F1), plus 8
ARM_STOW_FRONT_REACH = 80.0  # mm: the stowed gripper link and what rides on it (cad.so101.GRIPPER_LINKS: the jaws, the
                           # blades, the camera and its bracket) may reach this far past the front feet
                           # (cad.arm.stow_front_x); every other part stays behind them (rule 4: the measured 75 mm,
                           # plus 5 for the twin jaw and the camera)
ARM_STOW_APPROACH_YAW_DEG = 15.0  # deg: the stowed gripper's approach axis points down and, in plan view, lies within
                           # this of +x, at any pitch (rule 2; cad.arm.forward_ok)
ARM_STOW_LOOK_DEG = 15.0   # deg down: the stowed camera's pitch on its optical axis (cad.arm.look_pitch_deg) that the
                           # stow search's ranking aims at, the user's choice (rule 2): an aim, not a rule
ARM_STOW_DEG = (0.0, -70.0, 88.28, -18.0, -90.0, 96.0)   # measured (cad.arm.stow_search;
                           # test_stow_is_the_search_result re-runs it): the stowed arm's joint angles, deg
                           # (shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll, gripper; spec D5 as the
                           # 2026-12-04 fold design amends it). The SO-101 fold: the elbow at the seat
                           # (ARM_REST_SEAT_DEG itself, the forearm on its rest pad), the wrist rolled -90 and the
                           # gripper fully open (TWIN_GRIPPER_RANGE_DEG's open end, ruling SR10); the approach 0.28 deg
                           # down, the camera 20.26 deg down (the ranking's aim, ARM_STOW_LOOK_DEG, is out of reach at
                           # roll -90: F2)
ARM_PICK_X = (260.0, 340.0)  # mm: pick zone, ground points in the body frame x (27 to 107 mm ahead of the front feet; spec D6)
ARM_PICK_Y = (-60.0, 60.0)   # mm: pick zone, y
ARM_PICK_GRID = 5          # the reach check's grid is ARM_PICK_GRID x ARM_PICK_GRID over the zone
ARM_PICK_TOOL_Z = 20.0     # mm: the height above the ground of the held item's centre (the grasp point) at the pick,
                           # where the reach check (grasp_ik) and the pick hold it
ARM_TIP_CLEAR = 5.0        # mm: the lower fingertip above the ground at a pick, at the walk stance (spec F4 of the
                           # Fin-Ray design, kept for the twin jaws by spec G8: the fingertips clear the ground), over
                           # both jaws' blades and their finger boxes in ARM_COLLISION: the tool point sits
                           # FINRAY_GRIP_DEPTH back from the fingertips so that it does (cad.twin_jaw.tip_clearance_mm;
                           # the two finger boxes bind, 0.3 mm under the blades). It covers the sim's settle and sag
                           # under the held item at the zone's near edge, x 260 (measured on the twin jaws at
                           # test_holding_150g_every_zone_point's hold: the torso about 1.5 mm below WALK_HEIGHT, the
                           # arm 1.8 to 2.1 mm), with about 1.4 mm of clear air. The arm's sag grows with reach, to
                           # about 5.7 mm at x 340 (the jaw links' contacts off), so from x 300 on the loaded arm rests
                           # its finger boxes on the floor (up to about 0.1 mm in, the contacts on; the blades stay
                           # 0.2 mm clear); the holding test leaves the jaw links' contacts out. Spec F4 set 3 mm; the
                           # 5 mm is the controller's own call (ruling R19), and raising it tightens that rule and
                           # relaxes nothing protected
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
CAMERA_BRACKET_T = MIN_WALL  # mm: the bracket's plate on the camera's back face (spec C2; the pose search's slab adds
                           # M3_HEAD_H for the screws' heads: ruling R9)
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
                           # direction, within PETG_YIELD_MPA / 2 at its root (spec C2's 5 g, [M6])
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
                           # first two ranks (149 item points out of view, worst depth item share 0.157) and loses on
                           # the last
CAMERA_TILT_DEG = 20.0     # measured: the optical axis leans this far from the gripper's -z toward the gap. Tilts 7 to
                           # 20 pass, either port; under 7 gap points fall out of view, and from 21 up the open
                           # gripper is in the colour frame, its edges included (M8, ruling P18: 0.17% at 21; at 20.5
                           # still clear, at 20.75 30 of its 19203 rays, on the gripper body). Every passing tilt has
                           # RGB item points out of view, fewest at 20 (149; 272 at 19), so M5's first rank takes the
                           # top of the band
CAMERA_POSE = ((-0.5, 78.64, 22.83), (0.0, 0.0, 0.984808, -0.173648))  # measured: mm, the camera frame's origin in
                           # the gripper frame (z rounded down, keeping the top under the flex axis), and its rotation
                           # (w, x, y, z), camera_rotation's. The C3 report at it (the depth imagers at camera -x, the
                           # gripper's +x at this port, then +x):
                           # - the item 112.9 mm from the RGB lens along its axis, past CAMERA_DEPTH_MIN (100); item
                           #   points out of view: 149 RGB, 0 and 0 depth (reported)
                           # - hidden by the fingers, the worst degree: the RGB lens's gap 0.087 (gripper 0 deg) and
                           #   item 0.097 (pick (260, 60), gripper 25 deg), against CAMERA_RGB_HIDE_MAX; the depth
                           #   imagers' gap 0.275 and 0.188, item 0.113 and 0.157. Pooled over every degree: RGB gap
                           #   0.006, item 0.004; depth gap 0.021 and 0.017, item 0.011 and 0.009
                           # - palm_block 0.000; grip_block 0.120 (pick (300, 30) at 18 deg) against
                           #   CAMERA_GRIP_BLOCK_MAX
                           # - the open frame (M8, ruling P18; jaws at 96 deg, the wrist at every roll, each lens's
                           #   whole field on a 0.5 deg grid): RGB 0 (the rule; 0 on a 0.25 deg grid too); depth
                           #   0.031 and 0.031, reported (fingers 0.016 and 0.011, gripper body 0.019 and 0.021, the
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
FINRAY_PLATE_POSES = {     # measured (cad.finray_fit.plate_poses, from the Fin-Ray gripper's 3MF; spec F2 of the
                           # 2026-12-02 Fin-Ray design): its four blade plates, two on each jaw, each ((x, y, z) mm,
                           # (w, x, y, z)) in its jaw's frame, which is the stock jaw mesh's (wrist_roll_follower_so101_v1
                           # for the Fixed Jaw, moving_jaw_so101_v1 for the Moving Jaw; the twin jaws carry the Moving
                           # Jaw's: TWIN_PLATE_POSES), in
                           # order along the bolt holes' axis. Each plate's two bolt holes on two of its jaw's, the
                           # plate centred in its 11 mm slot (0.5 mm clear each side), its tip out of the jaw and its
                           # ridged edge toward the other finger (the designer's photo). To 0.01 mm;
                           # test_plate_poses_match_the_holes re-measures
    "finray_fixed_jaw": (((-21.05, -9.02, 75.34), (0.0, 0.0, 0.0, 1.0)),
                         ((-21.05, 7.98, 75.34), (0.0, 0.0, 0.0, 1.0))),
    "finray_moving_jaw": (((-4.15, -55.99, -8.5), (0.70710678, 0.70710678, 0.0, 0.0)),
                          ((-4.15, -55.99, 8.5), (0.70710678, 0.70710678, 0.0, 0.0))),
}
FINRAY_PART_MASSES_G = {   # measured (cad.finray_fit.part_masses_g, from the Fin-Ray gripper's 3MF; spec F5 of the 2026-12-02
                           # Fin-Ray design): g, to 0.1, each printed part at the designer's profile (PRINT_SETTINGS["finray"],
                           # PRINT_LINE_W), the jaws PETG and the plate TPU. The README's BOM reads these;
                           # test_part_masses re-measures them to 0.05 g
    "finray_fixed_jaw": 55.5,
    "finray_moving_jaw": 14.7,
    "finray_blade": 7.9}
FINRAY_GRIP_DEPTH = 10.7   # measured (cad.twin_jaw.tip_clearance_mm: spec F4 of the Fin-Ray design on the twin jaws,
                           # spec G8 of the twin-jaw design): mm, the tool point (TWIN_TOOL_POS) back from the
                           # fingertips along the approach axis, to 0.1, so that the lower fingertip clears the ground
                           # by ARM_TIP_CLEAR at every pick pose: both jaws' blades and their finger boxes, the gripper
                           # at the poses' 0, where the two finger boxes are the lowest (5.04 mm at this rounding; the
                           # blades 5.33). Newton steps from the Fin-Ray gripper's 5.6: depth += (clearance -
                           # ARM_TIP_CLEAR) / cos(hexapod.arm.IK_LEAN_DEG) until within 0.1 (5.6: 9.83 mm; 10.74:
                           # 4.99). The name is the Fin-Ray gripper's; its meaning is unchanged.
                           # tests/cad/test_twin_jaw.py test_tips_clear_the_ground re-measures

# --- The twin-jaw gripper (the 2026-12-03 twin-jaw design; cad.twin_jaw) ---
# Both jaws turn: jaw A on the gripper STS3215's shaft (the gripper joint, as the Fin-Ray moving jaw today), jaw B on an
# M3 pin in the palm, 2 TWIN_PITCH_R along -x from the shaft, and a 1:1 pair of spur-gear sectors ties them (spec G1).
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
TWIN_MODULE = 2.0          # measured (cad.twin_jaw.gear_choice; spec G2, G6, D2): mm, the smallest module whose teeth,
                           # at the narrowest face that fits, are within PETG_YIELD_MPA at the gripper servo's full
                           # stall (2.94 N m: an off-centre item meets one jaw alone). The stress is Lewis's scaled for
                           # the tooth as cut, thinned by TWIN_GEAR_THIN and profile-shifted
                           # (cad.twin_jaw.tooth_stress_mpa, ruling S17). At face 6, the only face that fits
                           # (max_face_mm 6.2): module 1 (41 teeth) 60.4 MPa, 1.25 (33) 56.8, 1.5 (28) 62.0, 2 (21)
                           # 45.9, 1.1 under the 47; jaw B's half share when both jaws bear is 22.9.
                           # test_gear_choice_is_params re-measures, test_teeth_within_the_in_layer_yield checks
TWIN_TEETH = 21            # measured (cad.twin_jaw.gear_choice): each sector's tooth count on the full circle,
                           # round(2 TWIN_PITCH_R / TWIN_MODULE); both gears take an equal profile shift (-0.141
                           # modules, cad.twin_jaw.profile_shift) for the 2 TWIN_PITCH_R centre distance (R2).
                           # test_gear_choice_is_params re-measures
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
                           # 16.97 mm from the shaft: inside the web (from rf - 2 m, 14.2, to the root, rf 18.2), which
                           # turns over them at every gripper angle. 16.97 + SERVO_CLEAR = 17.47, rounded up to 0.1.
                           # The teeth and the root ring (17.5 to 18.2) keep the full face; jaw B, whose hinge is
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
TWIN_TRAVEL_DEG = (-5.0, 100.0)  # measured (cad.twin_jaw.closing_bound_deg; S24): deg, the gripper angles the jaws
                           # turn through, which the sectors cover (R4) and the servo is cleared over (R14). Closed:
                           # jaw A's blades (at TWIN_PLATE_POSES) reach the mirror plane at -4.820, where jaw B's, their
                           # mirror image, meet them, so the jaws close no further; rounded down to the whole degree.
                           # Open: the official 100. test_travel_starts_where_the_blades_meet re-measures
TWIN_GRIPPER_RANGE_DEG = (-4.8, 96.0)  # measured (cad.twin_jaw.gripper_range_deg; spec G5): deg, the twin gripper's
                           # joint range, (closed, open), inside TWIN_TRAVEL_DEG. Closed: jaw A's blades and jaw B's
                           # touch (their gap is 0.019 mm here, 0 at -4.9), the first clear 0.1 deg, as the Fin-Ray
                           # range's. Open: the palm's top plate stops jaw B's blade carrier at its -x edge (S26): jaw B
                           # touches the palm at 97 deg (96.63), so 96 is the last clear whole degree, short of the 100
                           # travel. test_gripper_range_is_measured re-measures
TWIN_WRIST_CLEAR = 1.0     # mm: over the wrist roll's window (TWIN_WRIST_ROLL_DEG) each jaw link's meshes, the jaw and
                           # its blades, clear the wrist link's (its STS3215 and bracket) by this (rulings S30, S31)
TWIN_WRIST_ROLL_DEG = (-92.0, 97.0)  # measured (cad.twin_jaw.wrist_roll_range_deg; ruling S31): deg, the wrist_roll
                           # joint's range, narrowed from the official (-157.21, 162.79): the widest whole-degree window
                           # about 0 at every degree of which, at every gripper angle of TWIN_GRIPPER_RANGE_DEG (its
                           # ends and every whole degree), each jaw link's meshes clear the wrist link's by
                           # TWIN_WRIST_CLEAR and the palm doesn't touch them. A degree past each end the closed jaw
                           # comes within 1 mm of the wrist bracket (jaw A at 98, jaw B at -93; their gear sectors reach
                           # under it); inside, the least clearance is jaw B's 1.018 mm at -92 (gripper 8), jaw A's
                           # 1.344 at 97 (gripper 0). 189 deg: the twin gripper is the same turned a half turn (its jaws
                           # swap), so every grasp has a roll inside it, the picks' (-87.2; the other level root +92.8)
                           # among them. cad.so101.links() carries it. test_wrist_roll_range_is_measured re-measures;
                           # test_wrist_roll_window_is_a_half_turn and test_wrist_clearance_is_the_measured check
TWIN_HOLD_MARGIN = 2.0     # the hold check's least margin: the squeeze's friction over the item's weight (spec G6)
TWIN_HOLD_LEVER = 90.4     # measured (cad.twin_jaw.hold_lever_mm; R7): mm, the farthest point of jaw A's two blades
                           # (at FINRAY_PLATE_POSES["finray_moving_jaw"], R10) from its hinge axis, 90.33 rounded up to
                           # 0.1 (the longer the lever, the smaller the margin). The hold margin (cad.twin_jaw.
                           # hold_margin) is then 1.0 x 2.94 N m / (0.0904 m x 0.150 kg x 9.81) = 22.1: the sim's
                           # friction and gripper torque cap. test_hold_lever_is_measured re-measures,
                           # test_hold_margin_at_least_two checks
FINRAY_BLADE_MOUNT = {     # measured (cad.finray_fit.blade_mount, from the Fin-Ray moving jaw's mesh; R10): mm, in the
                           # stock moving jaw's mesh frame, which jaw A's is. "slots": the two 11 mm plate slots along
                           # the bolt axis (mesh z); "roof": the slots' inner end in mesh y, where each plate's base
                           # seats; "bores": ((x, y), radius, (z0, z1)) on the plates' two bolt lines, the centre rib's
                           # M3 tapped holes (1.26) then the two ears' clearance holes (1.7), each from face to face.
                           # To 0.01; test_blade_mount_is_measured re-measures
    "slots": ((-14.0, -3.0), (3.0, 14.0)),
    "roof": -22.0,
    "bores": (((-6.0, -25.5), 1.2645, (-3.0, 3.0)), ((6.0, -25.5), 1.2645, (-3.0, 3.0)),
              ((-6.0, -25.5), 1.7, (-21.0, -14.0)), ((6.0, -25.5), 1.7, (-21.0, -14.0)),
              ((-6.0, -25.5), 1.7, (14.0, 21.0)), ((6.0, -25.5), 1.7, (14.0, 21.0))),
}
TWIN_HUB_CUT_Y = -15.0     # mm, in jaw A's mesh frame (my call; spec G4): jaw A keeps the stock moving jaw from this y
                           # up (its horn seat and back pivot, the U's two side plates) and builds its blade carrier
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
TWIN_PLATE_POSES = {       # the blade plates' poses on each twin jaw, ((x, y, z) mm, (w, x, y, z)) in its mesh frame
    "gripper_jaw_a": FINRAY_PLATE_POSES["finray_moving_jaw"],  # jaw A carries the Fin-Ray moving jaw's mount, so its
                           # plates sit where that jaw's do (R10)
    "gripper_jaw_b": (((4.15, -55.99, -8.5), (0.0, 0.0, 0.70710678, -0.70710678)),
                      ((4.15, -55.99, 8.5), (0.0, 0.0, 0.70710678, -0.70710678))),
                           # measured (cad.twin_jaw.mirror_plate_pose of jaw A's; spec G1, G4): jaw B's, jaw A's
                           # mirrored (the mesh x negated), each blade flipped through its own thickness so its frame
                           # stays right-handed (the blade is its own image so, to 4.8e-7 mm: tests/cad/test_twin_jaw.py
                           # checks it). test_twin_plate_poses_are_measured re-measures
}
TWIN_COLLISION = {         # measured (cad.twin_jaw.fit_collision; spec G9): the twin gripper's three links' collision
                           # shapes for the sim, in ARM_COLLISION's form, mm in each link's frame, fitted to the parts
                           # as built (not their STLs). Each box as ARM_COLLISION's: its centre to the nearest 0.1, its
                           # half-sizes up to the 0.1 that still covers. `gripper`: the STS3215's box as it is
                           # (ARM_COLLISION's, the stock fit), then the palm's bounding box, square to the link. Each
                           # jaw's link: the jaw's bounding box, square to the link, then its finger, one box over both
                           # blades turned to lie along their ridged faces as the Fin-Ray's (cad.finray_fit's axes: the
                           # ridge-crest line, 7.5 deg off the blade's length; the thickness; their cross product), so
                           # its inner face, toward the mirror plane, sits on the ridge crests
                           # (test_finger_box_faces_lie_on_the_crests). Jaw B's finger box is jaw A's mirrored
                           # (test_finger_boxes_mirror); their roots differ, as the jaws do (jaw A keeps the stock hub).
                           # ARM_COLLISION takes them up. test_collision_fit_is_params re-measures;
                           # test_collision_primitives_cover_the_meshes (tests/test_arm_kinematics.py): every vertex of
                           # the STLs within 1 mm, the volume at most 2.5 x the meshes' hulls
    "gripper": (
        ("box", (22.8, 19.9, 12.5), (7.7, 0.5, -23.4), (1.0, 0.0, 0.0, 0.0)),      # the gripper STS3215
        ("box", (32.6, 32.0, 19.3), (-2.6, 4.0, -18.3), (1.0, 0.0, 0.0, 0.0)),     # the palm, its camera bosses
    ),
    "moving_jaw_so101_v1": (
        ("box", (17.8, 26.5, 24.0), (-5.0, -3.8, 18.9), (1.0, 0.0, 0.0, 0.0)),     # jaw A: root
        ("box", (34.3, 13.5, 14.4), (-0.5, -54.4, 18.9), (0.531631, 0.531631, -0.4662279, -0.4662279)),  # its finger
    ),
    "jaw_b": (
        ("box", (18.7, 26.5, 22.5), (3.9, -3.8, 20.4), (1.0, 0.0, 0.0, 0.0)),      # jaw B: root
        ("box", (34.3, 13.5, 14.4), (0.5, -54.4, 18.9), (0.4662279, -0.4662279, 0.531631, -0.531631)),  # its finger
    ),
}
TWIN_TOOL_POS = (-0.5, -0.1, -102.68)  # measured (cad.twin_jaw.tool_pos_mm(FINRAY_GRIP_DEPTH); spec G8): the twin
                           # gripper's tool point, mm in the gripper frame, to 0.01, at gripper 0: on the mirror plane
                           # (x = cad.twin_jaw.mirror_x(), 20.2 - TWIN_PITCH_R), midway across the four blades (their
                           # y extent, -13.6 to 13.4) and FINRAY_GRIP_DEPTH (10.7) back from the fingertips
                           # (cad.twin_jaw.tip_z_mm, -113.375) along the approach axis, the gripper's -z: -102.675.
                           # cad.so101.site's `gripperframe` (the official site's orientation).
                           # test_tool_point_is_measured re-measures; test_tool_point_on_the_mirror_plane checks
TWIN_PART_MASSES_G = {     # measured (cad.twin_jaw.part_masses_g; spec G7): g, to 0.1, each printed part at the "link" print class
                           # in PETG (cad.part.printed_density). The blades are FINRAY_PART_MASSES_G's (TPU). Palm 45.7, jaw A
                           # 20.4, jaw B 19.7. test_part_masses_are_params re-measures them to 0.05 g
    "gripper_palm": 45.7,
    "gripper_jaw_a": 20.4,
    "gripper_jaw_b": 19.7}
TWIN_MASS_TARGET_G = (FINRAY_PART_MASSES_G["finray_fixed_jaw"] + FINRAY_PART_MASSES_G["finray_moving_jaw"]
                      + 4 * FINRAY_PART_MASSES_G["finray_blade"] + FINRAY_BOLTS * M3X20_MASS_G)  # g, 114.6 (spec G7): the
                           # printed parts and bolts the twin gripper replaces (the Fin-Ray's two jaws, four blades, eight
                           # screws), what cad.twin_jaw.gripper_mass_g (132.54: palm 45.7, jaws 20.4 and 19.7, four blades
                           # 31.6, eight bolts 12.8, pin stack 2.34) is read against. Over it is not a stop (G7): G13 notes it
TWIN_INERTIALS = {       # measured (cad.twin_jaw.link_inertials; spec G7, G9): the twin gripper's three links' inertials from
                           # their parts, {link: (mass kg, CoM m (3), fullinertia kg m^2 (6: Ixx Iyy Izz Ixy Ixz
                           # Iyz))}, in the link's body frame: SI, the units cad.so101 uses, unlike the rest of this
                           # file. `gripper`: the STS3215 (STS3215_MASS_G spread through its STEP), the palm and the
                           # pin stack (cad.twin_jaw.pin_stack_g, a point mass on the pin at the middle of the stack's
                           # span); `moving_jaw_so101_v1`: jaw A, its two TPU blades and four screws (M3X20_MASS_G each,
                           # point masses at the blades' holes); `jaw_b`: jaw B, its blades and screws.
                           # cad.so101.links() carries them. test_link_inertials_are_params re-measures them
    "gripper": (0.103045353,
            (-0.00115535513, 0.00106788791, -0.0200122672),
            (2.4440045e-05, 3.89973722e-05, 4.60024752e-05, -1.76077269e-06, -1.73031974e-07, -3.65582174e-07)),
    "moving_jaw_so101_v1": (0.0426510995,
            (-0.00232689276, -0.0261732197, 0.0208271848),
            (2.46940177e-05, 9.65392578e-06, 1.94968989e-05, -1.1085817e-06, 2.54529367e-07, -2.40523858e-06)),
    "jaw_b": (0.0419600836,
            (0.00236742387, -0.0262758023, 0.0227710552),
            (2.41142251e-05, 8.86480028e-06, 1.97594603e-05, 1.08570929e-06, -1.0929717e-07, -4.37959098e-06)),
}
CAMERA_INERTIAL = (        # measured (cad.wrist_camera.camera_inertial; spec C6 of the 2026-12-03 wrist-camera design):
                           # (mass kg, CoM m (3), fullinertia kg m^2 (6: Ixx Iyy Izz Ixy Ixz Iyz)) in the `gripper` link's
                           # frame, SI like TWIN_INERTIALS. The wrist camera's parts, each once: the Gemini 336 (VENDOR's
                           # 99 g spread through its STEP's solids, at CAMERA_POSE), its bracket (cad.parts.wrist_cam_bracket
                           # at the palm's printed density), its four screws (M3_SCREW_G_PER_MM per mm: two M3x6 into the
                           # camera, two M3x8 into the bosses; point masses at their mid-lengths) and the two boss nuts
                           # (M3_NUT_MASS_G, at their slots' middles). The palm's bosses are in TWIN_INERTIALS' palm, not
                           # here. cad.so101.links() adds it to `gripper`'s TWIN_INERTIALS (so101._combine).
                           # test_camera_inertial_is_params re-measures it
    0.11182832,
    (6.3031743e-06, 0.077840117, 0.0259570145),
    (2.91342403e-05, 7.94022543e-05, 7.83223331e-05, 1.58431357e-06, 1.07204489e-06, -7.4232129e-06))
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
                           # arm base replaces it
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
    **TWIN_COLLISION,
}
ARM_COLLISION["gripper"] = (*TWIN_COLLISION["gripper"], *CAMERA_COLLISION)   # the camera's two boxes last (spec C7): code
                           # that wants the twin gripper's own boxes takes TWIN_COLLISION's, not a position here
ARM_LIFT_SERVO_AT = ARM_COLLISION["shoulder"][0][2]  # mm, the shoulder link's frame: the shoulder-lift servo's box
                           # centre, where the STS3250's extra mass sits (cad.so101.links, spec S1)
# The stowed arm's rest (spec "The rest" of docs/superpowers/specs/2026-12-04-arm-stow-fold-design.md; rulings SR1, SR2)
ARM_REST_LINK = "upper_arm"  # the link the rest pad is bonded to (ruling SR1): the folding forearm lands on the upper
                           # arm, its parent, so the seat doesn't move with the lift
ARM_REST_PAD_T = 4.0       # mm: the rest pad's TPU over its cheek's flat face (ruling SR2): over MIN_WALL, so it gives a
                           # little under the walking bounces; it prints in the "foot" class, the TPU foot caps'
ARM_REST_PAD_BOND = "flexible polyurethane adhesive (shoe-repair type)"   # (my call; F13) bonds the pad to the printed
                           # upper arm: TPU is itself a polyurethane, so it takes the TPU and the printed PLA/PETG alike,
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
                           # the "foot" class's printed TPU density (cad.part.effective_density), (mass kg, CoM m (3),
                           # fullinertia kg m^2 (6: Ixx Iyy Izz Ixy Ixz Iyz)) in ARM_REST_LINK's frame, SI.
                           # cad.so101.links() adds it to that link's (so101._combine)
    0.002125019,
    (-0.0152498243, -0.0138937931, 0.0220835782),
    (1.39187697e-06, 1.46306689e-06, 7.76450982e-08, -7.44482413e-13, 2.92026021e-12, -3.36199674e-09))
ARM_REST_COLLISION = (("box", (10.3, 4.6, 2.4), (-15.2, -13.6, -6.6), (0.7071068, 0.7071068, 0.0, 0.0)),
                      ("box", (10.3, 5.7, 2.5), (-15.2, -13.5, 44.2), (0.7071068, 0.7071068, 0.0, 0.0)))
                           # measured (cad.arm_rest.fit_collision_box; test_rest_box_is_params): the pad's two collision
                           # boxes, ARM_COLLISION's form, mm in ARM_REST_LINK's frame, the low cheek's first: each fitted
                           # over its pad's tessellation in the pads' axes (along, across, normal), its centre to the
                           # nearest 0.1 and its half sizes up to the 0.1 that still covers
ARM_COLLISION[ARM_REST_LINK] = (*ARM_COLLISION[ARM_REST_LINK], *ARM_REST_COLLISION)   # the pad's two boxes last (ruling
                           # S2-2, as the camera's, P24): code that wants the upper arm's own boxes takes the first two

# Spacer walls: two bolt columns joined by a web, standing between the plates; each column takes an
# M3 bolt from above and one from below (heads counterbored flush into the top and bottom plates),
# each into a side-loaded nut slot with the yaw stack's 2.1 mm faces (R21, R24), its channel running
# out of the column's end
BODY_SPACER_BOSS = (12.0, 10.0)  # bolt column, along x (the wall) by y: its nut slots' channels run out of its end
                                 # face along x, so behind the bolt it keeps the walled hex's corner, (M3_NUT_AF +
                                 # 2 M3_NUT_WALL) / sqrt(3) = 5.66, and across it M3_NUT_AF + 2 M3_NUT_WALL = 9.8
ARM_PAD_RIB_Y = ARM_PAD_HALF + ARM_PAD_RIB_GAP + BODY_SPACER_BOSS[1] / 2
                           # = 31.5: the arm pad's spacer walls' centre lines (y +-), ARM_PAD_RIB_GAP clear of the
                           # thickened square
BODY_FRONT_TAB_Y = ARM_PAD_RIB_Y + BODY_SPACER_BOSS[1] / 2 + MIN_WALL
                           # = 39.5: half-width of the plates' tab ahead of the front hips that carries the arm pad:
                           # its spacer walls' columns plus MIN_WALL
BODY_SPACER_T = 4.0        # web joining the columns (MIN_WALL + 1), flush with their +y faces
BODY_SPACER_PITCH = 24.0   # column centres
BODY_TOP_SPACER_T = M3_HEAD_H + MIN_WALL  # = 6: top plate thickness over each spacer wall, so its M3 heads sit
                           # counterbored flush with MIN_WALL under them (nothing stands on the top face, the arm
                           # pad's ARM_KEEPOUT included); the plate is thickened down to it there and the walls stop
                           # under it
BODY_SPACERS = ((ARM_PAD_X, ARM_PAD_RIB_Y), (ARM_PAD_X, -ARM_PAD_RIB_Y),
                (38.0, 62.0), (-38.0, 62.0), (38.0, -62.0), (-38.0, -62.0))
                           # (x, y) of each spacer wall's centre, its columns along x: the arm pad's ribs, then a
                           # wall each side of each middle hip, inboard of its servo pad and of the corner hips'
                           # pads and body leads, outboard of the battery bay
# Battery bay (Task 12 fits the rail and latch): the pack slides out along -x between the rear legs
BATT_CLEAR = 1.0           # each side of the pack
BATT_BAY_FRONT_X = -17.0   # the bay's front end: the middle hips' coxa servos and their pads stand at |y| >= 51.95
                           # within x +-15.5, inside the pack's half-width
# Coxa lead's yaw crossing (R25; the lead runs up the bracket spine's inner face to z 30.75, Task 10).
# Body side, leg frame: from the coxa STS3215's plug 0 the lead turns in the plug window, runs out
# along the servo's -y flank on the bottom plate, is tied there through the plate past the servo's
# near end, and rises into a slack loop that reaches the spine over the coxa range
COXA_LEAD_Y = -15.5        # the lead's line along the coxa servo's -y flank (the spine's tie side, COXA_TIE_Y): its
                           # tie slots 6.5 either side keep MIN_WALL off the coxa axle's nut slot channel
COXA_LEAD_TIE_X = 13.0     # centre x of the body-side tie pair (FEMUR_TIE_SLOT size) through the bottom plate, past
                           # the servo's near end (10.2 + SERVO_CLEAR) and MIN_WALL inside the bed-trimmed front edge
                           # at LF, where the leg's -y side faces it
TIE_STRAP_RECESS = 1.5     # strap channel in a plate's underside between a tie pair's slots: a zip tie's strap
                           # (about 1.1 thick, estimate) lies flush, clear of the bracket's idler arm 1.15 below
COXA_LOOP_R = (18.0, COXA_SPINE_X - PITCH_AXIAL_GAP)  # the slack loop's annular sector about the yaw axis, between
                           # the plates: outside the coxa servo's SERVO_CLEAR envelope, inside the spine's sweep
COXA_LOOP_DEG = (-75.0, 35.0)  # its span from the leg's direction: from past the tie to past the spine's lead at
                               # +45 deg yaw (27.4 deg, plus its width); sized at the brief's +-45, so R36's +-42 coxa
                               # range stays inside it
BODY_LEAD_EXIT_X = -42.0   # the body bus lead (plug 1) runs inward in a groove under the coxa servo to here (leg
                           # frame, past the far end and its pads), where it rises into the body (Task 12 routes it)

# --- Battery, electronics and lidar (Task 12) ---
# Body frame. Bought parts are placed by COMPONENT_POS (VENDOR part frame: origin at the bottom-face
# centre, +z up, turned by yaw about z). The pack rides on a printed rail on the bay floor and slides
# out along -x; the rail moves with it (rebalancing) on slots in the floor. A printed deck on posts over
# the top plate carries the Jetson, the bucks, the servo adapter (its reserved twin stacked over it) and,
# under it, the ESP32; a printed mast on the deck carries the lidar and, at the deck's rear edge, the kill
# switch.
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
# Deck: a PETG plate on posts over the top plate, bridging the battery bay
DECK_T = MIN_WALL          # = 3
DECK_Z = BODY_FLOOR_TOP_Z + BATT_RAIL_H + BATT_H + BATT_CLEAR + M3_HEAD_H  # = 66.15: deck underside: the
                           # pack's top plus BATT_CLEAR, plus room for the mast's M3 heads under the deck over the bay
DECK_FRONT_X = ARM_PAD_X - ARM_KEEPOUT[0] / 2 - 1.0   # = 49: 1 mm behind the arm pad's keep-out
DECK_HALF_W = 90.0         # the deck's front part (from the Jetson's rear web forward): y extent, the plates' edge
                           # between the hips (the plate outline trims it)
DECK_REAR_Y = (-78.0, 24.0)  # its rear part over the bay: y extent, the Jetson's buck (to -74) and the mast's foot
                             # (to 22) with their edges, so it stays lean
DECK_WEB = 6.0             # deck rim and webs round its lightening windows (2 MIN_WALL)
DECK_POSTS = ((42.0, 80.0), (42.0, -80.0), (-42.0, 80.0), (-42.0, -80.0))  # post centres (x, y): on the top
                           # plate's side strips outside the spacer walls, clear of every horn arm's sweep by more
                           # than the nut boss, over free space between the plates
DECK_POST_D = float(math.ceil(M3_CLEAR + 2 * MIN_WALL))
                           # = 10: post diameter: M3_CLEAR + 2 MIN_WALL, rounded up; a counterbore at its top takes the
                           # M3 head flush with the deck's top face
DECK_NUT_BOSS = 12.0       # square boss under the top plate at each post: a NutSlot (grown hex 9.8 / 11.3), its
                           # channel out of the boss's outer face
DECK_NUT_BOSS_T = M3_NUT_DEPTH + 2 * M3_NUT_WALL - PITCH_PLATE_T   # = 2.8: the boss below the 4 mm top plate
DECK_TIE_SLOT = (4.0, 2.0)  # zip-tie slot through the deck either side of a tied component (along, across its edge)
DECK_TIE_GAP = 1.0         # tie slot to the component's edge
JETSON_HOLE_PITCH = (86.0, 58.0)  # ESTIMATE (the Jetson Nano dev kit carrier's pattern): the Orin Nano dev kit's
                                  # holes await its STEP; M3_CLEAR through the deck, the kit's own screws
# Body bus leads (R25, R28): from each hip's groove exit (BODY_LEAD_EXIT_X) on edge along the floor to a riser,
# up through the top plate (a window, or an opening the plug passes) to BODY_LEAD_RUN_Z, then under the deck to
# BODY_LEAD_GATHER_Y, along it to the deck's front edge, and up as one bundle through a notch there
# (DECK_LEAD_NOTCH, open to the edge: laid in) to the servo adapter's ports on the deck
BODY_LEAD_RISE_X = 40.0    # the corner legs' risers, x +-: outside the spacer walls' +-y faces, between their columns
BODY_LEAD_RISE_Y = 70.0    # their y +-: on the top plate's side strip, past the walls' top-plate thickening (67)
BODY_LEAD_MID_Y = 42.0     # the middle legs' risers, y +-: up through the top plate's window by the body centre
BODY_LEAD_IN_X = -10.0     # where the rear legs' leads turn inward under the deck, ahead of the bay
BODY_LEAD_RUN_Z = DECK_Z - VENDOR["esp32"].size[2] - BUS_LEAD[1] / 2 - 1.0   # = 51.4: 1 mm under the ESP32
                           # hanging under the deck, 7.5 over the horn arms
BODY_LEAD_GATHER_Y = -69.0  # where the leads gather under the deck (y), between the adapter's strap slot and the
                            # deck post at (42, -80)
DECK_LEAD_NOTCH = (43.5, -74.0, -64.0)  # the bundle's notch in the deck's front edge: x0 (open to DECK_FRONT_X), y0,
                                        # y1; beside the adapter's port end, MIN_WALL off its strap slot and the post
# Servo adapter's ports (ESTIMATE: Waveshare's pages refuse automated reads; no datasheet value): two 3-pin bus
# ports on the board's top face near its +x end, plugs pushed in from above, their long side (BUS_PLUG[1]) along x
ADAPTER_PORTS = ((26.0, -6.0), (26.0, 6.0))  # port centres (x, y) in the adapter's part frame (65 x 35 board)
PLUG_FINGER = (4.0, 15.0)  # room to push a plug home: margin round its footprint, height above its top
ADAPTER_STACK_GAP = 5.0    # the reserved twin over the adapter (standoffs, the arm's task): gap between them
# Lidar and its mast
D500_SCAN_H = 24.0         # ESTIMATE, UNVERIFIED: the D500's scan plane above its base. Waveshare's D500 wiki gives
                           # it only in a drawing (its text: 38.59 x 38.59 x 33.5 mm for the STL-19P head); taken low
                           # in the housing so the real plane sits at or above the modelled one. Check with the STEP
LIDAR_SCAN_Z = 138.8       # measured: the scan plane, cad.body.leg_max_z() (128.79) + LIDAR_CLEARANCE, rounded up
                           # to 0.1; test_lidar_unobstructed and test_lidar_mast_height pin it to the legs, and the row
                           # "lidar scan plane clear" prints the value to set when it no longer clears them
LIDAR_XY = (-80.0, 0.0)    # the lidar's centre: on the deck right behind the Jetson (its airflow box), over the pack
MAST_COLUMN = 20.0         # the mast's square tube, outside; MIN_WALL walls (the lidar's lead runs inside)
MAST_SEAT = 40.0           # square seat under the lidar; the tube flares to it at PRINT_OVERHANG_DEG
MAST_SEAT_T = 4.0          # seat thickness
MAST_FOOT = (BODY_REAR_X, -58.0, 22.0)  # the mast's foot on the deck: x0, x1, half-width y; it also carries the
                                        # kill switch's cradle at the deck's rear edge
MAST_FOOT_T = MIN_WALL     # the foot plate on the deck
MAST_BOSS_T = M3_NUT_DEPTH + M3_NUT_WALL + 0.2   # = 5.0: a boss round each foot bolt, a hex nut pocket from its
                           # top; the M3 heads sit under the deck
MAST_FOOT_BOLTS = ((-94.0, 16.0), (-94.0, -16.0), (-66.0, 16.0), (-66.0, -16.0))  # (x, y): either side of
                           # the tube, ahead of the kill switch's cradle
MAST_CABLE_WINDOW = (10.0, 12.0)  # the lidar lead's way out of the tube at its foot (width, height), toward the Jetson
D500_HOLE_PITCH = (34.0, 34.0)  # ESTIMATE: the D500's base screw holes (its own screws), pending the STEP
KILL_CRADLE_H = 15.0       # the kill switch's cradle walls (MIN_WALL) above the mast's foot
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
    "fuse": (37.0, XT60_Y, BODY_FLOOR_TOP_Z, 0.0),          # on the floor, 2 mm ahead of the body's socket (pack
                                                            # forward): the unfused battery lead stays short (R39)
    "bno085": (3.0, 13.0, BODY_FLOOR_TOP_Z, 0.0),           # on the bottom plate 13.3 off the centre, its floor zone
                                                            # left of the y = 0 web (the XT60's reach is right of it)
    "jetson": (-1.0, 0.0, _DECK_TOP, 0.0),                  # front of the deck, 1 mm behind the arm pad's keep-out
    "esp32": (14.0, 0.0, DECK_Z - VENDOR["esp32"].size[2], 0.0),   # hanging under the deck, under the Jetson
    "servo_adapter": (10.0, -59.0, _DECK_TOP, 0.0),         # beside the Jetson, 2 mm off; its ports open upward
    "buck_servo": (6.0, 64.0, _DECK_TOP, 0.0),              # beside the Jetson, 2 mm off its side (its airflow); R38
                                                            # (Task 14, the CoM): 7 mm forward of the Jetson's line, its
                                                            # front 0.6 mm short of the (42, 80) deck post's counterbore
    "buck_jetson": (-72.0, -49.0, _DECK_TOP, 90.0),         # 6 mm behind its rear face (room for the straps)
    "kill_switch": (BODY_REAR_X + VENDOR["kill_switch"].size[0] / 2, 0.0, _DECK_TOP + MAST_FOOT_T, 0.0),  # its -x
                                                            # face (the operating face) on the body's rear face
    "d500": (LIDAR_XY[0], LIDAR_XY[1], max(LIDAR_SCAN_Z - D500_SCAN_H, _DECK_TOP), 0.0),  # on the mast, or on the
                                                            # deck if that already clears the legs (no mast)
}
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
PRINT_LAYER_H = 0.2           # the first layer the print-pose checks slice at the bed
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
