"""Hexapod CAD parameters (mm, degrees, grams unless noted). Standard library only."""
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
BODY_WIDTH = 180.0         # body envelope across the sides
BODY_LENGTH = 180.0        # body envelope front to back
CORNER_SPLAY = 60.0        # corner leg yaw, deg from sideways

# --- Joint ranges (brief section 5), brief convention ---
COXA_RANGE_DEG = (-45.0, 45.0)    # coxa swing about vertical
FEMUR_RANGE_DEG = (-60.0, 90.0)   # femur angle from level
KNEE_RANGE_DEG = (20.0, 160.0)    # knee included angle

# --- Loads and stiffness (brief section 4): worst of walking and low stance ---
FEMUR_LOAD_NM = 1.65       # femur joint torque
TIBIA_LOAD_NM = 0.3        # knee joint torque
SHOCK_FACTOR = 2.0         # dynamic load multiplier
DEFLECTION_MAX = 1.0       # allowed link tip deflection, mm
PETG_E = 1800.0            # PETG Young's modulus, MPa

# --- 623 bearing ---
BRG_ID, BRG_OD, BRG_W = 3.0, 10.0, 4.0   # bore, outer diameter, width

# --- Fasteners and fits (brief section 7) ---
M3_CLEAR = 3.4             # M3 clearance hole diameter
M3_NUT_AF = 5.8            # nut pocket across flats
M3_NUT_DEPTH = 2.8         # nut pocket depth
M3_NUT_WALL = 2.0          # wall left behind a nut pocket
M3_NUT_H = 2.4             # nut height
M3_HEAD_D = 5.5            # screw head diameter
M3_HEAD_H = 3.0            # screw head height
M3_PROTRUDE = 0.5          # thread past the nut
M3_LENGTHS = (6, 8, 10, 12, 16, 20, 25, 30, 35, 40)  # stocked screw lengths
FIT_PRESS = 0.2            # press-fit diametral allowance
FIT_SLIP = 0.3             # slip-fit diametral allowance
MIN_WALL = 3.0             # minimum printed wall thickness

# --- Printer, materials, print settings ---
BED = (256.0, 256.0, 256.0)   # build volume x, y, z
BED_MARGIN = 3.0              # keep-out from the bed edge
PETG_DENSITY = 1.27           # g/cm^3
TPU_DENSITY = 1.21            # g/cm^3
PRINT_LINE_W = 0.42           # extrusion line width
PRINT_SETTINGS = {"link": (5, 0.40), "frame": (3, 0.20), "foot": (3, 0.15)}  # (walls, infill)

# --- Servo masses, g ---
STS3215_MASS_G = 55.0      # datasheet
STS3250_MASS_G = 74.5      # retailer listing

# --- Arm mount (brief section 6) ---
ARM_MOUNT_PITCH = 40.0     # square bolt pattern side
ARM_MOUNT_HOLES = 4        # bolt count
ARM_MASS = 1000.0          # arm mass, g
ARM_COM_OFFSET = (100.0, 0.0, 80.0)  # arm centre of mass from the mount pad centre

# --- Battery (brief section 6) ---
BATT_W, BATT_L, BATT_H = 110.0, 70.0, 56.0   # battery pack envelope
BATT_MASS_G = 690.0
BATT_RAIL_TRAVEL = 60.0    # battery slide travel for balancing

# --- Other design calls ---
MASS_WIRING_ALLOWANCE_G = 150.0   # wiring, fasteners, bearings (estimate)
LIDAR_CLEARANCE = 10.0            # clearance around the lidar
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
}
