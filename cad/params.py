"""Hexapod CAD parameters (mm, degrees, grams unless noted). Standard library only."""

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
