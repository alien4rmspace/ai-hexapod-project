"""Every robot number lives here.

Units are SI (m, kg, rad, N*m, s). Body frame: x forward, y left, z up.
Robot geometry (body, leg lengths, joint ranges, servo masses, walking stance) lives in
cad/params.py (mm, deg, g) and is converted to SI here. Sim-only numbers (servo torque and
speed, timestep, damping) stay in this file.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from cad import params as P
from cad import so101

from .cad_props import CadMassProperties, load_mass_properties
from .cad_visuals import CadVisuals, load_visuals

LEG_NAMES = ("LF", "LM", "LR", "RF", "RM", "RR")
JOINT_NAMES = ("coxa", "femur", "tibia")
ARM_ITEM_SHAPES = ("box", "can", "bottle")   # RobotConfig.arm_item_shape's: the pick's box, the carry's lying can and
                                             # bottle (spec 2026-12-11-arm-carry-pose-design.md, "The items")


@dataclass(frozen=True)
class ServoSpec:
    name: str
    stall_torque: float  # N*m at 12 V
    no_load_speed: float  # rad/s at 12 V
    sustained_fraction: float  # fraction of stall the servo can hold continuously
    mass: float  # kg


# Speeds and masses are datasheet estimates; correct them if you measure better values.
# STS3215 12 V: 30 kg*cm stall, ~0.222 s/60 deg, ~55 g.
STS3215 = ServoSpec("STS3215", 2.94, 4.72, 0.33, P.STS3215_MASS_G / 1000)
# STS3250 12 V (ST-3250-C002): 50 kg*cm stall, ~0.133 s/60 deg, ~74.5 g; rated load 16 kg*cm, so it holds 32 % of
# stall continuously (1.57 N*m). 40 % (1.96 N*m) until 2026-12-12, set before the rated load was looked up.
STS3250 = ServoSpec("STS3250", 4.90, 7.87, 0.32, P.STS3250_MASS_G / 1000)
SERVO_SPECS = {"sts3215": STS3215, "sts3250": STS3250}  # by cad.params.VENDOR key


def arm_servos() -> tuple[ServoSpec, ...]:
    """The arm's servo per joint, in so101.joint_names() order (spec S1): the shoulder lift is P.ARM_LIFT_SERVO, the
    other five the official model's STS3215."""
    return tuple(SERVO_SPECS[P.ARM_LIFT_SERVO] if joint == "shoulder_lift" else STS3215 for joint in so101.joint_names())


def arm_servo(joint: str) -> ServoSpec:
    """The servo of one arm joint, by its official name (shoulder_lift, not arm_shoulder_lift)."""
    names = so101.joint_names()
    if joint not in names:
        raise ValueError(f"no arm joint {joint!r}; the arm's joints are {names}")
    return arm_servos()[names.index(joint)]


@dataclass(frozen=True)
class RobotConfig:
    # Body and stance
    body_width: float = P.BODY_WIDTH / 1000  # hip to hip, sideways
    body_length: float = P.BODY_LENGTH / 1000  # front to rear hips
    body_thickness: float = 0.040
    corner_angle_deg: float = P.CORNER_SPLAY  # corner legs, measured from sideways
    # The body core's CoM offset: estimate mode only (mass_props None); the CAD's mass file sets the CoM otherwise.
    com_forward: float = 0.0
    com_sideways: float = 0.0  # positive to the right

    # Legs
    coxa_length: float = P.COXA_LEN / 1000
    femur_length: float = P.FEMUR_LEN / 1000
    tibia_length: float = (P.TIBIA_LEN - P.FOOT_R) / 1000  # femur-tibia joint to foot centre
    foot_radius: float = P.FOOT_R / 1000

    # Estimate mode only (mass_props None, as with RobotConfig(mass_props=None) or no
    # cad/out/mass_properties.json): the robot's total mass, 4.2 kg, and the link masses are the
    # original estimate. With the CAD's mass file (the default) its masses, CoMs and inertias are
    # used instead (about 4.18 kg without the arm) and these are ignored.
    total_mass: float = 4.2
    coxa_link_mass: float = 0.030
    femur_link_mass: float = 0.050
    tibia_link_mass: float = 0.040

    # CAD-derived inertials; loaded from cad/out/mass_properties.json when it exists, else None
    # and the estimated masses above are used.
    mass_props: CadMassProperties | None = field(default_factory=load_mass_properties,
                                                 compare=False, repr=False)
    # The CAD's parts for the sim to draw (looks only), from cad/out/sim_visuals when it's there; None, or out of date
    # with params.py, draws the sim's own shapes.
    cad_visuals: CadVisuals | None = field(default_factory=load_visuals, compare=False, repr=False)

    # Extra payload carried on top of total_mass, shown as a block on the body.
    payload_mass: float = 0.0  # kg
    # Block centre relative to the body centre: (forward, sideways + right, up) in metres.
    # None = centred, resting on top of the body: on the CAD torso box's top (mass_props), or on
    # the estimate's body_thickness slab.
    payload_pos: tuple[float, float, float] | None = None
    payload_size: tuple[float, float, float] = (0.08, 0.08, 0.06)  # full length, width, height in m

    # The SO-101 arm (spec D7, D8): on its base on the arm pad, stowed; False gives the bare robot. Its mass is the
    # CAD's arm base (ARM_BASE_EST_G in estimate mode) plus so101.links' links: the official model's, the shoulder's
    # built from its parts (P.SHOULDER_INERTIAL), the twin-jaw parts, the camera and its hardware on the gripper link,
    # and the rest pad on the upper arm.
    arm: bool = True
    # An item for the arm to pick: a free body resting on the ground with its centre at this (x, y) in metres, world
    # frame (the torso spawns over the origin facing +x). None leaves it out. Not in the robot's mass.
    arm_item: tuple[float, float] | None = None
    arm_item_mass: float = P.ARM_ITEM_MASS_G / 1000  # kg
    # Its shape, one of ARM_ITEM_SHAPES: "box" the pick's (ARM_ITEM_SIZE); "can" and "bottle" the carry's
    # (ARM_CARRY_CAN, ARM_CARRY_BOTTLE: diameter, length), cylinders lying on their side, their axis along the world's x
    arm_item_shape: str = "box"

    # Servos
    coxa_servo: ServoSpec = STS3215
    femur_servo: ServoSpec = STS3250
    tibia_servo: ServoSpec = STS3215
    servo_stall_error_deg: float = 5.0  # position error at which a servo reaches stall
    # Reflected rotor inertia (MuJoCo armature), kg*m^2: the STS3215's as Rhoban's BAM fitted it on a pendulum bench
    # (the 12 V version, ours; its Coulomb-viscous model m1: 0.02798; github.com/Rhoban/bam,
    # bam/params/feetech_sts3215_12V/m1.json). BAM's fits that add load-dependent friction give 0.023-0.025, but this
    # sim models no such friction, so m1's is the matching value. The SO-101 MJCF's 0.028 (cad/vendor/so101, its
    # sts3215 default class) is the same. 0.0261 until 2026-12-12: BAM's fit of the 7.4 V version (its m1, 0.02608),
    # not our servo. The STS3250 (a coreless motor, the same 1:345 gearing) is taken to match until it's measured.
    servo_armature: float = 0.0280
    # Servo derivative (D) term as a damping ratio, on top of the motor's own back-EMF damping.
    # 0.6 makes the total roughly critically damped. Unknown for the real STS servos until
    # measured: tune it so a commanded step in sim matches a step recorded on the hardware.
    servo_damping_ratio: float = 0.6

    # Joint ranges (deg). Femur +up, tibia +foot outward, coxa +CCW seen from above.
    coxa_range_deg: tuple[float, float] = P.COXA_RANGE_DEG
    femur_range_deg: tuple[float, float] = P.FEMUR_RANGE_DEG
    tibia_range_deg: tuple[float, float] = (P.KNEE_RANGE_DEG[0] - 90, P.KNEE_RANGE_DEG[1] - 90)

    # Simulation
    timestep: float = 0.002
    control_dt: float = 0.02

    def __post_init__(self) -> None:
        if self.payload_mass < 0:
            raise ValueError(f"payload can't be negative (got {self.payload_mass} kg)")
        if self.arm_item is not None and not self.arm:
            raise ValueError("an arm_item needs the arm (arm=True)")
        if self.arm_item_mass <= 0:
            raise ValueError(f"the item's mass must be positive (got {self.arm_item_mass} kg)")
        if self.arm_item_shape not in ARM_ITEM_SHAPES:
            raise ValueError(f"the item's shape must be one of {ARM_ITEM_SHAPES} (got {self.arm_item_shape!r})")

    def mass_with_payload(self) -> float:
        """The robot's mass: the bare robot (the CAD's total_mass, or total_mass in estimate mode), the arm and the
        payload. The arm_item isn't counted: it's a separate body on the ground until grasped."""
        base = self.mass_props.total_mass if self.mass_props is not None else self.total_mass
        return base + self.arm_mass() + self.payload_mass

    def arm_mass(self) -> float:
        """The arm's mass, kg (0 without it): its base on the pad (the CAD's arm_base, or ARM_BASE_EST_G without one)
        and the SO-101's links (so101.links' inertials: the official ones, the shoulder's built from its parts
        (P.SHOULDER_INERTIAL), the twin-jaw parts, the camera and its hardware on the gripper link and the rest pad on
        the upper arm; the stock base left out: ours replaces it)."""
        if not self.arm:
            return 0.0
        cad_base = self.mass_props.arm_base if self.mass_props is not None else None
        base = cad_base.mass if cad_base is not None else P.ARM_BASE_EST_G / 1000
        return base + sum(link.inertial.mass for link in so101.links() if link.parent is not None)

    def payload_centre(self) -> tuple[float, float, float]:
        """Payload block centre as (forward, sideways + right, up) from the body centre."""
        if self.payload_pos is not None:
            return tuple(self.payload_pos)
        if self.mass_props is not None:  # the torso box the CAD model draws: rest on its top
            top = self.mass_props.torso_box_center[2] + self.mass_props.torso_box_half[2]
            return (0.0, 0.0, top + self.payload_size[2] / 2)
        return (0.0, 0.0, self.body_thickness / 2 + self.payload_size[2] / 2)

    def servos(self) -> tuple[ServoSpec, ServoSpec, ServoSpec]:
        return (self.coxa_servo, self.femur_servo, self.tibia_servo)

    def joint_ranges_deg(self) -> tuple[tuple[float, float], ...]:
        return (self.coxa_range_deg, self.femur_range_deg, self.tibia_range_deg)

    def leg_mass_each(self) -> float:
        servos = sum(s.mass for s in self.servos())
        links = self.coxa_link_mass + self.femur_link_mass + self.tibia_link_mass
        return servos + links

    def body_core_mass(self) -> float:
        core = self.total_mass - 6 * self.leg_mass_each()
        if core <= 0:
            raise ValueError(
                f"total_mass {self.total_mass} kg is less than the legs alone "
                f"({6 * self.leg_mass_each():.3f} kg)"
            )
        return core


@dataclass
class GaitParams:
    swing_time: float = 0.5  # s each leg's swing takes, in every gait: a gait's cycle is swing_time / (1 - duty)
    step_height: float = 0.03  # foot lift, m
    max_stride: float = 0.08  # longest foot travel per stance, m
    body_height: float = P.WALK_HEIGHT / 1000  # hip-joint height above ground, m
    stance_reach: float = (P.COXA_LEN + P.WALK_REACH) / 1000  # horizontal coxa-joint to foot distance at neutral, m
    min_body_height: float = P.LOW_HEIGHT / 1000
    max_body_height: float = P.TALL_HEIGHT / 1000


@dataclass(frozen=True)
class LegMount:
    name: str
    hip_xy: tuple[float, float]  # body frame
    yaw: float  # rad from +x (forward), CCW positive; the leg's outward direction


def leg_mounts(cfg: RobotConfig) -> tuple[LegMount, ...]:
    half_l = cfg.body_length / 2
    half_w = cfg.body_width / 2
    corner = math.radians(cfg.corner_angle_deg)
    side = math.pi / 2
    layout = {
        "LF": ((half_l, half_w), side - corner),
        "LM": ((0.0, half_w), side),
        "LR": ((-half_l, half_w), side + corner),
        "RF": ((half_l, -half_w), -(side - corner)),
        "RM": ((0.0, -half_w), -side),
        "RR": ((-half_l, -half_w), -(side + corner)),
    }
    return tuple(LegMount(name, *layout[name]) for name in LEG_NAMES)
