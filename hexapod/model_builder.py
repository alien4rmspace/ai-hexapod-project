"""Generate the hexapod MJCF model from RobotConfig.

Servo model: each joint has a MuJoCo position actuator (P plus D term, set by
servo_damping_ratio) whose force is capped at the servo's stall torque, plus
joint damping equal to stall / no-load speed (the motor's back-EMF). Together
they give the DC-motor torque-speed line: full stall torque at rest, zero
torque at the datasheet no-load speed.
"""

from __future__ import annotations

import math
import warnings
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from .config import JOINT_NAMES, GaitParams, RobotConfig, leg_mounts
from .kinematics import leg_ik

TERRAINS = ("flat", "bumpy")
SPAWN_CLEARANCE = 0.005  # torso spawns this far above its standing height

_ROBOT_COLLISION = {"contype": "1", "conaffinity": "2"}
_FLOOR_COLLISION = {"contype": "2", "conaffinity": "1"}
_NO_COLLISION = {"contype": "0", "conaffinity": "0"}

_BODY_RGBA = "0.25 0.27 0.30 1"
_SERVO_RGBA = "0.08 0.08 0.08 1"
_LEFT_RGBA = "0.95 0.55 0.15 1"
_RIGHT_RGBA = "0.20 0.55 0.90 1"
_FOOT_RGBA = "0.15 0.15 0.15 1"
_PAYLOAD_RGBA = "0.85 0.75 0.25 1"


def _fmt(*values: float) -> str:
    return " ".join(f"{float(v):.10g}" for v in values)


def stand_pose(cfg: RobotConfig, gait_params: GaitParams) -> np.ndarray:
    """18 joint angles with every foot at its neutral spot on the ground."""
    foot = np.array([gait_params.stance_reach, 0.0, -gait_params.body_height + cfg.foot_radius])
    angles, ok = leg_ik(foot, cfg)
    if not ok:
        raise ValueError("neutral stance is out of the leg's reach; check stance_reach/body_height")
    return np.tile(angles, 6)


def _terrain_elevation(seed: int, n: int, half_size: float) -> np.ndarray:
    """Smooth random bumps normalised to [0, 1], flat near the spawn point and at the edges."""
    rng = np.random.default_rng(seed)
    coords = np.linspace(-half_size, half_size, n)
    xx, yy = np.meshgrid(coords, coords)
    height = np.zeros_like(xx)
    for _ in range(int(60 * (half_size / 1.5) ** 2)):
        cx, cy = rng.uniform(-half_size, half_size, size=2)
        sigma = rng.uniform(0.05, 0.20)
        amp = rng.uniform(0.3, 1.0)
        height += amp * np.exp(-((xx - cx) ** 2 + (yy - cy) ** 2) / (2 * sigma**2))
    centre = np.clip((np.hypot(xx, yy) - 0.35) / 0.25, 0.0, 1.0)
    edge = np.clip((half_size - np.maximum(np.abs(xx), np.abs(yy))) / 0.3, 0.0, 1.0)
    height *= centre * edge
    return height / height.max()


def _add_assets(root: ET.Element, terrain: str, seed: int) -> None:
    asset = ET.SubElement(root, "asset")
    ET.SubElement(asset, "texture", name="skybox", type="skybox", builtin="gradient",
                  rgb1="0.35 0.55 0.75", rgb2="0 0 0", width="512", height="3072")
    ET.SubElement(asset, "texture", name="grid", type="2d", builtin="checker",
                  rgb1="0.22 0.30 0.38", rgb2="0.15 0.22 0.30", width="512", height="512",
                  mark="edge", markrgb="0.7 0.7 0.7")
    ET.SubElement(asset, "material", name="grid", texture="grid", texrepeat="4 4",
                  texuniform="true", reflectance="0.1")
    if terrain == "bumpy":
        n, half = 121, 3.0  # 6 m x 6 m patch, 5 cm grid
        elevation = _terrain_elevation(seed, n, half)
        ET.SubElement(asset, "hfield", name="terrain", nrow=str(n), ncol=str(n),
                      size=_fmt(half, half, 0.03, 0.05),
                      elevation=" ".join(f"{v:.5f}" for v in elevation.ravel()))


def _inertial(body: ET.Element, inertial) -> None:
    ET.SubElement(body, "inertial", pos=_fmt(*inertial.com), mass=_fmt(inertial.mass),
                  fullinertia=_fmt(*inertial.inertia))


def _add_leg(torso: ET.Element, cfg: RobotConfig, mount, index: int) -> None:
    rgba = _LEFT_RGBA if mount.name.startswith("L") else _RIGHT_RGBA
    c, f, t = cfg.coxa_length, cfg.femur_length, cfg.tibia_length
    ranges = cfg.joint_ranges_deg()
    servos = cfg.servos()

    def joint(body: ET.Element, j: int, axis: str) -> None:
        servo = servos[j]
        lo, hi = ranges[j]
        ET.SubElement(body, "joint", name=f"{mount.name}_{JOINT_NAMES[j]}", axis=axis,
                      range=_fmt(math.radians(lo), math.radians(hi)),
                      damping=_fmt(servo.stall_torque / servo.no_load_speed),
                      armature=_fmt(cfg.servo_armature))

    # Coxa servo housing sits on the body at the hip.
    ET.SubElement(torso, "geom", name=f"{mount.name}_coxa_servo", type="box",
                  pos=_fmt(mount.hip_xy[0], mount.hip_xy[1], 0), euler=_fmt(0, 0, mount.yaw),
                  size=_fmt(0.020, 0.012, 0.018), mass=_fmt(cfg.coxa_servo.mass),
                  rgba=_SERVO_RGBA, **_NO_COLLISION)

    coxa = ET.SubElement(torso, "body", name=f"{mount.name}_coxa",
                         pos=_fmt(mount.hip_xy[0], mount.hip_xy[1], 0), euler=_fmt(0, 0, mount.yaw))
    joint(coxa, 0, "0 0 1")
    if cfg.mass_props is not None:
        _inertial(coxa, cfg.mass_props.coxa)
    ET.SubElement(coxa, "geom", type="capsule", fromto=_fmt(0, 0, 0, c, 0, 0), size="0.012",
                  mass=_fmt(cfg.coxa_link_mass), rgba=rgba, **_ROBOT_COLLISION)
    ET.SubElement(coxa, "geom", type="box", pos=_fmt(c, 0, 0), size=_fmt(0.018, 0.020, 0.012),
                  mass=_fmt(cfg.femur_servo.mass), rgba=_SERVO_RGBA, **_NO_COLLISION)

    femur = ET.SubElement(coxa, "body", name=f"{mount.name}_femur", pos=_fmt(c, 0, 0))
    joint(femur, 1, "0 -1 0")
    if cfg.mass_props is not None:
        _inertial(femur, cfg.mass_props.femur)
    ET.SubElement(femur, "geom", type="capsule", fromto=_fmt(0, 0, 0, f, 0, 0), size="0.012",
                  mass=_fmt(cfg.femur_link_mass), rgba=rgba, **_ROBOT_COLLISION)
    ET.SubElement(femur, "geom", type="box", pos=_fmt(f, 0, 0), size=_fmt(0.018, 0.020, 0.012),
                  mass=_fmt(cfg.tibia_servo.mass), rgba=_SERVO_RGBA, **_NO_COLLISION)

    tibia = ET.SubElement(femur, "body", name=f"{mount.name}_tibia", pos=_fmt(f, 0, 0))
    joint(tibia, 2, "0 -1 0")
    if cfg.mass_props is not None:
        _inertial(tibia, cfg.mass_props.tibia)
    ET.SubElement(tibia, "geom", type="capsule", fromto=_fmt(0, 0, 0, 0, 0, -t), size="0.010",
                  mass=_fmt(cfg.tibia_link_mass), rgba=rgba, **_ROBOT_COLLISION)
    ET.SubElement(tibia, "geom", name=f"{mount.name}_foot", type="sphere", pos=_fmt(0, 0, -t),
                  size=_fmt(cfg.foot_radius), density="0", friction="1.0 0.02 0.001",
                  rgba=_FOOT_RGBA, **_ROBOT_COLLISION)
    ET.SubElement(tibia, "site", name=f"{mount.name}_foot", pos=_fmt(0, 0, -t), size="0.005")


def build_mjcf(cfg: RobotConfig, gait_params: GaitParams, terrain: str = "flat", seed: int = 0) -> str:
    if terrain not in TERRAINS:
        raise ValueError(f"terrain must be one of {TERRAINS}, got {terrain!r}")
    if cfg.mass_props is not None and cfg.mass_props.is_stale():
        warnings.warn("cad/out/mass_properties.json is out of date: rebuild the CAD "
                      "(python -m cad.build)", UserWarning, stacklevel=2)

    root = ET.Element("mujoco", model="hexapod")
    ET.SubElement(root, "compiler", angle="radian", autolimits="true")
    ET.SubElement(root, "option", timestep=_fmt(cfg.timestep), integrator="implicitfast")
    visual = ET.SubElement(root, "visual")
    ET.SubElement(visual, "headlight", ambient="0.4 0.4 0.4", diffuse="0.6 0.6 0.6",
                  specular="0.1 0.1 0.1")
    ET.SubElement(visual, "global", offwidth="1920", offheight="1080", azimuth="135", elevation="-25")
    ET.SubElement(visual, "quality", shadowsize="4096")
    _add_assets(root, terrain, seed)

    world = ET.SubElement(root, "worldbody")
    ET.SubElement(world, "light", pos="0 0 3", dir="0 0 -1", directional="true")
    if terrain == "flat":
        ET.SubElement(world, "geom", name="floor", type="plane", size="0 0 0.05",
                      material="grid", **_FLOOR_COLLISION)
    else:
        ET.SubElement(world, "geom", name="floor", type="hfield", hfield="terrain",
                      material="grid", **_FLOOR_COLLISION)
        # Flat ground beyond the bumpy patch (1 mm lower so the two never touch the robot at once).
        ET.SubElement(world, "geom", name="ground_beyond", type="plane", size="0 0 0.05",
                      pos="0 0 -0.001", material="grid", **_FLOOR_COLLISION)

    spawn_z = gait_params.body_height + SPAWN_CLEARANCE
    torso = ET.SubElement(world, "body", name="torso", pos=_fmt(0, 0, spawn_z))
    ET.SubElement(torso, "freejoint", name="root")
    mp = cfg.mass_props
    if mp is not None:
        # The CAD export supplies the torso mass, CoM and inertia; the box is collision only.
        _inertial(torso, mp.torso)
        ET.SubElement(torso, "geom", name="torso", type="box", size=_fmt(*mp.torso_box_half),
                      pos=_fmt(*mp.torso_box_center), density="0", rgba=_BODY_RGBA, **_ROBOT_COLLISION)
    else:
        half = (cfg.body_length / 2, cfg.body_width / 2, cfg.body_thickness / 2)
        ET.SubElement(torso, "geom", name="torso", type="box", size=_fmt(*half), density="0",
                      rgba=_BODY_RGBA, **_ROBOT_COLLISION)
        # Body core mass (frame, battery, electronics, payload) at the configured CoM.
        ET.SubElement(torso, "geom", name="torso_mass", type="box", size=_fmt(*half),
                      pos=_fmt(cfg.com_forward, -cfg.com_sideways, 0), mass=_fmt(cfg.body_core_mass()),
                      group="3", rgba="1 0 0 0.3", **_NO_COLLISION)
    if cfg.payload_mass > 0:
        # A child body so the payload's mass counts even when the torso has an explicit <inertial>.
        fwd, side, up = cfg.payload_centre()
        payload = ET.SubElement(torso, "body", name="payload")
        ET.SubElement(payload, "geom", name="payload", type="box",
                      size=_fmt(*(s / 2 for s in cfg.payload_size)), pos=_fmt(fwd, -side, up),
                      mass=_fmt(cfg.payload_mass), rgba=_PAYLOAD_RGBA, **_ROBOT_COLLISION)
    ET.SubElement(torso, "site", name="imu", size="0.01", rgba="0 1 0 1")
    ET.SubElement(torso, "camera", name="track", mode="trackcom", pos="-0.6 -0.6 0.4",
                  xyaxes="1 -1 0 0.4 0.4 1.2")
    for i, mount in enumerate(leg_mounts(cfg)):
        _add_leg(torso, cfg, mount, i)

    actuator = ET.SubElement(root, "actuator")
    sensor = ET.SubElement(root, "sensor")
    ET.SubElement(sensor, "framequat", name="imu_quat", objtype="site", objname="imu")
    ET.SubElement(sensor, "gyro", name="imu_gyro", site="imu")
    ET.SubElement(sensor, "accelerometer", name="imu_acc", site="imu")
    ranges = cfg.joint_ranges_deg()
    for mount in leg_mounts(cfg):
        for j, (jname, servo) in enumerate(zip(JOINT_NAMES, cfg.servos())):
            name = f"{mount.name}_{jname}"
            lo, hi = ranges[j]
            ET.SubElement(actuator, "position", name=name, joint=name,
                          kp=_fmt(servo.stall_torque / math.radians(cfg.servo_stall_error_deg)),
                          forcerange=_fmt(-servo.stall_torque, servo.stall_torque),
                          forcelimited="true", ctrlrange=_fmt(math.radians(lo), math.radians(hi)),
                          dampratio=_fmt(cfg.servo_damping_ratio))
            ET.SubElement(sensor, "jointpos", name=f"{name}_pos", joint=name)
            ET.SubElement(sensor, "jointvel", name=f"{name}_vel", joint=name)
            # Drive output (P + D, capped at stall): what the STS "present load" register reports,
            # scaled to N*m. Motor torque = load - back-EMF damping * velocity (servo_torques()).
            ET.SubElement(sensor, "actuatorfrc", name=f"{name}_load", actuator=name)

    pose = stand_pose(cfg, gait_params)
    keyframe = ET.SubElement(root, "keyframe")
    ET.SubElement(keyframe, "key", name="stand", qpos=_fmt(0, 0, spawn_z, 1, 0, 0, 0, *pose),
                  ctrl=_fmt(*pose))

    ET.indent(root)
    return ET.tostring(root, encoding="unicode")


def load_model(cfg: RobotConfig = RobotConfig(), gait_params: GaitParams | None = None,
               terrain: str = "flat", seed: int = 0) -> mujoco.MjModel:
    gait_params = gait_params if gait_params is not None else GaitParams()
    return mujoco.MjModel.from_xml_string(build_mjcf(cfg, gait_params, terrain, seed))
