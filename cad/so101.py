"""The LeRobot SO-101 follower arm's official model (TheRobotStudio/SO-ARM100, Simulation/SO101/so101_new_calib.xml),
parsed with the standard library only: the kinematic tree, joint ranges, link inertials, mesh placements and sites.

Units are the XML's: metres, radians, kilograms; quaternions are MuJoCo's (w, x, y, z); every position and
orientation is in the parent body's frame. The XML is committed (cad/vendor/so101/); its meshes and the STEP files
are gitignored and come from `python -m cad.vendor_fetch so101`. Parsing needs none of them.
"""
from __future__ import annotations

import functools
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

from hexapod.cad_props import Inertial

VENDOR_DIR = Path(__file__).parent / "vendor"
XML_PATH = VENDOR_DIR / "so101" / "so101_new_calib.xml"
ASSETS_DIR = VENDOR_DIR / "so101" / "assets"
STEP_DIR = VENDOR_DIR / "so101" / "step"

# Mesh name -> its STEP, relative to STEP_DIR. Every mesh of the model except the waveshare mounting plate's (the
# controller board's plate has no STEP). The two STS3215 meshes use the repo's own cad/vendor/STS3215_03a.step, which
# is outside STEP_DIR, so their value climbs out of it: STEP_DIR / value resolves to cad/vendor/STS3215_03a.step.
# The stock base meshes are listed too: the base-motor holder's STEP is the envelope of the hexapod mount's collar.
STEP_FOR_MESH: dict[str, str] = {
    "base_so101_v2": "Base_SO101.step",
    "base_motor_holder_so101_v1": "Base_motor_holder_SO101.step",
    "sts3215_03a_v1": "../../STS3215_03a.step",
    "sts3215_03a_no_horn_v1": "../../STS3215_03a.step",
    "motor_holder_so101_base_v1": "Motor_holder_SO101_Base.step",
    "rotation_pitch_so101_v1": "Rotation_Pitch_SO101.step",
    "upper_arm_so101_v1": "Upper_arm_SO101.step",
    "under_arm_so101_v1": "Under_arm_SO101.step",
    "motor_holder_so101_wrist_v1": "Motor_holder_SO101_Wrist.step",
    "wrist_roll_pitch_so101_v2": "Wrist_Roll_Pitch_SO101.step",
    "wrist_roll_follower_so101_v1": "Wrist_Roll_Follower_SO101.step",
    "moving_jaw_so101_v1": "Moving_Jaw_SO101.step",
}


@dataclass(frozen=True)
class Mesh:
    name: str
    pos: tuple[float, float, float]
    quat: tuple[float, float, float, float]
    collision: bool       # the XML's collision-class geom (False: visual only)


@dataclass(frozen=True)
class Link:
    name: str
    parent: str | None
    pos: tuple[float, float, float]          # body frame in the parent's, at joint angle 0
    quat: tuple[float, float, float, float]
    joint: str | None
    axis: tuple[float, float, float] | None
    range_rad: tuple[float, float] | None
    inertial: Inertial                       # about the CoM, in this body's frame
    meshes: tuple[Mesh, ...]


_ORIGIN = (0.0, 0.0, 0.0)
_IDENTITY = (1.0, 0.0, 0.0, 0.0)


def _floats(text: str | None, n: int, default: tuple[float, ...] | None = None) -> tuple[float, ...]:
    if text is None:
        assert default is not None
        return default
    v = tuple(float(x) for x in text.split())
    assert len(v) == n, text
    return v


@functools.lru_cache(maxsize=None)
def _load(path: Path) -> tuple[tuple[Link, ...], dict[str, tuple[str, tuple, tuple]]]:
    root = ET.parse(path).getroot()
    links: list[Link] = []
    sites: dict[str, tuple[str, tuple, tuple]] = {}

    def walk(body: ET.Element, parent: str | None) -> None:
        name = body.get("name")
        joint = body.find("joint")
        inertial = body.find("inertial")
        meshes = tuple(Mesh(g.get("mesh"), _floats(g.get("pos"), 3, _ORIGIN), _floats(g.get("quat"), 4, _IDENTITY),
                            g.get("class") == "collision")
                       for g in body.findall("geom") if g.get("mesh"))
        links.append(Link(
            name, parent, _floats(body.get("pos"), 3, _ORIGIN), _floats(body.get("quat"), 4, _IDENTITY),
            None if joint is None else joint.get("name"),
            None if joint is None else _floats(joint.get("axis"), 3),
            None if joint is None else _floats(joint.get("range"), 2),
            Inertial(float(inertial.get("mass")), _floats(inertial.get("pos"), 3),
                     _floats(inertial.get("fullinertia"), 6)),
            meshes))
        for s in body.findall("site"):
            sites[s.get("name")] = (name, _floats(s.get("pos"), 3, _ORIGIN), _floats(s.get("quat"), 4, _IDENTITY))
        for child in body.findall("body"):
            walk(child, name)

    walk(root.find("worldbody").find("body"), None)
    return tuple(links), sites


def links() -> tuple[Link, ...]:
    """The bodies in the official order, `base` first."""
    return _load(XML_PATH)[0]


def joint_names() -> tuple[str, ...]:
    return tuple(l.joint for l in links() if l.joint is not None)


def site(name: str) -> tuple[str, tuple[float, float, float], tuple[float, float, float, float]]:
    """(body, pos, quat) of a named site, in its body's frame."""
    return _load(XML_PATH)[1][name]


def assets_present() -> bool:
    """Every mesh the XML names is in ASSETS_DIR."""
    root = ET.parse(XML_PATH).getroot()
    return all((ASSETS_DIR / m.get("file")).is_file() for m in root.iter("mesh"))


def steps_present() -> bool:
    """Every STEP in STEP_FOR_MESH exists (the STS3215 ones at cad/vendor/STS3215_03a.step)."""
    return all((STEP_DIR / rel).is_file() for rel in STEP_FOR_MESH.values())
