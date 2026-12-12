"""Mass properties exported by the CAD build (cad/out/mass_properties.json).

Pure stdlib: the simulator reads the JSON and never imports build123d. Units are SI;
frames are the link (or torso) body frames used by the MJCF model.
"""

from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass
from pathlib import Path

_REPO = Path(__file__).resolve().parents[1]
MASS_PROPS_PATH = _REPO / "cad" / "out" / "mass_properties.json"
PARAMS_PATH = _REPO / "cad" / "params.py"


@dataclass(frozen=True)
class Inertial:
    mass: float  # kg
    com: tuple[float, float, float]  # m, in the body frame
    inertia: tuple[float, float, float, float, float, float]  # about the CoM: Ixx Iyy Izz Ixy Ixz Iyz


@dataclass(frozen=True)
class CadMassProperties:
    torso: Inertial
    coxa: Inertial
    femur: Inertial
    tibia: Inertial
    torso_box_center: tuple[float, float, float]
    torso_box_half: tuple[float, float, float]
    total_mass: float  # kg: the torso and six legs; the arm and its base are left out of the torso inertial
    params_sha256: str
    # The SO-101's base on the arm pad (the turntable's fixed parts, the pan STS3215) in the torso frame, and its
    # collision box; the torso's inertial leaves it out. None in a JSON written before the arm (spec D8).
    arm_base: Inertial | None = None
    arm_base_box_center: tuple[float, float, float] | None = None
    arm_base_box_half: tuple[float, float, float] | None = None

    def is_stale(self) -> bool:
        return self.params_sha256 != params_sha256()


def params_sha256(path: Path = PARAMS_PATH) -> str:
    data = Path(path).read_bytes().replace(b"\r\n", b"\n")
    return hashlib.sha256(data).hexdigest()


def _inertial_from(d: dict) -> Inertial:
    return Inertial(float(d["mass"]), tuple(float(v) for v in d["com"]),
                    tuple(float(v) for v in d["inertia"]))


def _inertial_to(i: Inertial) -> dict:
    return {"mass": i.mass, "com": list(i.com), "inertia": list(i.inertia)}


def load_mass_properties(path: Path = MASS_PROPS_PATH) -> CadMassProperties | None:
    path = Path(path)
    if not path.exists():
        return None
    d = json.loads(path.read_text())
    box = d.get("arm_base_box")
    return CadMassProperties(
        torso=_inertial_from(d["torso"]), coxa=_inertial_from(d["coxa"]),
        femur=_inertial_from(d["femur"]), tibia=_inertial_from(d["tibia"]),
        torso_box_center=tuple(float(v) for v in d["torso_box"]["center"]),
        torso_box_half=tuple(float(v) for v in d["torso_box"]["half_size"]),
        total_mass=float(d["total_mass"]), params_sha256=str(d["params_sha256"]),
        arm_base=_inertial_from(d["arm_base"]) if "arm_base" in d else None,
        arm_base_box_center=None if box is None else tuple(float(v) for v in box["center"]),
        arm_base_box_half=None if box is None else tuple(float(v) for v in box["half_size"]),
    )


def dump_mass_properties(props: CadMassProperties, path: Path) -> None:
    d = {
        "params_sha256": props.params_sha256,
        "total_mass": props.total_mass,
        "torso": _inertial_to(props.torso),
        "coxa": _inertial_to(props.coxa),
        "femur": _inertial_to(props.femur),
        "tibia": _inertial_to(props.tibia),
        "torso_box": {"center": list(props.torso_box_center), "half_size": list(props.torso_box_half)},
    }
    if props.arm_base is not None:
        d["arm_base"] = _inertial_to(props.arm_base)
    if props.arm_base_box_center is not None:
        d["arm_base_box"] = {"center": list(props.arm_base_box_center), "half_size": list(props.arm_base_box_half)}
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(d, indent=2) + "\n")
