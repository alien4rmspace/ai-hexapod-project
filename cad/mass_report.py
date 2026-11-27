"""Mass, centre of mass and inertia of the robot from the CAD, and the mass-properties JSON the sim reads.

Each solid's volume properties come from OCCT (BRepGProp): a printed part at its effective density
(cad.part.effective_density: a solid skin of its print class's walls over the surface, infill inside), a bought part
at its VENDOR mass spread evenly through its STEP solid or datasheet box. The links are the sim's: "torso" in the body
frame (cad.body.body_solids, the battery at battery_x, plus MASS_WIRING_ALLOWANCE_G spread evenly over the body's
bounding box with the battery at BATT_X: the wiring stays put when the pack moves), "coxa", "femur" and "tibia" in
their link frames (cad.leg.link_solids; all six legs share them). The CoM report stands the robot at the walk stance,
every coxa at 0; with the arm it adds ARM_MASS as a point at the arm pad's centre plus ARM_COM_OFFSET. A tripod's
margin is the signed distance (plan view) from the CoM to the nearest edge of the triangle its three feet's contact
points make, negative outside.

The JSON also records `vendor_sources`, which bought parts came from a vendor STEP and which from a datasheet box: the
STEPs aren't in git, so a clone without them computes other numbers from the same params.py (`json_numbers`).

Units: this module and hexapod.config are where the CAD's mm and g become SI. An Inertial is kg, m and kg m^2: the
inertia about the CoM in the frame's axes, as the tensor's terms (Ixy = -sum(m x y)), which is MuJoCo's fullinertia.
The reports are in mm and g.
"""
from __future__ import annotations

import functools
import json
import math
from pathlib import Path
from typing import Sequence

import numpy as np
from build123d import Location, Shape
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps

from cad import assembly, body, leg, vendor_parts
from cad import params as P
from cad.part import effective_density          # R1: it lives in cad.part (the render CLI uses it); used from here
from cad.parts import PART_COUNTS, build_all
from cad.vendor_parts import VendorPart
from hexapod.cad_props import (MASS_PROPS_PATH, CadMassProperties, Inertial, dump_mass_properties,
                               load_mass_properties, params_sha256)
from hexapod.config import LEG_NAMES
from hexapod.gaits import GAITS

M_PER_MM = 1e-3
KG_PER_G = 1e-3
_TERMS = ((0, 0), (1, 1), (2, 2), (0, 1), (0, 2), (1, 2))   # Ixx Iyy Izz Ixy Ixz Iyz
_CASES = (("no_arm", None, False), ("arm", None, True), ("arm_battery_rearmost", P.BATT_X_MIN, True))
_JSON_RTOL = 1e-6    # the committed JSON matches the CAD to this (OCCT round-off across builds; not a dimension)


# --- inertials ---

def _tensor(inertia: Sequence[float]) -> np.ndarray:
    xx, yy, zz, xy, xz, yz = inertia
    return np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])


def _terms(t: np.ndarray) -> tuple[float, float, float, float, float, float]:
    return tuple(float(t[i, j]) for i, j in _TERMS)


def solid_inertial(solid: Shape, density_kg_m3: float) -> Inertial:
    """The solid (mm, where it stands) at a uniform density: its mass, CoM and inertia about the CoM, SI."""
    g = GProp_GProps()
    BRepGProp.VolumeProperties_s(solid.wrapped, g)       # unit density: Mass() is the volume, mm^3
    c, m = g.CentreOfMass(), g.MatrixOfInertia()           # the tensor about the CoM, mm^5
    k = density_kg_m3 * M_PER_MM ** 5
    return Inertial(density_kg_m3 * g.Mass() * M_PER_MM ** 3, (c.X() * M_PER_MM, c.Y() * M_PER_MM, c.Z() * M_PER_MM),
                    tuple(k * m.Value(i + 1, j + 1) for i, j in _TERMS))


def _density(name: str) -> float:
    """kg/m^3 of a printed part (a cad.parts name: its effective density) or a bought one (a VENDOR key: its mass_g
    spread through its solid)."""
    if name in PART_COUNTS:
        return effective_density(build_all()[name])
    vp = vendor_parts.load(name)
    return vp.mass_g * KG_PER_G / (vp.solid.volume * M_PER_MM ** 3)


def vendor_inertial(vp: VendorPart, loc: Location) -> Inertial:
    """A bought part at loc: its solid (the STEP, or the datasheet box) with its mass_g spread evenly through it."""
    return solid_inertial(vp.solid.moved(loc), _density(vp.name))


def combine(items: Sequence[Inertial]) -> Inertial:
    """The items as one body: total mass, mass-weighted CoM, inertia about it (parallel-axis theorem)."""
    items = list(items)
    m = sum(i.mass for i in items)
    if not m > 0:
        raise ValueError("nothing to combine: no mass")
    c = sum(i.mass * np.array(i.com) for i in items) / m
    t = np.zeros((3, 3))
    for i in items:
        d = np.array(i.com) - c
        t += _tensor(i.inertia) + i.mass * (d @ d * np.eye(3) - np.outer(d, d))
    return Inertial(float(m), tuple(float(v) for v in c), _terms(t))


def _moved(i: Inertial, loc: Location) -> Inertial:
    """An inertial in a frame placed at loc (mm), expressed in the parent frame."""
    t = loc.wrapped.Transformation()
    r = np.array([[t.Value(a, b) for b in (1, 2, 3)] for a in (1, 2, 3)])
    p = np.array([t.Value(a, 4) for a in (1, 2, 3)]) * M_PER_MM
    return Inertial(i.mass, tuple(float(v) for v in r @ np.array(i.com) + p), _terms(r @ _tensor(i.inertia) @ r.T))


def _box_inertial(mass: float, lo: Sequence[float], hi: Sequence[float]) -> Inertial:
    """mass (kg) spread evenly over the axis-aligned box lo .. hi (mm)."""
    size = [(b - a) * M_PER_MM for a, b in zip(lo, hi)]
    sq = [s * s for s in size]
    return Inertial(mass, tuple((a + b) / 2 * M_PER_MM for a, b in zip(lo, hi)),
                    (mass * (sq[1] + sq[2]) / 12, mass * (sq[0] + sq[2]) / 12, mass * (sq[0] + sq[1]) / 12, 0.0, 0.0,
                     0.0))


# --- the links ---

@functools.cache
def body_box() -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    """(min, max) corners (mm, body frame) of the body's bounding box: every body solid, the battery at BATT_X. The
    sim's torso collision box, and where the wiring allowance is spread (it stays there wherever the pack goes)."""
    boxes = [s.bounding_box() for _, s, _ in body.body_solids()]
    return (tuple(min(getattr(b.min, a) for b in boxes) for a in "XYZ"),
            tuple(max(getattr(b.max, a) for b in boxes) for a in "XYZ"))


@functools.cache
def _link_inertials(battery_x: float | None) -> tuple[tuple[str, Inertial], ...]:
    torso = [solid_inertial(s, _density(kind.split(":", 1)[1])) for _, s, kind in body.body_solids(battery_x)]
    torso.append(_box_inertial(P.MASS_WIRING_ALLOWANCE_G * KG_PER_G, *body_box()))
    out = [("torso", combine(torso))]
    for link, items in leg.link_solids().items():
        out.append((link, combine([solid_inertial(s, _density(label)) for label, s in items])))
    return tuple(out)


def link_inertials(battery_x: float | None = None) -> dict[str, Inertial]:
    """The sim's links: "torso" (body frame, the battery at battery_x, default BATT_X, with the wiring allowance),
    "coxa", "femur" and "tibia" (link frames, the same for every leg)."""
    return dict(_link_inertials(battery_x))


def masses_g() -> dict[str, float]:
    """Grams: each link ("torso" with the battery at BATT_X, "coxa", "femur", "tibia"), one "leg" and the "total"."""
    out = {link: i.mass / KG_PER_G for link, i in link_inertials().items()}
    out["leg"] = sum(out[link] for link in leg.LINKS)
    out["total"] = out["torso"] + 6 * out["leg"]
    return out


# --- the robot at the walk stance ---

def _arm_com_mm() -> tuple[float, float, float]:
    ox, oy, oz = P.ARM_COM_OFFSET
    return (P.ARM_PAD_X + ox, oy, P.BODY_TOP_Z + oz)


@functools.cache
def robot_inertial(battery_x: float | None = None, arm: bool = False) -> Inertial:
    """The whole robot at the walk stance (every coxa at 0), body frame, the battery at battery_x (default BATT_X);
    with arm, ARM_MASS as a point at the arm pad's centre plus ARM_COM_OFFSET."""
    li, angles = link_inertials(battery_x), assembly.leg_angles("walk")
    items = [li["torso"]] + [_moved(li[link], assembly.link_location(n, link, angles))
                             for n in LEG_NAMES for link in leg.LINKS]
    if arm:
        items.append(Inertial(P.ARM_MASS * KG_PER_G, tuple(v * M_PER_MM for v in _arm_com_mm()), (0.0,) * 6))
    return combine(items)


def battery_x_to_centre() -> float:
    """The battery position (mm, its BATT_X) that would put the CoM with the arm on over the body centre (x = 0), at
    the walk stance: the pack and what rides with it move the CoM linearly. Reported, not designed for: it may lie
    outside the rail."""
    x0, x1 = P.BATT_X_MIN, P.BATT_X_MAX
    c0, c1 = (robot_inertial(x, arm=True).com[0] for x in (x0, x1))
    return x0 - c0 * (x1 - x0) / (c1 - c0)


def tripods() -> list[tuple[str, ...]]:
    """The tripod gait's two leg groups (hexapod.gaits: the legs that swing together)."""
    groups: dict[float, list[str]] = {}
    for n in LEG_NAMES:
        groups.setdefault(GAITS["tripod"][1][n], []).append(n)
    return [tuple(g) for _, g in sorted(groups.items())]


def _cross(o: np.ndarray, a: np.ndarray, b: np.ndarray) -> float:
    return float((a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]))


def _segment_distance(p: np.ndarray, a: np.ndarray, b: np.ndarray) -> float:
    t = min(1.0, max(0.0, float((p - a) @ (b - a) / ((b - a) @ (b - a)))))
    return float(np.linalg.norm(p - (a + t * (b - a))))


def _triangle_margin(p: np.ndarray, tri: Sequence[np.ndarray]) -> float:
    """Signed distance (plan view) from p to the triangle's boundary: positive inside, negative outside."""
    a, b, c = tri
    if _cross(a, b, c) < 0:
        b, c = c, b                                                  # counter-clockwise
    edges = ((a, b), (b, c), (c, a))
    inside = min(_cross(o, q, p) / float(np.linalg.norm(q - o)) for o, q in edges)
    return inside if inside >= 0 else -min(_segment_distance(p, o, q) for o, q in edges)


def tripod_margin(com_mm: Sequence[float]) -> float:
    """mm, the smaller of the two tripods' margins at the walk stance: the CoM's (projected onto the ground) signed
    distance to the nearest edge of the tripod's support triangle (its feet's contact points), negative outside."""
    angles, p = assembly.leg_angles("walk"), np.array(com_mm[:2], dtype=float)
    feet = {n: assembly.foot_centre(n, angles) for n in LEG_NAMES}
    return min(_triangle_margin(p, [np.array([feet[n].X, feet[n].Y]) for n in tri]) for tri in tripods())


def com_report() -> dict[str, dict]:
    """The CoM (mm, body frame) and tripod margin (mm) at the walk stance: "no_arm" and "arm" with the battery at
    BATT_X, "arm_battery_rearmost" at BATT_X_MIN, which also gives the battery position that would centre the CoM
    with the arm ("battery_x_to_centre_mm")."""
    out = {}
    for case, x, arm in _CASES:
        c = [v / M_PER_MM for v in robot_inertial(x, arm).com]
        out[case] = {"com_mm": c, "tripod_margin_mm": tripod_margin(c)}
    out["arm_battery_rearmost"]["battery_x_to_centre_mm"] = battery_x_to_centre()
    return out


# --- the JSON and the Markdown report ---

def properties() -> CadMassProperties:
    """The sim's mass properties from the CAD as it stands: the link inertials (the battery at BATT_X), the torso's
    collision box (the body's bounding box), the total mass and params.py's hash."""
    li = link_inertials()
    lo, hi = body_box()
    return CadMassProperties(
        torso=li["torso"], coxa=li["coxa"], femur=li["femur"], tibia=li["tibia"],
        torso_box_center=tuple((a + b) / 2 * M_PER_MM for a, b in zip(lo, hi)),
        torso_box_half=tuple((b - a) / 2 * M_PER_MM for a, b in zip(lo, hi)),
        total_mass=li["torso"].mass + 6 * sum(li[link].mass for link in leg.LINKS),
        params_sha256=params_sha256())


def _numbers(p: CadMassProperties) -> list[float]:
    out = [p.total_mass, *p.torso_box_center, *p.torso_box_half]
    for i in (p.torso, p.coxa, p.femur, p.tibia):
        out += [i.mass, *i.com, *i.inertia]
    return out


def vendor_sources() -> dict[str, str]:
    """Where each bought part's solid comes from here: "step" (its vendor STEP in cad/vendor/, which git doesn't carry)
    or "box" (the datasheet stand-in). The masses don't change, their CoMs and inertias do."""
    return {name: "step" if vendor_parts.load(name).from_step else "box" for name in P.VENDOR}


def json_vendor_sources(path: Path = MASS_PROPS_PATH) -> dict[str, str] | None:
    """The vendor_sources the JSON at path was written with (an extra key hexapod.cad_props ignores); None if it is
    missing or doesn't record them."""
    path = Path(path)
    return json.loads(path.read_text()).get("vendor_sources") if path.exists() else None


def _sources_text(sources: dict[str, str] | None) -> str:
    if sources is None:
        return "unrecorded"
    names = {kind: [n for n, s in sources.items() if s == kind] for kind in ("step", "box")}
    return f"STEP: {', '.join(names['step']) or 'none'}; box: {', '.join(names['box']) or 'none'}"


def json_stale(path: Path = MASS_PROPS_PATH) -> list[str]:
    """Why the mass-properties JSON at path is out of date, if it is: missing, or written before params.py last changed
    (its hash, what the sim checks too)."""
    committed = load_mass_properties(path)
    if committed is None:
        return [f"{Path(path).name} missing"]
    return ["params.py changed since it was written"] if committed.is_stale() else []


def json_numbers(path: Path = MASS_PROPS_PATH) -> tuple[bool, str]:
    """Whether the JSON's numbers match properties() here (to _JSON_RTOL), and a line saying so with the vendor sources
    here and, when they differ, the ones the JSON was written with: a clone without the gitignored vendor STEPs builds
    the bought parts from boxes, so its numbers differ without anything being stale."""
    committed = load_mass_properties(path)
    if committed is None:
        return False, f"{Path(path).name} missing"
    same = all(math.isclose(a, b, rel_tol=_JSON_RTOL, abs_tol=1e-12)
               for a, b in zip(_numbers(committed), _numbers(properties())))
    here, built = vendor_sources(), json_vendor_sources(path)
    text = ("match this CAD" if same else "differ from this CAD") + f" (here {_sources_text(here)})"
    if built != here:
        text += f"; the JSON was written with {_sources_text(built)}"
    elif not same:
        text += "; same vendor sources: regenerate it (Task 14 Step 5)"
    return same, text


def _row(name: str, i: Inertial, frame: str) -> str:
    com = ", ".join(f"{v / M_PER_MM:.1f}" for v in i.com)
    inertia = ", ".join(f"{v:.3e}" for v in i.inertia[:3])
    return f"| {name} | {i.mass / KG_PER_G:.1f} | {com} | {inertia} | {frame} |"


def markdown(props: CadMassProperties, report: dict[str, dict], sources: dict[str, str]) -> str:
    """The Markdown mass report: per link and total (props), the vendor sources it was built from, and the com_report
    table (report)."""
    leg_g = sum(i.mass for i in (props.coxa, props.femur, props.tibia)) / KG_PER_G
    ax, ay, az = _arm_com_mm()
    where = {"no_arm": f"battery at BATT_X {P.BATT_X:g}",
             "arm": f"arm {P.ARM_MASS:g} g at ({ax:g}, {ay:g}, {az:g}), battery at BATT_X {P.BATT_X:g}",
             "arm_battery_rearmost": f"arm on, battery at BATT_X_MIN {P.BATT_X_MIN:g}"}
    lines = [
        "# Mass report", "",
        f"Generated by `cad.mass_report` from `cad/params.py` (sha256 `{props.params_sha256[:12]}`). Printed parts "
        "at their effective density (the print class's walls solid, infill inside), bought parts at their `VENDOR` "
        f"masses, and `MASS_WIRING_ALLOWANCE_G` ({P.MASS_WIRING_ALLOWANCE_G:g} g: wiring, fasteners, bearings) spread "
        "over the body's bounding box. Inertia about each link's CoM in its frame's axes.", "",
        f"Bought parts' solids ({_sources_text(sources)}): a vendor STEP where `cad/vendor/` has it (gitignored), "
        "else its datasheet box.", "",
        "| Link | Mass (g) | CoM x, y, z (mm) | Ixx, Iyy, Izz (kg m^2) | Frame |",
        "|---|---|---|---|---|",
        _row("torso", props.torso, f"body, battery at BATT_X {P.BATT_X:g}"),
        _row("coxa (each leg)", props.coxa, "coxa link"),
        _row("femur (each leg)", props.femur, "femur link"),
        _row("tibia (each leg)", props.tibia, "tibia link"), "",
        f"Each leg {leg_g:.1f} g, six legs {6 * leg_g:.1f} g, torso {props.torso.mass / KG_PER_G:.1f} g. "
        f"**Total {props.total_mass / KG_PER_G:.0f} g.**", "",
        "## Centre of mass at the walk stance", "",
        "Every coxa at 0. Tripod margin: the CoM's distance inside the nearer edge of either tripod's support triangle "
        f"(negative outside). The battery rail runs BATT_X {P.BATT_X_MIN:g} .. {P.BATT_X_MAX:g}.", "",
        "| Case | Setup | CoM x, y, z (mm) | Tripod margin (mm) | Battery x to centre (mm) |",
        "|---|---|---|---|---|"]
    for case, r in report.items():
        centre = r.get("battery_x_to_centre_mm")
        lines.append(f"| {case} | {where[case]} | {', '.join(f'{v:.2f}' for v in r['com_mm'])} | "
                     f"{r['tripod_margin_mm']:.1f} | {'' if centre is None else f'{centre:.1f}'} |")
    return "\n".join(lines) + "\n"


def write(json_path: Path, md_path: Path) -> CadMassProperties:
    """Write the sim's mass-properties JSON (hexapod.cad_props, plus the vendor_sources it was built from) and the
    Markdown report; return what was written."""
    props, sources = properties(), vendor_sources()
    dump_mass_properties(props, json_path)
    d = json.loads(Path(json_path).read_text())
    d["vendor_sources"] = sources                  # an extra key: hexapod.cad_props reads only its own
    Path(json_path).write_text(json.dumps(d, indent=2) + "\n")
    md_path = Path(md_path)
    md_path.parent.mkdir(parents=True, exist_ok=True)
    md_path.write_text(markdown(props, com_report(), sources), encoding="utf-8")
    return props
