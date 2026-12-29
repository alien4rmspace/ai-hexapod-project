"""Mass, centre of mass and inertia of the robot from the CAD, and the mass-properties JSON the sim reads.

Each solid's volume properties come from OCCT (BRepGProp): a printed part at its effective density
(cad.part.effective_density: a solid skin, its print class's walls on the sides and its top and bottom layers on the
flat faces in its print pose, infill inside), a bought part
at its VENDOR mass spread evenly through its STEP solid or datasheet box. The links are the sim's: "torso" in the body
frame (cad.body.body_solids, the battery at battery_x, plus MASS_WIRING_ALLOWANCE_G spread evenly over the body's
bounding box with the battery at BATT_X: the wiring stays put when the pack moves), "coxa", "femur" and "tibia" in
their link frames (cad.leg.link_solids; all six legs share them). The SO-101's base on the arm pad (the pan turntable
unit's fixed parts and the pan STS3215: `arm_base_inertial`, its own entry in the JSON with its collision box) is left
out of the torso: it is the arm's (spec D8). The CoM report stands the robot at the walk stance, every coxa at 0; with
the arm it adds cad.arm.arm_inertial at the stow (ARM_STOW_DEG): the base from its geometry and the SO-101's links from
cad.so101.links' inertials (the shoulder's from its parts, P.SHOULDER_INERTIAL with the STS3250 in it; the stock links
as printed, P.STOCK_LINK_INERTIALS; the twin-jaw parts, the camera and its hardware on the gripper link, and the rest
pad on the upper arm).
A tripod's margin is the signed distance (plan view) from the CoM to the nearest edge of the triangle its three feet's
contact points make, negative outside; the support margin is the same to the six feet's polygon (`support_margin`, the
pick's CoM rule, spec D6).

The JSON also records `vendor_sources`, which bought parts came from a vendor STEP and which from a datasheet box, and
whether the Jetson case's cover came from the user's mesh or its stand-in: the STEPs and the mesh aren't in git, so a
clone without them computes other numbers from the same params.py (`json_numbers`). The cover weighs its measured
CASE_COVER_MASS_G and its magnets either way.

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

from cad import arm, assembly, body, jetson_case, leg, so101, turntable, twin_jaw, vendor_parts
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
    """kg/m^3 of a printed part (a cad.parts name: its effective density), the Jetson case's cover ("jetson_cover":
    CASE_COVER_MASS_G and its 2 CASE_MAGNETS magnets spread through its solid, the mesh or its stand-in,
    jetson_case.cover_or_box), the 6808 ("6808": BEARING_6808_MASS_G spread through its two rings,
    cad.turntable.bearing_rings, as the unit places them: the inner on the shoulder, the outer on the torso) or another
    bought part (a VENDOR key: its mass_g spread through its solid)."""
    if name in PART_COUNTS:
        return effective_density(build_all()[name])
    if name == "jetson_cover":
        g = P.CASE_COVER_MASS_G + 2 * P.CASE_MAGNETS * P.MAGNET_MASS_G
        return g * KG_PER_G / (jetson_case.cover_or_box()[0].volume * M_PER_MM ** 3)
    if name == "6808":
        inner, outer = turntable.bearing_rings()
        return P.BEARING_6808_MASS_G * KG_PER_G / ((inner.volume + outer.volume) * M_PER_MM ** 3)
    vp = vendor_parts.load(name)
    return vp.mass_g * KG_PER_G / (vp.solid.volume * M_PER_MM ** 3)


def part_mass_g(name: str) -> float:
    """g of a printed part (a cad.parts name): its solid at its effective density (`_density`)."""
    return solid_inertial(build_all()[name].solid, _density(name)).mass / KG_PER_G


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


@functools.cache
def arm_base_inertial() -> Inertial:
    """The SO-101's base on the arm pad as one body in the body frame: the pan turntable unit's fixed parts and the pan
    STS3215 (cad.arm.BASE_LABELS) where cad.assembly.arm_base_parts places them, each at its density (spec D8). The
    torso's inertial leaves it out."""
    return combine([solid_inertial(p.solid, _density(p.kind.split(":", 1)[1])) for p in assembly.arm_base_parts()])


@functools.cache
def arm_base_box() -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    """(min, max) corners (mm, body frame) of the arm base's bounding box: the sim's collision box for it."""
    boxes = [p.solid.bounding_box() for p in assembly.arm_base_parts()]
    return (tuple(min(getattr(b.min, a) for b in boxes) for a in "XYZ"),
            tuple(max(getattr(b.max, a) for b in boxes) for a in "XYZ"))


def masses_g() -> dict[str, float]:
    """Grams: each link ("torso" with the battery at BATT_X, "coxa", "femur", "tibia"), one "leg" and the "total"."""
    out = {link: i.mass / KG_PER_G for link, i in link_inertials().items()}
    out["leg"] = sum(out[link] for link in leg.LINKS)
    out["total"] = out["torso"] + 6 * out["leg"]
    return out


STRUCTURE_PARTS = ("body_bottom", "body_top", "body_servo_pad", "fuse_panel")
"""The printed parts that make the body's structure (the closed-box redesign's mass goal counts these)."""


def structure_mass_g() -> float:
    """Grams: the structure's printed parts (STRUCTURE_PARTS that PART_COUNTS lists), each its count x its solid at its
    effective density."""
    built = build_all()
    return sum(PART_COUNTS[k] * solid_inertial(built[k].solid, effective_density(built[k])).mass / KG_PER_G
               for k in STRUCTURE_PARTS if k in PART_COUNTS)


# --- the robot at the walk stance ---

@functools.cache
def robot_inertial(battery_x: float | None = None, arm: bool = False) -> Inertial:
    """The whole robot at the walk stance (every coxa at 0), body frame, the battery at battery_x (default BATT_X);
    with arm, the SO-101 and its base stowed (cad.arm.arm_inertial at ARM_STOW_DEG)."""
    li, angles = link_inertials(battery_x), assembly.leg_angles("walk")
    items = [li["torso"]] + [_moved(li[link], assembly.link_location(n, link, angles))
                             for n in LEG_NAMES for link in leg.LINKS]
    if arm:
        items.append(arm_stowed())
    return combine(items)


@functools.cache
def arm_stowed() -> Inertial:
    """The SO-101 and its base at the stow (cad.arm.arm_inertial at ARM_STOW_DEG), body frame."""
    return arm.arm_inertial(P.ARM_STOW_DEG)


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


def _hull(pts: Sequence[np.ndarray]) -> list[np.ndarray]:
    """The points' convex hull, counter-clockwise (Andrew's monotone chain)."""
    pts = [np.array(p) for p in sorted(tuple(float(v) for v in p) for p in pts)]

    def chain(seq: list[np.ndarray]) -> list[np.ndarray]:
        out: list[np.ndarray] = []
        for q in seq:
            while len(out) >= 2 and _cross(out[-2], out[-1], q) <= 0:
                out.pop()
            out.append(q)
        return out[:-1]
    return chain(pts) + chain(pts[::-1])


def _polygon_margin(p: np.ndarray, pts: Sequence[np.ndarray]) -> float:
    """Signed distance (plan view) from p to the boundary of the points' convex hull: positive inside, negative
    outside."""
    poly = _hull(pts)
    edges = list(zip(poly, poly[1:] + poly[:1]))
    inside = min(_cross(o, q, p) / float(np.linalg.norm(q - o)) for o, q in edges)
    return inside if inside >= 0 else -min(_segment_distance(p, o, q) for o, q in edges)


def _feet_xy() -> dict[str, np.ndarray]:
    """Each foot's contact point in plan (mm, body frame) at the walk stance, every coxa at 0."""
    angles = assembly.leg_angles("walk")
    return {n: np.array([assembly.foot_centre(n, angles).X, assembly.foot_centre(n, angles).Y]) for n in LEG_NAMES}


def tripod_margin(com_mm: Sequence[float]) -> float:
    """mm, the smaller of the two tripods' margins at the walk stance: the CoM's (projected onto the ground) signed
    distance to the nearest edge of the tripod's support triangle (its feet's contact points), negative outside."""
    feet, p = _feet_xy(), np.array(com_mm[:2], dtype=float)
    return min(_polygon_margin(p, [feet[n] for n in tri]) for tri in tripods())


def support_margin(com_mm: Sequence[float]) -> float:
    """mm, the CoM's (projected onto the ground) signed distance to the nearest edge of the six feet's support polygon
    at the walk stance (their contact points' convex hull), negative outside: the pick's CoM rule (spec D6)."""
    return _polygon_margin(np.array(com_mm[:2], dtype=float), list(_feet_xy().values()))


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

def _centre_half(lo: Sequence[float], hi: Sequence[float]) -> tuple[tuple[float, ...], tuple[float, ...]]:
    """A box's (min, max) corners in mm as its centre and half sizes in m."""
    return (tuple((a + b) / 2 * M_PER_MM for a, b in zip(lo, hi)),
            tuple((b - a) / 2 * M_PER_MM for a, b in zip(lo, hi)))


def properties() -> CadMassProperties:
    """The sim's mass properties from the CAD as it stands: the link inertials (the battery at BATT_X), the torso's
    collision box (the body's bounding box), the total mass (the torso and six legs: without the arm, its base
    included), params.py's hash, and the arm base's inertial and collision box (spec D8)."""
    li = link_inertials()
    torso_c, torso_h = _centre_half(*body_box())
    base_c, base_h = _centre_half(*arm_base_box())
    return CadMassProperties(
        torso=li["torso"], coxa=li["coxa"], femur=li["femur"], tibia=li["tibia"],
        torso_box_center=torso_c, torso_box_half=torso_h,
        total_mass=li["torso"].mass + 6 * sum(li[link].mass for link in leg.LINKS),
        params_sha256=params_sha256(),
        arm_base=arm_base_inertial(), arm_base_box_center=base_c, arm_base_box_half=base_h)


def _numbers(p: CadMassProperties) -> list[float]:
    out = [p.total_mass, *p.torso_box_center, *p.torso_box_half]
    for i in (p.torso, p.coxa, p.femur, p.tibia):
        out += [i.mass, *i.com, *i.inertia]
    if p.arm_base is not None:
        out += [p.arm_base.mass, *p.arm_base.com, *p.arm_base.inertia, *p.arm_base_box_center, *p.arm_base_box_half]
    return out


def vendor_sources() -> dict[str, str]:
    """Where each bought part's solid comes from here: "step" (its vendor STEP in cad/vendor/, which git doesn't carry)
    or "box" (the datasheet stand-in); and the Jetson case's cover's ("jetson_cover"): "mesh" (the user's 3MF in
    cad/vendor/orin_case/, never in git) or "box" (its stand-in, jetson_case.cover_or_box). The masses don't change,
    their CoMs and inertias do."""
    out = {name: "step" if vendor_parts.load(name).from_step else "box" for name in P.VENDOR}
    out["jetson_cover"] = "mesh" if jetson_case.cover_or_box()[1] else "box"
    return out


def json_vendor_sources(path: Path = MASS_PROPS_PATH) -> dict[str, str] | None:
    """The vendor_sources the JSON at path was written with (an extra key hexapod.cad_props ignores); None if it is
    missing or doesn't record them."""
    path = Path(path)
    return json.loads(path.read_text()).get("vendor_sources") if path.exists() else None


def _sources_text(sources: dict[str, str] | None) -> str:
    if sources is None:
        return "unrecorded"
    names = {kind: [n for n, s in sources.items() if s == kind] for kind in ("step", "mesh", "box")}
    return (f"STEP: {', '.join(names['step']) or 'none'}; mesh: {', '.join(names['mesh']) or 'none'}; "
            f"box: {', '.join(names['box']) or 'none'}")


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
    theirs, ours = _numbers(committed), _numbers(properties())
    same = len(theirs) == len(ours) and all(math.isclose(a, b, rel_tol=_JSON_RTOL, abs_tol=1e-12)
                                            for a, b in zip(theirs, ours))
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


def shoulder_g() -> float:
    """The fitted shoulder link's mass, g: its inertial from its parts (so101.links, P.SHOULDER_INERTIAL)."""
    return next(l for l in so101.links() if l.name == "shoulder").inertial.mass / KG_PER_G


def markdown(props: CadMassProperties, report: dict[str, dict], sources: dict[str, str]) -> str:
    """The Markdown mass report: per link and total (props), the vendor sources it was built from, and the com_report
    table (report)."""
    leg_g = sum(i.mass for i in (props.coxa, props.femur, props.tibia)) / KG_PER_G
    stowed = arm_stowed()
    arm_g, base_g = stowed.mass / KG_PER_G, arm_base_inertial().mass / KG_PER_G
    shoulder = shoulder_g()
    ax, ay, az = (v / M_PER_MM for v in stowed.com)
    stow = ", ".join(f"{v:g}" for v in P.ARM_STOW_DEG)
    where = {"no_arm": f"battery at BATT_X {P.BATT_X:g}",
             "arm": f"SO-101 stowed (ARM_STOW_DEG {stow}): {arm_g:.0f} g at ({ax:.1f}, {ay:.1f}, {az:.1f}); battery "
                    f"at BATT_X {P.BATT_X:g}",
             "arm_battery_rearmost": f"arm stowed, battery at BATT_X_MIN {P.BATT_X_MIN:g}"}
    lines = [
        "# Mass report", "",
        f"Generated by `cad.mass_report` from `cad/params.py` (sha256 `{props.params_sha256[:12]}`). Printed parts "
        "at their effective density (a solid skin, walls on the sides and top and bottom layers on the flat faces in the "
        "print pose, infill inside), bought parts at their `VENDOR` "
        f"masses, and `MASS_WIRING_ALLOWANCE_G` ({P.MASS_WIRING_ALLOWANCE_G:g} g: wiring, fasteners, bearings) spread "
        "over the body's bounding box. Inertia about each link's CoM in its frame's axes.", "",
        f"Bought parts' solids and the Jetson case's cover ({_sources_text(sources)}): a vendor STEP or the user's "
        "case mesh where `cad/vendor/` has it (gitignored), else its datasheet box or stand-in.", "",
        "| Link | Mass (g) | CoM x, y, z (mm) | Ixx, Iyy, Izz (kg m^2) | Frame |",
        "|---|---|---|---|---|",
        _row("torso", props.torso, f"body, battery at BATT_X {P.BATT_X:g}"),
        _row("coxa (each leg)", props.coxa, "coxa link"),
        _row("femur (each leg)", props.femur, "femur link"),
        _row("tibia (each leg)", props.tibia, "tibia link"),
        _row("arm base (the pan turntable unit's fixed parts, pan STS3215)", props.arm_base, "body"), "",
        f"Each leg {leg_g:.1f} g, six legs {6 * leg_g:.1f} g, torso {props.torso.mass / KG_PER_G:.1f} g. "
        f"**Total {props.total_mass / KG_PER_G:.0f} g** without the arm. The arm adds {arm_g:.0f} g: its base "
        f"{base_g:.1f} g (above) and the SO-101's links {arm_g - base_g:.1f} g (the stock links as printed, "
        f"`STOCK_LINK_INERTIALS`, the shoulder's `SHOULDER_INERTIAL` from its parts ({shoulder:.1f} g: the new "
        "bracket, the stock holder, the "
        "STS3250, the turntable's turning parts, the bearings' inner rings and their fasteners), and the twin-jaw "
        "gripper links' `TWIN_INERTIALS`).", "",
        f"The gripper: {twin_jaw.gripper_mass_g():.1f} g (palm, jaws, claws, screws, pin stack) against the "
        f"{P.TWIN_MASS_TARGET_G:g} g of the Fin-Ray parts it replaces (spec G7) and {P.TWIN_FINRAY_SLICER_G:g} g for "
        "the Fin-Ray gripper on the same slicer rule (K6).", "",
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
