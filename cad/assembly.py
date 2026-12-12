"""The whole robot at a stance: the body (cad.body) with a leg (cad.leg) on each hip.

    python -m cad.assembly [--out DIR]    renders the robot at walk (iso, front, top, side), low and tall (iso)
                                          into DIR/renders (default cad/out)

Robot frame = the body frame (x forward, y left, z up, z = 0 at the femur axes); the ground is at z = -height of
the stance. Each leg's links sit at hip_location(leg) * cad.leg.link_locations(angles), the angles in the sim's
convention (coxa, femur, tibia) from the stance (cad.stances), each leg at its own coxa angle.

Placed parts: `label` is unique and usable as a STEP name (the body's labels as cad.body.body_solids gives them, the
arm base's as arm_base_parts gives them, "{LEG}_{part}" on the legs: LF_coxa_bracket, LF_sts3250, LF_femur,
LF_sts3215, LF_tibia, LF_foot_cap, and "arm_<link>_<label>" on the SO-101's turning links, the label
cad.arm.link_solids' (the mesh's name, a twin jaw's claw "gripper_claw")); `link` is "torso",
"{LEG}_{coxa|femur|tibia}" (the sim's joint names) or the SO-101's official link name; `kind` is "printed:<part>",
"vendor:<name>" or "so101:<mesh>".

The SO-101 stands at the stow (ARM_STOW_DEG, spec D5) in robot(), the renders and the assembly STEP: its links'
solids (cad.arm.link_solids: the official STEPs, the twin-jaw gripper's parts built from them (their claws among them),
the wrist camera and the rest pad), last (`arm_parts`). Without the files they are built from (cad.arm.steps_missing)
they are left out (`arm_note` says so) and the rest is built as before.
"""
from __future__ import annotations

import argparse
import copy
import functools
from dataclasses import dataclass
from pathlib import Path
from typing import Mapping, Sequence

from build123d import Compound, Location, Shape, Vector

import numpy as np

from cad import arm, body, leg, vendor_parts
from cad import params as P
from cad.parts import PART_COUNTS
from cad.stances import STANCES
from hexapod.config import LEG_NAMES


@dataclass(frozen=True)
class Placed:
    label: str
    solid: Shape          # body frame
    link: str             # "torso" | "{LEG}_{coxa|femur|tibia}" | an SO-101 link
    kind: str             # "printed:<part>" | "vendor:<name>" | "so101:<mesh>"


def leg_angles(stance: str, coxa_deg: float = 0.0) -> tuple[float, float, float]:
    """A leg's joint angles (sim convention, degrees) at the stance, its coxa at coxa_deg."""
    return STANCES[stance].sim_angles_deg(coxa_deg)


def link_location(leg_name: str, link: str, angles: Sequence[float]) -> Location:
    """A leg link's frame in the body frame."""
    return body.hip_location(leg_name) * leg.link_locations(angles)[link]


def foot_centre(leg_name: str, angles: Sequence[float]) -> Vector:
    """The leg's foot sphere centre in the body frame (its contact point is FOOT_R straight below)."""
    return (body.hip_location(leg_name) * Location(tuple(leg.foot_centre(angles)))).position


def _kind(label: str) -> str:
    if label in PART_COUNTS:
        return f"printed:{label}"
    if label in P.VENDOR:
        return f"vendor:{label}"
    raise ValueError(f"{label}: neither a printed part nor a bought one")


def leg_parts(leg_name: str, angles: Sequence[float]) -> list[Placed]:
    """One leg's solids at these joint angles, in the body frame."""
    locs = leg.link_locations(angles)
    hip = body.hip_location(leg_name)
    return [Placed(f"{leg_name}_{label}", solid.moved(hip * locs[link]), f"{leg_name}_{link}", _kind(label))
            for link, items in leg.link_solids().items() for label, solid in items]


def arm_base_parts() -> list[Placed]:
    """The SO-101's base on the arm pad (spec D2, link "torso"): the pan turntable unit's fixed side (the 2026-12-10
    arm turntable spec 5.11), in cad.arm.BASE_LABELS' order. The housing and the servo's carrier, the horn adapter, the
    lower disc and the A-nut keeper (cad.turntable.FIXED_COUPLING) are built in the arm frame and placed by
    cad.arm.pan_output(); the pan STS3215 ("arm_pan_servo") at cad.turntable.servo_location(); both bearings' outer
    rings ("vendor:6808") at cad.turntable.bearing_locations(). The parts that turn inside the unit
    (cad.turntable.TURNING_PARTS) are the shoulder link's, as the arm's turning links aren't placed here
    (cad.arm.link_solids)."""
    from cad import turntable
    from cad.parts import arm_pan_carrier, arm_pan_housing
    out = arm.pan_output()
    _, outer = turntable.bearing_rings()
    lower, upper = turntable.bearing_locations()
    servo = vendor_parts.load("sts3215").solid.moved(turntable.servo_location())
    return [Placed("arm_pan_housing", arm_pan_housing.build().solid.moved(out), "torso", "printed:arm_pan_housing"),
            Placed("arm_pan_carrier", arm_pan_carrier.build().solid.moved(out), "torso", "printed:arm_pan_carrier"),
            Placed("arm_pan_servo", servo, "torso", "vendor:sts3215"),
            Placed("arm_pan_bearing_lower_outer", outer.moved(lower), "torso", "vendor:6808"),
            Placed("arm_pan_bearing_upper_outer", outer.moved(upper), "torso", "vendor:6808"),
            Placed("arm_pan_horn_adapter", turntable.part_solid("arm_pan_horn_adapter").moved(out), "torso",
                   "printed:arm_pan_horn_adapter"),
            # a copy of its own: the upper disc on the shoulder is the same solid, and the assembly STEP gives one
            # solid one product, so it would take one of their two names
            Placed("arm_pan_disc_lower", copy.deepcopy(turntable.part_solid("arm_pan_disc_lower")).moved(out),
                   "torso", "printed:arm_pan_disc"),
            Placed("arm_pan_nut_keeper", turntable.part_solid("arm_pan_nut_keeper").moved(out), "torso",
                   "printed:arm_pan_nut_keeper")]


@functools.cache
def _arm_parts() -> tuple[Placed, ...]:
    if arm.steps_missing():
        return ()
    locs = arm.link_locations(np.radians(P.ARM_STOW_DEG))
    return tuple(Placed(f"arm_{link}_{label}", s.moved(locs[link]), link, f"so101:{arm.label_mesh(link, label)}")
                 for link, items in arm.link_solids().items() for label, s in items)


def arm_parts() -> list[Placed]:
    """The SO-101's turning links at the stow (ARM_STOW_DEG, spec D5): each solid (cad.arm.link_solids) where the
    shared FK puts its link (cad.arm.link_locations), "arm_<link>_<label>", link the official one, kind "so101:<mesh>"
    (cad.arm.label_mesh: a mesh placed twice keeps its mesh's name); none without the files they are built from
    (arm_note)."""
    return list(_arm_parts())


def arm_note() -> str:
    """'' with every file the SO-101's solids are built from here (cad.arm.steps_missing: the official STEPs, the
    wrist camera's STLs), else that the arm is left out of the robot and why."""
    missing = arm.steps_missing()
    return f"the SO-101's links are left out of the robot: {missing}" if missing else ""


@functools.cache
def _torso(battery_x: float | None) -> tuple[Placed, ...]:
    return tuple([Placed(label, solid, "torso", kind) for label, solid, kind in body.body_solids(battery_x)]
                 + arm_base_parts())


def torso(battery_x: float | None = None) -> list[Placed]:
    """The body's solids (link "torso"), the battery at battery_x (default BATT_X), then the arm's base
    (arm_base_parts)."""
    return list(_torso(battery_x))


def robot(stance: str = "walk", coxa_deg: Mapping[str, float] | None = None,
          battery_x: float | None = None) -> list[Placed]:
    """The body's solids (battery at battery_x, default BATT_X), the six legs at the stance, each leg's coxa at
    coxa_deg[leg] (default 0), then the SO-101 at the stow (arm_parts; none without its files: arm_note)."""
    coxa_deg = dict(coxa_deg or {})
    unknown = set(coxa_deg) - set(LEG_NAMES)
    if unknown:
        raise ValueError(f"no such legs: {sorted(unknown)}")
    out = torso(battery_x)
    for n in LEG_NAMES:
        out += leg_parts(n, leg_angles(stance, coxa_deg.get(n, 0.0)))
    return out + arm_parts()


def assembly_compound(stance: str = "walk") -> Compound:
    """The robot at the stance as a compound for STEP (cad.build): each child a one-part assembly carrying the Placed
    label (the instance's STEP name), holding the placed solid labelled with its part's name (the printed part or the
    VENDOR key: the STEP product). Copies placed from one solid (six servo pads, twelve STS3215s) share one product in
    the STEP, which takes one name, so the instance names live a level up."""
    children = []
    for p in robot(stance):
        solid = p.solid.moved(Location())          # a copy: the body's cached part solids keep their own labels
        solid.label = p.kind.split(":", 1)[1]
        children.append(Compound(children=[solid], label=p.label))
    return Compound(children=children, label=f"hexapod_{stance}")


# --- renders ---

RENDERS = (("walk", "iso"), ("walk", "front"), ("walk", "top"), ("walk", "side"), ("low", "iso"), ("tall", "iso"))
_VIEWS = {"iso": "iso", "top": "top", "front": "side", "side": "front"}   # cad.render's views are named for a leg
                                                                          # (x outward): the robot's front is seen
                                                                          # along -x, its side along +y
_ZOOM = 1.35      # the robot fills the frame (not a part dimension)
_ARM_RGBA = (0.95, 0.6, 0.15, 1.0)       # the SO-101's printed links in the renders; its servos as the body's


def _colour(p: Placed) -> tuple[float, float, float, float]:
    if p.kind.startswith("so101:"):
        return body.colour("vendor:sts3215") if p.kind.startswith("so101:sts3215") else _ARM_RGBA
    return body.colour(p.kind) if p.link == "torso" else leg.colour(p.label.split("_", 1)[1])


def render(out_dir: Path, views: Sequence[tuple[str, str]] = RENDERS) -> list[Path]:
    """out_dir/robot_<stance>_<view>.png per (stance, view): iso, top, front (from ahead of the robot, along -x) or
    side (its right side, along +y); body colours as cad.body's renders, legs as cad.leg's, the SO-101 stowed (none
    without its files: arm_note)."""
    from cad.render import render_png                                  # mujoco only when rendering
    paths = []
    for stance, view in views:
        items = [(p.solid, _colour(p)) for p in robot(stance)]
        paths.append(render_png(items, Path(out_dir) / f"robot_{stance}_{view}.png", view=_VIEWS[view],
                                size=(1200, 900), zoom=_ZOOM))
    return paths


def main(argv: Sequence[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m cad.assembly")
    ap.add_argument("--out", type=Path, default=Path(__file__).parent / "out")
    args = ap.parse_args(argv)
    for p in render(args.out / "renders"):
        print(p)
    if arm_note():
        print(arm_note())
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
