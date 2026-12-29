"""The SO-101's stock printed links at the user's print settings (2026-12-28): the upper arm, the lower arm (with the
wrist servo's holder) and the wrist, in ARM_MATERIAL at PRINT_SETTINGS["arm_link"], 3 walls and 20 % infill.

Their shapes are the official STEPs', printed as the SO-101's own guide says but for the material and those settings.
The official model's masses are for another print, so each link's inertial is built here from its parts, as
cad.turntable.shoulder_inertial builds the shoulder's: P.STOCK_LINK_INERTIALS, which cad.so101.links() carries.

`python -m cad.stock_links` prints STOCK_LINK_INERTIALS as measured, and each part's mass."""
from __future__ import annotations

import functools
import sys

from build123d import Location

from cad import arm, so101
from cad import params as P
from cad.part import BuiltPart, effective_density

LINK_PARTS = {                 # a link of the official model -> its stock printed parts' meshes
    "upper_arm": ("upper_arm_so101_v1",),
    "lower_arm": ("under_arm_so101_v1", "motor_holder_so101_wrist_v1"),
    "wrist": ("wrist_roll_pitch_so101_v2",)}


@functools.cache
def part(mesh: str) -> BuiltPart:
    """A stock printed part, its STEP's solid (its mesh's frame) in ARM_MATERIAL at the "arm_link" class. Its print pose
    is taken as the STEP's own: the slicer rule (cad.part.effective_density) reads it only for which faces are top and
    bottom. Needs the official STEPs (FileNotFoundError naming them)."""
    arm._need_official_steps()
    solid = arm.step_solid(mesh)
    bb = solid.bounding_box()
    return BuiltPart(name=mesh, solid=solid, material=P.ARM_MATERIAL, print_class="arm_link",
                     print_location=Location((-bb.min.X, -bb.min.Y, -bb.min.Z)), datums={}, screws=[], nuts=0,
                     nut_pockets=[])


def link_inertials() -> dict:
    """{link: its inertial} (SI, the link's frame) for LINK_PARTS' links: each part at its printed density and the
    link's STS3215 (STS3215_MASS_G through its STEP), at their mesh poses. The few small screws aren't counted. The rest
    pad isn't either: cad.so101.links() adds it."""
    from cad.mass_report import combine, solid_inertial
    out = {}
    for link in so101.official_links():
        if link.name not in LINK_PARTS:
            continue
        items = []
        for m in (m for m in link.meshes if not m.collision):
            pose = arm.frame(m.pos, m.quat)
            if m.name in LINK_PARTS[link.name]:
                p = part(m.name)
                items.append(solid_inertial(p.solid.moved(pose), effective_density(p)))
            else:                                                    # the servo, with or without its horn: one STEP
                servo = arm.step_solid(m.name)
                items.append(solid_inertial(servo.moved(pose), P.STS3215_MASS_G * 1e-3 / (servo.volume * 1e-9)))
        out[link.name] = combine(items)
    return out


def main() -> int:
    from cad.turntable import inertial_text
    if arm.official_steps_missing():
        print(arm.official_steps_missing())
        return 1
    for name, i in link_inertials().items():
        print(f"{name}: {inertial_text(i)}")
    for mesh in (m for parts in LINK_PARTS.values() for m in parts):
        print(f"{mesh}: {effective_density(part(mesh)) * part(mesh).solid.volume * 1e-6:.1f} g")
    return 0


if __name__ == "__main__":
    sys.exit(main())
