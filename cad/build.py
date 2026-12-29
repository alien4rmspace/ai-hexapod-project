"""The CAD build (Task 17): every part, the checks, the STEP files to print, the mass report, the URDF, renders and the
bill of materials.

    python -m cad.build                  the whole build, about 5 min
    python -m cad.build --checks-only    stops after the checks: writes nothing but the URDF and MJCF the URDF
                                         row writes into cad/urdf (gitignored)

In order:
1. Every printed part (cad.parts.build_all; the part modules cache their builds for what follows) and, with the
   SO-101's official STEPs, the arm's parts (`arm_step_parts`): the twin-jaw gripper's four (the palm and two jaws, cut
   from those STEPs, and the claw, drawn from params), the rest pad and the shoulder bracket, cut from them too.
   Without those STEPs the gripper's part rows fail hard in step 3, so the build writes nothing.
2. The bought parts' status: each VENDOR part from its STEP in cad/vendor/ or, without it, its datasheet box, and
   the SO-101's meshes and STEPs (`so101_status`). A missing STEP that printed parts are trimmed to
   (vendor_parts.STEP_SHAPED_PRINTS, R47) gets a loud line naming the print STEPs that differ from the validated
   ones, here and again at the end.
3. cad.checks.run_all (about 4 min), every check of Tasks 4-16. --checks-only stops here (the URDF row has written
   cad/urdf). So does a failing hard check, with nothing else written: no STEP of a part that fails a check. A part
   that can't be built, or a check that raises, is a failing hard row too. The one hard row the build mends itself
   is the committed mass file's freshness (R5), which step 6 refreshes.
4. A STEP per printed part in its print pose (flat face on the bed), cad/out/step/<part>_x<count>.step with its
   count from PART_COUNTS (ARM_STEP_PARTS for the arm's STEP-built parts), the arm's parts in cad/out/step/arm
   (ARM_STEP_DIR, `is_arm_part`): the files to slice. A print STEP left from an older build is removed. Beside
   them, the magnet coupons and the turntable housing's fit test in cad/out/step/test and, with the user's case
   download (`jetson_case.verified`), the Jetson case's magnet cover, cad/out/step/jetson_case_cover_x1.3mf
   (`write_case_cover`; a 3MF: the case is a mesh).
5. The robot at the walk stance, cad/out/step/hexapod_walk.step: each placed solid an instance named by its label
   (LF_femur, coxa_servo_LF) holding its part (cad.assembly.assembly_compound), the SO-101 stowed (left out, with a
   line saying so, without its STEPs).
6. The mass report: cad/out/mass_report.md always, and the committed cad/out/mass_properties.json only when it is
   stale (params.py's hash) or its numbers differ from this CAD's with the vendor STEPs it was written with all here
   (R45, `mass_json_reason`): OCCT's last-digit noise between runs must not dirty git, nor a clone without the
   gitignored STEPs overwrite it. Its rows in the table are taken again afterwards.
7. Stiffness: the foot's deflection under the governing force (cad.stiffness, from the caches run_all filled).
8. The URDF and the MJCF, the SO-101 in them: run_all's URDF row wrote them into cad/urdf (cad.urdf.check), so the
   build lists them and doesn't write them twice.
9. Renders into cad/out/renders: the robot with the SO-101 stowed (cad.assembly.render; without its STEPs the arm is
   left out, as in step 5) and each printed part in its print pose. Then the sim's CAD visuals into
   cad/out/sim_visuals (cad.sim_visuals: what the MuJoCo sim draws), mujoco or not.
10. The BOM, rewritten into cad/README.md between BOM_START and BOM_END (`bom_markdown`).
Then the PASS/FAIL table (cad.checks.table), each failing hard check on a line of its own (its name or value names
the part), and the run time. The exit code is 1 if a hard check fails, else 0.
"""
from __future__ import annotations

import argparse
import importlib.util
import math
import time
from collections import Counter
from pathlib import Path
from typing import Mapping, Sequence

from build123d import GeomType, export_step
from OCP.BRepAdaptor import BRepAdaptor_Surface

from cad import (arm, assembly, checks, housing_coupon, jetson_case, magnet_coupon, mass_report, sim_visuals, so101,
                 stiffness, turntable, twin_jaw, urdf, vendor_parts, wrist_camera)
from cad import params as P
from cad.checks import CheckResult
from cad.part import BuiltPart, effective_density, print_bbox
from cad.parts import PART_COUNTS, body_top, build_all
from hexapod.cad_props import MASS_PROPS_PATH

OUT_DIR = Path(__file__).parent / "out"          # gitignored, but for mass_properties.json (MASS_PROPS_PATH)
README = Path(__file__).parent / "README.md"
BOM_START, BOM_END = "<!-- BOM:START -->", "<!-- BOM:END -->"
ASSEMBLY_STANCE = "walk"
_PRINT_STEPS = "*_x[0-9]*.step"                  # the print STEPs' names, <part>_x<count>.step
ARM_STEP_DIR = "arm"                             # the arm's print STEPs go in this subfolder of the step folder
_ARM_PREFIXES = ("arm_", "gripper_", "wrist_cam")   # a part whose name starts so is the arm's
ARM_STEP_PARTS: dict[str, int] = {name: (sum(len(poses) for poses in P.TWIN_CLAW_POSES.values())
                                         if name == twin_jaw.CLAW else 1)
                                  for name in (*so101.TWIN_MESHES, *so101.REST_MESHES, so101.SHOULDER_BRACKET)}
"""The arm's printed parts, with the copies printed per robot: the twin-jaw gripper's palm and two jaws (cut from the
SO-101's official STEPs), its claw (drawn from params, one print per jaw: P.TWIN_CLAW_POSES, so two), the rest pad
(cut from the STEPs; one print of its two pads) and the turntable's shoulder bracket (cut from the stock bracket's
STEP, the hub's flange under it: cad.parts.arm_shoulder_bracket). Out of PART_COUNTS, so build_all works on a fresh
clone (twin-jaw plan D1; turntable Review Focus 3); arm_step_parts builds them when the STEPs are here."""
CLAW_SCREW_PARTS = tuple(P.TWIN_CLAW_POSES)     # the jaws that carry the claws: their screws (BuiltPart.screws)
                                                 # are the claws' (twin_jaw.claw_screw_length), on a row of their own
                                                 # (P.CLAW_SCREWS)
PIN_PART = "gripper_palm"                        # carries jaw B's pin: its pin bolt and nyloc are the pin's own BOM
                                                 # rows (pin_hardware); its other nuts, the camera bosses', are hex nuts
CAMERA = "gemini_336"                            # the wrist camera's VENDOR key: cad.wrist_camera reads its STEP
_RGBA = {"PETG": (0.75, 0.75, 0.8, 1.0), "ASA": (0.85, 0.85, 0.82, 1.0), "TPU": (0.25, 0.25, 0.28, 1.0)}   # print-pose renders
_SEAT_TOL = 1e-6     # mm: a cylinder this close to the 623 seat's radius is one (not a part dimension)
_SPAN_TOL = 1e-3     # mm: a seat's face pieces whose axial spans meet within this are one seat (not a dimension)


def is_arm_part(name: str) -> bool:
    """The part belongs to the arm (its print STEP goes in ARM_STEP_DIR), not the hexapod's body or legs."""
    return name.startswith(_ARM_PREFIXES)


def part_count(name: str) -> int:
    """The copies of a printed part per robot: PART_COUNTS', or ARM_STEP_PARTS' for the arm's STEP-built parts."""
    return PART_COUNTS[name] if name in PART_COUNTS else ARM_STEP_PARTS[name]


def print_step_name(name: str) -> str:
    """The part's print STEP, relative to the step folder: <part>_x<count>.step, in ARM_STEP_DIR for the arm's."""
    file = f"{name}_x{part_count(name)}.step"
    return f"{ARM_STEP_DIR}/{file}" if is_arm_part(name) else file


def arm_step_parts() -> dict[str, BuiltPart]:
    """ARM_STEP_PARTS built (each module caches its build), or none without the official SO-101 STEPs they are cut
    from (so101.official_steps_present): then the checks fail the gripper's part rows (checks.gripper_part_rows), so
    the build writes nothing, the README's BOM included."""
    if not so101.official_steps_present():
        return {}
    return {name: importlib.import_module(f"cad.parts.{name}").build() for name in ARM_STEP_PARTS}


# --- the bill of materials ---

def pin_hardware() -> dict[str, int]:
    """Jaw B's pin's hardware (twin_jaw.pin_stack; twin-jaw ruling R9), on BOM rows of its own: one M3 bolt of
    twin_jaw.pin_bolt_length() mm, one nyloc nut, and a washer each side of jaw B's hub."""
    return {"bolt": 1, "nyloc": 1, "washers": sum(k.endswith("washer") for k in twin_jaw.pin_stack())}


def plain_fasteners(name: str, part: BuiltPart) -> tuple[list[int], int]:
    """The part's socket screws by length and hex nuts for the BOM's general rows: BuiltPart.screws, and .nuts with
    .loose_nuts, less those on rows of their own: the claws' screws (CLAW_SCREW_PARTS) and jaw B's pin bolt and nyloc
    (PIN_PART, pin_hardware)."""
    screws = list(part.screws)
    nuts = part.nuts + part.loose_nuts
    if name in CLAW_SCREW_PARTS:
        return [], nuts
    if name == PIN_PART:
        pin, bolt = pin_hardware(), twin_jaw.pin_bolt_length()
        if screws.count(bolt) < pin["bolt"] or part.nuts < pin["nyloc"]:
            raise ValueError(f"{name} lists {part.screws} and {part.nuts} nuts: no M3 x {bolt} pin bolt and nyloc")
        for _ in range(pin["bolt"]):
            screws.remove(bolt)
        return screws, nuts - pin["nyloc"]
    return screws, nuts


def fastener_bom(parts: Mapping[str, BuiltPart]) -> tuple[Counter[int], int]:
    """The robot's M3 socket screws by length and its M3 hex nuts: each part's own (plain_fasteners: BuiltPart.screws,
    .nuts but the claws' screws and jaw B's pin, which have rows of their own) times its count (part_count). The
    servos' supplied horn and case screws aren't in any part's list."""
    screws: Counter[int] = Counter()
    nuts = 0
    for name, part in parts.items():
        k = part_count(name)
        own, n_nuts = plain_fasteners(name, part)
        for n in own:
            screws[n] += k
        nuts += n_nuts * k
    return screws, nuts


def countersunk_bom(parts: Mapping[str, BuiltPart]) -> Counter[int]:
    """The robot's M3 countersunk (ISO 10642) screws by length: each part's own (BuiltPart.countersunk) times its count
    (part_count)."""
    screws: Counter[int] = Counter()
    for name, part in parts.items():
        for n in part.countersunk:
            screws[n] += part_count(name)
    return screws


def claw_screw(parts: Mapping[str, BuiltPart]) -> int:
    """The claws' screw length: the jaws' (CLAW_SCREW_PARTS) screws, which must be P.CLAW_SCREWS of one length, so the
    claws' row's count (P.CLAW_SCREWS) is what the parts hold."""
    listed = [n for name in CLAW_SCREW_PARTS for n in parts[name].screws]
    if len(listed) != P.CLAW_SCREWS or len(set(listed)) != 1:
        raise ValueError(f"the jaws list {listed}, not CLAW_SCREWS ({P.CLAW_SCREWS}) screws of one length")
    return listed[0]


def printed_mass_g(name: str, part: BuiltPart) -> float:
    """A printed part's mass, g: the twin gripper's committed P.TWIN_PART_MASSES_G, else its solid at its printed
    density (cad.part.effective_density)."""
    if name in P.TWIN_PART_MASSES_G:
        return P.TWIN_PART_MASSES_G[name]
    return mass_report.solid_inertial(part.solid, effective_density(part)).mass / mass_report.KG_PER_G


def washer_count(parts: Mapping[str, BuiltPart]) -> int:
    """The robot's M3 washers under its screws' heads: each part's own (BuiltPart.washers) times its count
    (part_count). Jaw B's pin's two are on a row of their own (pin_hardware)."""
    return sum(part.washers * part_count(name) for name, part in parts.items())


def insert_count(parts: Mapping[str, BuiltPart]) -> int:
    """The robot's M3 heat-set inserts: each part's own (BuiltPart.inserts) times its count (part_count)."""
    return sum(part.inserts * part_count(name) for name, part in parts.items())


def arm_mount_nuts() -> int:
    """The arm mount's nuts: one in a pocket under each of the top plate's arm-pad holes (body_top counts them among
    its nuts). The pan turntable housing's flange screws go into them."""
    return len(body_top.arm_holes()) * PART_COUNTS["body_top"]


def _screws_text(lengths: Sequence[int]) -> str:
    """Socket screws by length, "2 M3 x 16" (and "and" between lengths)."""
    by_len = sorted(Counter(lengths).items())
    return " and ".join(f"{k} M3 x {n}" for n, k in by_len)


def turntable_fastener_text(parts: Mapping[str, BuiltPart]) -> str:
    """The pan turntable unit's screws and nuts, where each goes (cad.pan_coupling's assembly order; cad/README.md's
    steps), from the parts' own lists (BuiltPart.screws, .nuts, .loose_nuts): the carrier's screws up into the
    housing's nuts; the hub's bolts up into the new shoulder bracket's nuts; and the coupling's, the spacer's A' screws
    into the hub's A' nuts, its B/B' bolts with a B' and a B nut each (its loose nuts), and the horn adapter's A screws
    into the A nuts in the nut keeper. The pan servo's own horn and case screws are named, not counted."""
    from cad.parts import arm_pan_spacer
    carrier, housing = parts["arm_pan_carrier"], parts["arm_pan_housing"]
    hub, bracket = parts["arm_pan_hub"], parts[so101.SHOULDER_BRACKET]
    spacer, adapter, keeper = parts["arm_pan_spacer"], parts["arm_pan_horn_adapter"], parts["arm_pan_nut_keeper"]
    a_prime, bolt = arm_pan_spacer.a_screw(), arm_pan_spacer.bolt_screw()
    n_a, n_b = len(arm_pan_spacer.a_axes()), len(arm_pan_spacer.b_axes())
    return (f"Pan turntable unit (its steps: [The pan turntable unit](#the-pan-turntable-unit)): `arm_pan_carrier`'s "
            f"{_screws_text(carrier.screws)} up through its lugs into `arm_pan_housing`'s {housing.nuts} nuts; "
            f"`arm_pan_hub`'s {_screws_text(hub.screws)} up through its web into `{so101.SHOULDER_BRACKET}`'s "
            f"{bracket.nuts} nuts. The coupling's: `arm_pan_spacer`'s {n_a} M3 x {a_prime} (the A' screws) up into "
            f"`arm_pan_hub`'s {hub.nuts} A' nuts, and its {n_b} M3 x {bolt} (the B/B' bolts) down through the upper "
            f"`arm_pan_disc`, the spacer and the lower disc, a B' nut and a B nut on each ({spacer.loose_nuts} of the "
            f"hex nuts); `arm_pan_horn_adapter`'s {_screws_text(adapter.screws)} (the A screws) up into the "
            f"{keeper.loose_nuts} A nuts held in `arm_pan_nut_keeper`. The pan servo's horn goes on "
            "`arm_pan_horn_adapter` with its own screws, its centre screw left out, and the servo hangs in "
            "`arm_pan_carrier` by its far pair of top case screws.")


def bearing_seats(part: BuiltPart) -> int:
    """How many 623 seats the part's solid has: its cylindrical faces of the seat's bore ((BRG_OD + FIT_PRESS) / 2),
    one seat per axis line and axial span, however OCCT splits a seat's face (its seam, a teardrop roof)."""
    r = (P.BRG_OD + P.FIT_PRESS) / 2
    spans: dict[tuple, list[list[float]]] = {}
    for f in part.solid.faces():
        if f.geom_type != GeomType.CYLINDER:
            continue
        s = BRepAdaptor_Surface(f.wrapped)
        cyl = s.Cylinder()
        if abs(cyl.Radius() - r) > _SEAT_TOL:
            continue
        ax = cyl.Axis()
        d = [ax.Direction().X(), ax.Direction().Y(), ax.Direction().Z()]
        p = [ax.Location().X(), ax.Location().Y(), ax.Location().Z()]
        sign = -1.0 if next(c for c in d if abs(c) > 1e-9) < 0 else 1.0     # one direction per line (1e-9: not a dim)
        n = [sign * c for c in d]
        along = sum(a * b for a, b in zip(p, n))
        foot = tuple(round(a - along * b, 3) for a, b in zip(p, n))
        t = sorted(along + sign * v for v in (s.FirstVParameter(), s.LastVParameter()))
        spans.setdefault((tuple(round(c, 6) for c in n), foot), []).append(t)
    count = 0
    for pieces in spans.values():
        end = None
        for t0, t1 in sorted(pieces):
            if end is None or t0 > end + _SPAN_TOL:
                count += 1
                end = t1
            else:
                end = max(end, t1)
    return count


def vendor_status() -> dict[str, str]:
    """Per VENDOR part, what this build models it with: its STEP from cad/vendor/, or its datasheet box (and the STEP
    it waits for, if one is named). The wrist camera (CAMERA) is Orbbec's STEP, which cad.wrist_camera reads (its
    VENDOR file is "", R1), or what's missing and how to get it."""
    out = {}
    for name, spec in P.VENDOR.items():
        if name == CAMERA:
            out[name] = ("Orbbec STEP (`cad.wrist_camera`)" if wrist_camera.verified() else
                         f"cad/vendor/gemini_336.step is missing or isn't Orbbec's file: {wrist_camera.FETCH}")
        elif vendor_parts.load(name).from_step:
            out[name] = f"STEP {spec.file}"
        elif spec.file:
            out[name] = f"datasheet box: {spec.file} isn't in cad/vendor/"
        else:
            out[name] = "datasheet box: no STEP"
    return out


def so101_status() -> str:
    """What this build models the SO-101 with (its committed XML always gives the links, joints and inertials): its
    meshes (the URDF's visuals, cad.urdf: the official ones and the twin-jaw gripper's, its parts and claws)
    or its collision boxes in their place, and its STEPs (the arm's checks, the robot's STEP and renders, cad.arm),
    each with what is missing and how to get it: the official files from the fetch, the twin gripper's STLs from
    so101.TWIN_FETCH (so101.assets_missing, arm.steps_missing). With every mesh here it names them: the official ones, the twin-jaw
    gripper's with its claws, the wrist camera's and the rest pad's."""
    no_meshes = so101.assets_missing()
    meshes = (f"collision boxes in the URDF: {no_meshes}" if no_meshes else
              "official meshes, the twin-jaw gripper's with its claws, the wrist camera's and the rest pad's "
              "in the URDF")
    missing = arm.steps_missing()
    return f"{meshes}; " + (f"STEPs: {missing}" if missing else "official STEPs in the checks, STEP and renders")


def _used_in(per_part: Mapping[str, int]) -> str:
    return ", ".join(f"{name} {k}" for name, k in per_part.items() if k)


def arm_servo_parts() -> Counter[str]:
    """The arm's servos the CAD doesn't place, by VENDOR key: the shoulder lift (P.ARM_LIFT_SERVO) and the elbow, wrist
    flex, wrist roll and gripper (STS3215). The pan servo is placed, in the pan turntable unit, and counted with the
    placed ones."""
    return Counter({P.ARM_LIFT_SERVO: 1}) + Counter({"sts3215": 4})


def arm_unplaced_parts() -> Counter[str]:
    """The arm's bought parts the CAD doesn't place, by VENDOR key: its five servos but the pan (arm_servo_parts) and
    the wrist camera (CAMERA), which the SO-101's gripper link carries on `wrist_cam_bracket`."""
    return arm_servo_parts() + Counter({CAMERA: 1})


def bom_markdown(parts: Mapping[str, BuiltPart]) -> str:
    """The README's BOM block, from parts (build_all's and arm_step_parts': without the arm's STEP-built parts it
    raises FileNotFoundError naming them and the fetch, so the README never depends on a fresh clone's files):
    - the printed parts (count, material, print settings, print-pose size, mass each, STEP; the twin gripper's masses
      P.TWIN_PART_MASSES_G; the claw's count is its two prints), the rest pad's two pads and bond and the coupling's
      one disc part printed twice on lines under them, then the claw gripper's print note (no table of its own: its
      row is the printed parts'), the gripper's total against P.TWIN_FINRAY_SLICER_G and P.TWIN_MASS_TARGET_G, and the
      filament;
    - the M3 screws by length and the hex nuts with the parts they go in (fastener_bom), and the washers (washer_count
      and jaw B's pin's two, one row) and heat-set inserts when a part has any (insert_count); the claws' screws
      (P.CLAW_SCREWS) and jaw B's pin (pin_hardware) on rows of their own; the arm mount's nuts, the pan turntable
      unit's screws and nuts (turntable_fastener_text) and the camera bracket's screws on lines of their own;
    - the 623 bearings (bearing_seats), and a line pointing to the turntable's 6808s among the bought parts;
    - the bought parts as the robot places them (cad.assembly.robot: the pan servo and the 6808s, one per bearing by
      its outer ring, in the turntable unit) plus the arm's parts it doesn't place (arm_unplaced_parts: five servos,
      bought as 12 V parts, and the wrist camera), the camera's USB cable (an estimate: the route's length,
      wrist_camera.cable_length_mm, the right-angle plug of ruling P14), and the SO-101 arm (so101_status), its stock
      base and shoulder bracket unused, whose mass is the links with their five servos (the stock links as
      printed, P.STOCK_LINK_INERTIALS, and the shoulder's, P.SHOULDER_INERTIAL, from its parts: the new bracket, the
      stock holder, the STS3250 and the turntable's turning half with the 6808s' inner rings), the twin gripper, the
      camera on its bracket and the rest pad, so a reader adding up the BOM is told not to count those twice (the
      printed rows, the camera's and the inner rings' share of the 6808 row), and that the pan servo's mass still
      counts."""
    absent = [name for name in ARM_STEP_PARTS if name not in parts]
    if absent:
        raise FileNotFoundError(f"the BOM needs the arm's parts cut from the official STEPs ({', '.join(absent)}): "
                                f"{arm.official_steps_missing() or arm.FETCH}")
    lines = ["<!-- Written by `python -m cad.build` from the CAD: edits between the BOM markers are overwritten. -->",
             "", "### Printed parts", "",
             f"Each STEP in `cad/out/step/` holds one part in its print pose: slice it as it lies. The arm's are in "
             f"`cad/out/step/{ARM_STEP_DIR}/`.", "",
             "| Part | Count | Material | Print settings | Size as printed (mm) | Mass each (g) | STEP |",
             "|---|---|---|---|---|---|---|"]
    grams: Counter[str] = Counter()
    for name, part in parts.items():
        k, (walls, infill) = part_count(name), P.PRINT_SETTINGS[part.print_class]
        bb = print_bbox(part)
        g = printed_mass_g(name, part)
        grams[part.material] += k * g
        lines.append(f"| {name} | {k} | {part.material} | {walls} walls, {infill:.0%} infill | "
                     f"{bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f} | {g:.1f} | `{print_step_name(name)}` |")
    rest = so101.REST_MESHES[0]
    claw, claws = twin_jaw.CLAW, part_count(twin_jaw.CLAW)
    cut = [n for n in ARM_STEP_PARTS if n != claw]            # the parts cut from the official STEPs
    lines += ["", ", ".join(f"`{n}`" for n in cut[:-1]) + f" and `{cut[-1]}` are cut from the SO-101's official STEPs "
              f"({arm.FETCH}): the build makes them, and this BOM, only with those. `{claw}` is drawn from params "
              "(`cad.claw`), so it needs none. The gripper's masses are `TWIN_PART_MASSES_G`.", "",
              f"`{rest}` is one print of its {len(parts[rest].solid.solids())} pads, one per cheek of "
              f"`{P.ARM_REST_LINK}` (its mass is the pair's): bond them to the cheeks with `ARM_REST_PAD_BOND`, "
              f"{P.ARM_REST_PAD_BOND}.", "",
              f"`arm_pan_disc` x {part_count('arm_pan_disc')}: one part for both of the pan coupling's flexure discs, "
              "the lower and the upper.", "",
              "Jetson case cover (not a part of the table: its mesh is the case download's, never committed): print "
              f"`cad/out/step/{jetson_case.OUT_NAME}`, which the build writes beside the STEPs from the case download "
              f"in `cad/vendor/orin_case/`, in ASA, {P.CASE_COVER_MASS_G:g} g without its magnets. The case's base "
              "isn't printed."]

    ours = [n for n in so101.TWIN_MESHES if n != claw]          # the palm and the two jaws
    palm, *jaws = ours
    mine = (f"`{palm}` is {parts[palm].material}, " + " and ".join(f"`{n}`" for n in jaws)
            + f" {parts[jaws[0]].material}")
    lines += ["", "### Claw gripper (our own TPU claws)", "",      # its print row is the printed parts' table's, once
              f"`{claw}` is printed twice, one claw per jaw, in TPU 95A lying on its side with no supports: slice "
              f"`cad/out/step/{print_step_name(claw)}` as it lies. Our {mine}.", "",
              f"The twin-jaw gripper comes to {twin_jaw.gripper_mass_g():.1f} g (`twin_jaw.gripper_mass_g`: the palm, "
              f"the two jaws, the {claws} claws, {P.CLAW_SCREWS} M3 x {claw_screw(parts)} and jaw B's pin; not its "
              f"servo), against {P.TWIN_FINRAY_SLICER_G:g} g for the Fin-Ray gripper it replaces on the same slicer "
              f"rule (`TWIN_FINRAY_SLICER_G`) and the {P.TWIN_MASS_TARGET_G:.1f} g of the Fin-Ray parts it replaces "
              "(`TWIN_MASS_TARGET_G`).", "",
              "Filament for one robot, from the mass model: " + ", ".join(f"{g:.0f} g of {m}" for m, g in grams.items())
              + "; add some for brims and purging.", ""]

    screws, nuts = fastener_bom(parts)
    pad_nuts = arm_mount_nuts()
    plain = {name: plain_fasteners(name, part) for name, part in parts.items()}
    by_len = {n: {name: own.count(n) * part_count(name) for name, (own, _) in plain.items()} for n in screws}
    nut_in = {name: k * part_count(name) for name, (_, k) in plain.items()}
    washer_in = {name: part.washers * part_count(name) for name, part in parts.items()}
    insert_in = {name: part.inserts * part_count(name) for name, part in parts.items()}
    pin, bolt, claw_len = pin_hardware(), twin_jaw.pin_bolt_length(), claw_screw(parts)
    rows = [(n, f"| M3 x {n} | {screws[n]} | {_used_in(by_len[n])} |") for n in screws]
    csk = countersunk_bom(parts)
    rows += [(n, f"| M3 x {n} countersunk (ISO 10642) | {k} | "
                 f"{_used_in({name: part.countersunk.count(n) * part_count(name) for name, part in parts.items()})} |")
             for n, k in csk.items()]
    rows += [(claw_len, f"| M3 x {claw_len} | {P.CLAW_SCREWS} | twin gripper: its claws, through the jaws' near ears into "
                    "the far ears' tapped bores (no nuts) |"),
             (bolt, f"| M3 x {bolt} (jaw B's pin) | {pin['bolt']} | {PIN_PART}: the gripper's pin, through its two "
                    "bosses and jaw B's hub into the nyloc |")]
    from cad.parts import gripper_palm, wrist_cam_bracket
    cam, boss = wrist_cam_bracket.camera_screw(), gripper_palm.camera_boss_screw()
    lines += ["### Fasteners", "",
              f"M3 only: socket head cap screws (ISO 4762, {P.M3_HEAD_D:g} mm head) and hex nuts (ISO 4032, "
              f"{P.M3_NUT_H:g} mm), plain washers (ISO 7089), countersunk screws (ISO 10642) and heat-set inserts where "
              f"listed, and for the gripper's pin a nyloc nut ({P.M3_NYLOC_H:g} mm). Lengths are the stocked ones "
              "(`M3_LENGTHS`) that span each "
              "joint.", "",
              "| Item | Count | Goes in |", "|---|---|---|"]
    lines += [row for _, row in sorted(rows, key=lambda r: r[0])]
    lines.append(f"| M3 hex nut | {nuts} | {_used_in(nut_in)} |")
    lines.append(f"| M3 washer (ISO 7089) | {washer_count(parts) + pin['washers']} | "
                 f"{_used_in({**washer_in, PIN_PART: washer_in[PIN_PART] + pin['washers']})} |")
    if insert_count(parts):
        lines.append(f"| M3 heat-set insert, OD {P.HEAT_SET_INSERT_OD:g} x {P.HEAT_SET_INSERT_L:g} mm | "
                     f"{insert_count(parts)} | {_used_in(insert_in)} |")    # the OD the femur's hole is sized for
    lines += [f"| M3 nyloc nut (ISO 10511) | {pin['nyloc']} | {PIN_PART}: the gripper's pin |",
              f"| {P.MAGNET_D:g} x {P.MAGNET_T:g} mm N52 disc magnet | {2 * P.CASE_MAGNETS} | deck {P.CASE_MAGNETS} "
              f"(glued, {P.MAGNET_T - P.CASE_DECK_POCKET[1]:g} mm proud), Jetson case cover {P.CASE_MAGNETS} (glued "
              "at assembly) |", "",
              f"`{PIN_PART}`'s {pin['washers']} washers are the gripper's pin's, one each side of jaw B's hub.", "",
              f"Arm mount: {pad_nuts} of those nuts sit in the pockets under the top plate's arm pad (`body_top`), for "
              f"`arm_pan_housing`'s {len(parts['arm_pan_housing'].screws)} flange screws down through its flange "
              "into them.", "",
              turntable_fastener_text(parts), "",
              f"`wrist_cam_bracket`: {len(P.CAMERA_BACK_HOLES)} M3 x {cam} into the camera's back holes, "
              f"{len(P.CAMERA_BOSSES)} M3 x {boss} down into the nuts in `{PIN_PART}`'s bosses ({len(P.CAMERA_BOSSES)} "
              "of the hex nuts).", "",
              "Not listed: the servos' own horn and case screws (they come with the servos), the bus leads, zip ties, "
              "wiring, a threadlocker for plastics (Loctite 425), two-part epoxy for the magnets, double-sided foam "
              "tape for the diode box, the kit's optional 1 mm foam pad.", ""]

    placed = Counter(p.kind.split(":", 1)[1] for p in assembly.robot() if p.kind.startswith("vendor:"))
    pan = Counter(p.kind.split(":", 1)[1] for p in assembly.arm_base_parts() if p.kind.startswith("vendor:"))
    seats = {name: bearing_seats(part) * part_count(name) for name, part in parts.items()}
    lines += ["### Bearings", "", "| Item | Count | Goes in |", "|---|---|---|",
              f"| 623 ball bearing ({P.BRG_ID:g} x {P.BRG_OD:g} x {P.BRG_W:g}) | {sum(seats.values())} | "
              f"{_used_in(seats)} |", "",
              f"The pan turntable's {pan['6808']} 6808-2RS bearings ({' x '.join(f'{v:g}' for v in P.BEARING_6808)} "
              "mm) are in the bought parts below (`6808`): pressed into `arm_pan_housing`, `arm_pan_hub` pressed up "
              "through them.",
              ""]
    status = vendor_status()
    links_g = sum(link.inertial.mass for link in so101.links() if link.parent is not None) / mass_report.KG_PER_G

    unplaced = arm_unplaced_parts()
    in_arm = {name: pan[name] + unplaced[name] for name in P.VENDOR}
    arm_use = {"sts3215": "shoulder_pan in the pan turntable unit, elbow_flex, wrist_flex, wrist_roll, gripper",
               P.ARM_LIFT_SERVO: "shoulder_lift", CAMERA: "the wrist camera, on `wrist_cam_bracket`",
               "6808": "the pan turntable's two bearings, in `arm_pan_housing`"}

    def count(name: str) -> str:
        k = placed[name] + unplaced[name]
        if not in_arm[name]:
            return f"{k}"
        if k == in_arm[name]:
            return f"{k} (the arm's: {arm_use[name]})"
        return f"{k} ({k - in_arm[name]} in the legs; {in_arm[name]} in the arm: {arm_use[name]})"
    cable = wrist_camera.cable_length_mm()
    lines += ["### Bought parts", "",
              "Counted as the CAD places them, plus the arm's parts that it doesn't place: five servos (all but the "
              "pan servo in the pan turntable unit) and the wrist camera. *Model* is what this build used: a vendor "
              "STEP, or the datasheet box that stands in until it arrives (`cad/vendor/MANIFEST.md`).", "",
              "| Part | Count | Mass each (g) | Model | Numbers from |", "|---|---|---|---|---|"]
    lines += [f"| {name} | {count(name)} | {spec.mass_g:g} | {status[name]} | {spec.source} |"
              for name, spec in P.VENDOR.items()]
    lines += [f"| USB 3 A-to-C cable | 1 | not in the mass model | an estimate; nothing is bought | the camera to a "
              f"Jetson USB-A port: at least {math.ceil(cable / 100) / 10:g} m (its route along the arm with a slack "
              f"loop at each joint, `wrist_camera.cable_length_mm`, is {cable:.0f} mm), its C end a right-angle plug "
              f"(ruling P14) whose head is at most {P.CAMERA_PLUG_HEAD_T_MAX:g} mm thick, to fit the camera's +x notch "
              "(C1), its "
              "cable turned toward the camera's back. Or one right-angle USB-C adapter with such a head on a long "
              "enough cable (the adapter adds the cable's straight plug to the head's length) |"]
    shoulder = [n for n in turntable.TURNING_PARTS if n in parts]        # the hub, the clamp ring, the spacer
    printed = ", ".join(f"`{n}`" for n in (*so101.TWIN_MESHES, "wrist_cam_bracket", *so101.REST_MESHES,
                                           so101.SHOULDER_BRACKET, *shoulder))
    inner, outer = turntable.bearing_rings()
    inner_g = pan["6808"] * P.VENDOR["6808"].mass_g * inner.volume / (inner.volume + outer.volume)
    lines += [f"| so101 | 1 | {links_g:.0f} | {so101_status()} | TheRobotStudio SO-ARM100, `so101_new_calib.xml`: "
              f"the SO-101 follower arm's printed links, its stock base and shoulder bracket "
              f"(`Rotation_Pitch_SO101`) unused (the pan turntable unit and `{so101.SHOULDER_BRACKET}` replace them), "
              f"the gripper links rebuilt as the twin-jaw gripper with our TPU claws, with the wrist camera and its "
              f"bracket. "
              f"{links_g:.0f} g is the links with their five servos (the stock links as printed in ASA at "
              f"{P.PRINT_SETTINGS['arm_link'][0]} walls and {P.PRINT_SETTINGS['arm_link'][1]:.0%} infill, "
              f"`STOCK_LINK_INERTIALS`, and the shoulder's, `SHOULDER_INERTIAL`, built from its parts: "
              f"`{so101.SHOULDER_BRACKET}`, the stock motor holder, the "
              f"STS3250 and the turntable's turning half, with the 6808s' inner rings and its screws and nuts), the "
              f"gripper's printed parts, claws, screws and pin, the camera on its bracket with their screws and nuts, "
              f"and the rest pad: the servo rows above count those servos for buying, and the printed rows {printed} "
              f"and the upper `arm_pan_disc`, the claws, the `{CAMERA}` row and {inner_g:.1f} g of the `6808` row "
              f"(the inner rings) are inside this mass too; don't add their mass again. The pan servo isn't in it: "
              f"its mass counts in the STS3215 row |"]
    return "\n".join(lines) + "\n"


def write_bom(readme: Path, text: str) -> None:
    """Put text between the readme's BOM_START and BOM_END lines (the file's line endings kept; unchanged text is not
    rewritten)."""
    readme = Path(readme)
    raw = readme.read_bytes().decode("utf-8")
    nl = "\r\n" if "\r\n" in raw else "\n"
    old = raw.replace("\r\n", "\n")
    if old.count(BOM_START) != 1 or old.count(BOM_END) != 1 or old.index(BOM_START) > old.index(BOM_END):
        raise ValueError(f"{readme} needs one {BOM_START} line and, after it, one {BOM_END} line")
    new = old[:old.index(BOM_START) + len(BOM_START)] + "\n" + text + old[old.index(BOM_END):]
    if new != old:
        readme.write_bytes(new.replace("\n", nl).encode("utf-8"))


# --- the files ---

def write_part_steps(parts: Mapping[str, BuiltPart], step_dir: Path) -> list[Path]:
    """step_dir/<part>_x<count>.step per printed part (part_count), the part in its print pose; the arm's parts
    (is_arm_part) go in step_dir/ARM_STEP_DIR instead (print_step_name). A print STEP in either folder from an older
    build (another part or count) is removed."""
    step_dir = Path(step_dir)
    arm_dir = step_dir / ARM_STEP_DIR
    step_dir.mkdir(parents=True, exist_ok=True)
    paths = []
    for name, part in parts.items():
        solid = part.solid.moved(part.print_location)       # a copy: the cached part keeps its own label
        solid.label = name
        path = step_dir.joinpath(*print_step_name(name).split("/"))
        path.parent.mkdir(parents=True, exist_ok=True)
        if not export_step(solid, path):
            raise OSError(f"couldn't write {path}")
        paths.append(path)
    for old in (set(step_dir.glob(_PRINT_STEPS)) | set(arm_dir.glob(_PRINT_STEPS))) - set(paths):
        old.unlink()
    return paths


def write_case_cover(step_dir: Path) -> Path | None:
    """The Jetson case's magnet cover, step_dir/jetson_case.OUT_NAME, beside the print STEPs (a 3MF: the user's case is
    a mesh), when the user's case download is here and verified; None, writing nothing, without it."""
    if not jetson_case.verified():
        return None
    return jetson_case.write_3mf(Path(step_dir) / jetson_case.OUT_NAME)


def write_assembly_step(path: Path, stance: str = ASSEMBLY_STANCE) -> Path:
    """The robot at the stance as one STEP (cad.assembly.assembly_compound)."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    if not export_step(assembly.assembly_compound(stance), path):
        raise OSError(f"couldn't write {path}")
    return path


def _steps(sources: Mapping[str, str]) -> set[str]:
    """The vendor_sources names built from files git doesn't carry: the vendor STEPs and the Jetson case's mesh."""
    return {name for name, kind in sources.items() if kind in ("step", "mesh")}


def mass_json_reason(path: Path = MASS_PROPS_PATH) -> str:
    """Why the build rewrites the committed mass file (R45), or "" to leave it as it is. It is rewritten when it is
    stale (missing, or params.py changed since it was written), or when its numbers differ from this CAD's (beyond
    cad.mass_report's freshness tolerance) and this build has every vendor STEP it was written with: the same
    sources (a change the hash can't see: a part module's code, a replaced STEP) or more (a STEP added to
    cad/vendor/). A machine missing one of its STEPs (a fresh clone) leaves it alone, and so does OCCT's round-off."""
    stale = mass_report.json_stale(path)
    if stale:
        return "; ".join(stale)
    same, _ = mass_report.json_numbers(path)
    built, here = mass_report.json_vendor_sources(path), mass_report.vendor_sources()
    if same or built is None or not _steps(built) <= _steps(here):
        return ""
    added = sorted(_steps(here) - _steps(built))
    return ("its numbers differ from this CAD with the same vendor sources" if not added else
            f"written without the vendor STEPs of {', '.join(added)}")


def write_mass_report(json_path: Path = MASS_PROPS_PATH, md_path: Path | None = None) -> str:
    """The Markdown mass report (md_path, default OUT_DIR/mass_report.md), and the JSON when mass_json_reason says
    so; a line saying which."""
    json_path = Path(json_path)
    md_path = OUT_DIR / "mass_report.md" if md_path is None else Path(md_path)
    why = mass_json_reason(json_path)
    if why:
        mass_report.write(json_path, md_path)
        return f"rewritten {json_path.name} ({why})"
    md_path.parent.mkdir(parents=True, exist_ok=True)
    md_path.write_text(mass_report.markdown(mass_report.properties(), mass_report.com_report(),
                                            mass_report.vendor_sources()), encoding="utf-8")
    return f"kept {json_path.name}: its numbers {mass_report.json_numbers(json_path)[1]}"


def write_renders(parts: Mapping[str, BuiltPart], render_dir: Path) -> list[Path]:
    """The robot's renders (cad.assembly.render) and each printed part in its print pose, <part>_print_iso.png."""
    from cad.render import render_png                                  # mujoco only when rendering
    paths = assembly.render(render_dir)
    for name, part in parts.items():
        paths.append(render_png([(part.solid.moved(part.print_location), _RGBA[part.material])],
                                Path(render_dir) / f"{name}_print_iso.png"))
    return paths


# --- the run ---

def blocking(results: Sequence[CheckResult]) -> list[CheckResult]:
    """The failing hard checks the build can't mend: all but the mass file's freshness (checks.JSON_FRESH_ROW), which
    the build's mass step refreshes."""
    return [r for r in results if r.hard and not r.ok and r.name != checks.JSON_FRESH_ROW]


def _mass_text() -> str:
    m, rep = mass_report.masses_g(), mass_report.com_report()
    com = "; ".join("{} ({:.1f}, {:.1f}, {:.1f})".format(case, *r["com_mm"]) for case, r in rep.items())
    return (f"total {m['total']:.0f} g (torso {m['torso']:.0f} g, 6 legs of {m['leg']:.1f} g); CoM at the walk "
            f"stance, mm: {com}")


def _stiffness_text() -> str:
    g = stiffness.governing_force()
    d = ", ".join(f"{s} {stiffness.foot_deflection_mm(s):.2f} mm" for s in stiffness.STANCES_CHECKED)
    return f"foot deflection {d} under {g.newtons:.1f} N (DEFLECTION_MAX {P.DEFLECTION_MAX:g}; beam theory)"


def _size(path: Path) -> str:
    return f"{path.name} ({path.stat().st_size / 1e6:.2f} MB)"


class _Clock:
    def __init__(self):
        self.t0 = time.perf_counter()

    @property
    def s(self) -> float:
        return time.perf_counter() - self.t0

    def log(self, text: str) -> None:
        print(f"[{self.s:6.1f} s] {text}", flush=True)


def _write_all(parts: Mapping[str, BuiltPart], results: list[CheckResult], clock: _Clock) -> list[CheckResult]:
    """Steps 4-10; the results with the mass rows taken again (the JSON may have been rewritten)."""
    step_dir = OUT_DIR / "step"
    steps = write_part_steps(parts, step_dir)
    clock.log(f"print STEPs in {step_dir}: " + ", ".join(_size(p) for p in steps))
    coupons = magnet_coupon.write_steps(step_dir / "test")
    clock.log("magnet coupons (print to test the magnet fit): " + ", ".join(_size(p) for p in coupons))
    clock.log("turntable housing fit test (print it and try a 6808 in it): "
              + _size(housing_coupon.write_step(step_dir / "test")))
    cover = write_case_cover(step_dir)
    clock.log(f"Jetson case cover (print it with the STEPs): {_size(cover)}" if cover
              else f"Jetson case cover: not written: {jetson_case.FETCH}")
    clock.log("assembly STEP: " + _size(write_assembly_step(step_dir / f"hexapod_{ASSEMBLY_STANCE}.step")))
    if assembly.arm_note():
        clock.log(assembly.arm_note() + ": the assembly STEP and the renders go without them")
    clock.log("mass: " + write_mass_report(MASS_PROPS_PATH, OUT_DIR / "mass_report.md"))
    clock.log("mass: " + _mass_text())
    again = {r.name: r for r in checks.mass_checks()}
    results = [again.get(r.name, r) for r in results]
    clock.log("stiffness: " + _stiffness_text())
    if importlib.util.find_spec("mujoco") is None:
        clock.log("URDF, MJCF and renders: skipped, mujoco isn't installed")
    else:
        files = [p for p in (urdf.URDF_DIR / urdf.URDF_NAME, urdf.URDF_DIR / urdf.MJCF_NAME) if p.exists()]
        clock.log("URDF and MJCF, written by run_all's URDF row: " + ", ".join(str(p) for p in files))
        renders = write_renders(parts, OUT_DIR / "renders")
        clock.log(f"renders: {len(renders)} PNGs in {OUT_DIR / 'renders'}")
    clock.log(f"sim visuals: {sim_visuals.write(OUT_DIR / 'sim_visuals')}")
    write_bom(README, bom_markdown(parts))
    clock.log(f"BOM: written into {README}")
    return results


def _finish(results: Sequence[CheckResult], clock: _Clock) -> int:
    print(checks.table(results))
    failed = [r for r in results if r.hard and not r.ok]
    for r in failed:
        print(f"hard check failed: {r.name}: {r.value}")
    hard = sum(r.hard for r in results)
    print(f"build {'FAIL' if failed else 'PASS'}: {hard - len(failed)} of {hard} hard checks pass, "
          f"{sum(r.ok for r in results if not r.hard)} of {len(results) - hard} reported rows; {clock.s:.0f} s")
    return 1 if failed else 0


def main(argv: Sequence[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m cad.build", description="Build, check and export the hexapod CAD.")
    ap.add_argument("--checks-only", action="store_true",
                    help="stop after the checks; write nothing but the URDF and MJCF in cad/urdf")
    args = ap.parse_args(argv)
    clock = _Clock()
    try:
        parts = {**build_all(), **arm_step_parts()}
        clock.log(f"parts: {len(parts)} printed part types built")
        if not set(ARM_STEP_PARTS) <= set(parts):
            clock.log(f"parts: not the arm's {', '.join(ARM_STEP_PARTS)}: {arm.official_steps_missing()}")
    except Exception as e:                           # noqa: BLE001: the checks' part rows fail on it and say why
        parts = None
        clock.log(f"parts: building failed, {type(e).__name__}: {e}")
    clock.log("bought parts:")
    for name, text in vendor_status().items():
        print(f"    {name}: {text}")
    print(f"    so101: {so101_status()}")
    _warn_step_shaped(clock)
    results = checks.run_all()
    clock.log(f"checks: {len(results)} rows")
    stop = blocking(results)
    if (stop or parts is None) and not args.checks_only:
        clock.log("a hard check failed: the build stops after the checks and writes nothing")
    elif not args.checks_only:
        results = _write_all(parts, results, clock)
    code = _finish(results, clock)
    _warn_step_shaped(clock)
    return 1 if parts is None else code


def _warn_step_shaped(clock: _Clock) -> None:
    """R47: the loud line when a vendor STEP that printed parts are trimmed to is missing."""
    if vendor_parts.step_shaped_prints_missing():
        clock.log("WARNING, print geometry: " + vendor_parts.step_shaped_text())


if __name__ == "__main__":
    raise SystemExit(main())
