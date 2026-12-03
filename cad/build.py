"""The CAD build (Task 17): every part, the checks, the STEP files to print, the mass report, the URDF, renders and the
bill of materials.

    python -m cad.build                  the whole build, about 5 min
    python -m cad.build --checks-only    stops after the checks: writes nothing but the URDF and MJCF the URDF
                                         row writes into cad/urdf (gitignored)

In order:
1. Every printed part (cad.parts.build_all; the part modules cache their builds for what follows).
2. The bought parts' status: each VENDOR part from its STEP in cad/vendor/ or, without it, its datasheet box, and
   the SO-101's meshes and STEPs (`so101_status`). A missing STEP that printed parts are trimmed to
   (vendor_parts.STEP_SHAPED_PRINTS, R47) gets a loud line naming the print STEPs that differ from the validated
   ones, here and again at the end.
3. cad.checks.run_all (about 4 min), every check of Tasks 4-16. --checks-only stops here (the URDF row has written
   cad/urdf). So does a failing hard check, with nothing else written: no STEP of a part that fails a check. A part
   that can't be built, or a check that raises, is a failing hard row too. The one hard row the build mends itself
   is the committed mass file's freshness (R5), which step 6 refreshes.
4. A STEP per printed part in its print pose (flat face on the bed), cad/out/step/<part>_x<count>.step with its
   count from PART_COUNTS: the files to slice. A print STEP left from an older build is removed.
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
import time
from collections import Counter
from pathlib import Path
from typing import Mapping, Sequence

from build123d import GeomType, export_step
from OCP.BRepAdaptor import BRepAdaptor_Surface

from cad import arm, assembly, checks, mass_report, sim_visuals, so101, stiffness, urdf, vendor_parts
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


def is_arm_part(name: str) -> bool:
    """The part belongs to the arm (its print STEP goes in ARM_STEP_DIR), not the hexapod's body or legs."""
    return name.startswith(_ARM_PREFIXES)
_RGBA = {"PETG": (0.75, 0.75, 0.8, 1.0), "ASA": (0.85, 0.85, 0.82, 1.0), "TPU": (0.25, 0.25, 0.28, 1.0)}   # print-pose renders
_SEAT_TOL = 1e-6     # mm: a cylinder this close to the 623 seat's radius is one (not a part dimension)
_SPAN_TOL = 1e-3     # mm: a seat's face pieces whose axial spans meet within this are one seat (not a dimension)


# --- the bill of materials ---

def fastener_bom(parts: Mapping[str, BuiltPart]) -> tuple[Counter[int], int]:
    """The robot's M3 screws by length and its M3 nuts: each part's own (BuiltPart.screws, .nuts) times its
    PART_COUNTS. The servos' supplied horn and case screws aren't in any part's list."""
    screws: Counter[int] = Counter()
    nuts = 0
    for name, part in parts.items():
        k = PART_COUNTS[name]
        for n in part.screws:
            screws[n] += k
        nuts += part.nuts * k
    return screws, nuts


def washer_count(parts: Mapping[str, BuiltPart]) -> int:
    """The robot's M3 washers: each part's own (BuiltPart.washers) times its PART_COUNTS."""
    return sum(part.washers * PART_COUNTS[name] for name, part in parts.items())


def insert_count(parts: Mapping[str, BuiltPart]) -> int:
    """The robot's M3 heat-set inserts: each part's own (BuiltPart.inserts) times its PART_COUNTS."""
    return sum(part.inserts * PART_COUNTS[name] for name, part in parts.items())


def arm_mount_nuts() -> int:
    """The arm mount's nuts: one in a pocket under each of the top plate's arm-pad holes (body_top counts them among
    its nuts). arm_base's screws go into them."""
    return len(body_top.arm_holes()) * PART_COUNTS["body_top"]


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
    it waits for, if one is named)."""
    out = {}
    for name, spec in P.VENDOR.items():
        if vendor_parts.load(name).from_step:
            out[name] = f"STEP {spec.file}"
        elif spec.file:
            out[name] = f"datasheet box: {spec.file} isn't in cad/vendor/"
        else:
            out[name] = "datasheet box: no STEP"
    return out


def so101_status() -> str:
    """What this build models the SO-101 with (its committed XML always gives the links, joints and inertials): its
    official meshes (the URDF's visuals, cad.urdf) or its collision boxes in their place, and its STEPs (the arm's
    checks, the robot's STEP and renders, cad.arm) or what is missing and how to get it."""
    meshes = ("official meshes in the URDF" if so101.assets_present() else
              f"collision boxes in the URDF: its meshes aren't in cad/vendor/so101/assets ({arm.FETCH})")
    missing = arm.steps_missing()
    return f"{meshes}; " + (f"STEPs: {missing}" if missing else "official STEPs in the checks, STEP and renders")


def _used_in(per_part: Mapping[str, int]) -> str:
    return ", ".join(f"{name} {k}" for name, k in per_part.items() if k)


def arm_servo_parts() -> Counter[str]:
    """The arm's servos the CAD doesn't place, by VENDOR key: the shoulder lift (P.ARM_LIFT_SERVO) and the elbow, wrist
    flex, wrist roll and gripper (STS3215). The pan servo is placed, in `arm_base`, and counted with the placed ones."""
    return Counter({P.ARM_LIFT_SERVO: 1}) + Counter({"sts3215": 4})


def bom_markdown(parts: Mapping[str, BuiltPart]) -> str:
    """The README's BOM block: the printed parts (count, material, print settings, print-pose size, mass each, STEP),
    the M3 screws by length and the nuts (and washers and heat-set inserts, when a part has any) with the parts they
    go in (the arm mount's nuts and the arm base's collar bolts on a line of their own), the 623 bearings
    (bearing_seats), the bought parts as the robot places them (cad.assembly.robot) plus the arm's other five servos
    (arm_servo_parts), which are bought as 12 V parts, and the SO-101 arm's printed links (so101_status), whose mass is
    the links with their five servos (the official inertials, the shoulder lift's STS3250 added; the official model
    puts the pan servo in its base, which isn't counted), so a reader adding up the BOM is told not to count those
    five twice, and that the pan servo's mass still counts."""
    lines = ["<!-- Written by `python -m cad.build` from the CAD: edits between the BOM markers are overwritten. -->",
             "", "### Printed parts", "",
             "Each STEP in `cad/out/step/` holds one part in its print pose: slice it as it lies.", "",
             "| Part | Count | Material | Print settings | Size as printed (mm) | Mass each (g) | STEP |",
             "|---|---|---|---|---|---|---|"]
    grams: Counter[str] = Counter()
    for name, part in parts.items():
        k, (walls, infill) = PART_COUNTS[name], P.PRINT_SETTINGS[part.print_class]
        bb = print_bbox(part)
        g = mass_report.solid_inertial(part.solid, effective_density(part)).mass / mass_report.KG_PER_G
        grams[part.material] += k * g
        lines.append(f"| {name} | {k} | {part.material} | {walls} walls, {infill:.0%} infill | "
                     f"{bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f} | {g:.1f} | `{name}_x{k}.step` |")
    lines += ["", "Filament for one robot, from the mass model: " +
              ", ".join(f"{g:.0f} g of {m}" for m, g in grams.items()) + " (add some for brims and purging).", ""]

    screws, nuts = fastener_bom(parts)
    pad_nuts = arm_mount_nuts()
    by_len = {n: {name: part.screws.count(n) * PART_COUNTS[name] for name, part in parts.items()} for n in screws}
    nut_in = {name: part.nuts * PART_COUNTS[name] for name, part in parts.items()}
    washer_in = {name: part.washers * PART_COUNTS[name] for name, part in parts.items()}
    insert_in = {name: part.inserts * PART_COUNTS[name] for name, part in parts.items()}
    lines += ["### Fasteners", "",
              f"M3 only: socket head cap screws (ISO 4762, {P.M3_HEAD_D:g} mm head) and hex nuts (ISO 4032, "
              f"{P.M3_NUT_H:g} mm), and plain washers (ISO 7089) and heat-set inserts where listed. Lengths are the "
              "stocked ones (`M3_LENGTHS`) that span each joint.", "",
              "| Item | Count | Goes in |", "|---|---|---|"]
    lines += [f"| M3 x {n} | {screws[n]} | {_used_in(by_len[n])} |" for n in sorted(screws)]
    lines.append(f"| M3 hex nut | {nuts} | {_used_in(nut_in)} |")
    if washer_count(parts):
        lines.append(f"| M3 washer | {washer_count(parts)} | {_used_in(washer_in)} |")
    if insert_count(parts):
        lines.append(f"| M3 heat-set insert, OD {P.HEAT_SET_INSERT_OD:g} x {P.HEAT_SET_INSERT_L:g} mm | "
                     f"{insert_count(parts)} | {_used_in(insert_in)} |")    # the OD the femur's hole is sized for
    lines += ["",
              f"Arm mount: {pad_nuts} of those nuts sit in the pockets under the top plate's arm pad (`body_top`), for "
              f"`arm_base`'s {P.ARM_MOUNT_HOLES} screws down through its flange. `arm_base_collar`'s "
              f"{parts['arm_base'].nuts} through-bolts go down `arm_base`'s side walls into its "
              f"{parts['arm_base'].nuts} nuts.", "",
              "Not listed: the servos' own horn and case screws (they come with the servos), the bus leads, zip ties, "
              "wiring, medium threadlocker.", ""]

    seats = {name: bearing_seats(part) * PART_COUNTS[name] for name, part in parts.items()}
    lines += ["### Bearings", "", "| Item | Count | Goes in |", "|---|---|---|",
              f"| 623 ball bearing ({P.BRG_ID:g} x {P.BRG_OD:g} x {P.BRG_W:g}) | {sum(seats.values())} | "
              f"{_used_in(seats)} |", ""]

    placed = Counter(p.kind.split(":", 1)[1] for p in assembly.robot() if p.kind.startswith("vendor:"))
    pan = Counter(p.kind.split(":", 1)[1] for p in assembly.arm_base_parts() if p.kind.startswith("vendor:"))
    status = vendor_status()
    links_g = sum(link.inertial.mass for link in so101.links() if link.parent is not None) / mass_report.KG_PER_G

    unplaced = arm_servo_parts()
    in_arm = {name: pan[name] + unplaced[name] for name in P.VENDOR}
    arm_joints = {"sts3215": "shoulder_pan in `arm_base`, elbow_flex, wrist_flex, wrist_roll, gripper",
                  P.ARM_LIFT_SERVO: "shoulder_lift"}

    def count(name: str) -> str:
        k = placed[name] + unplaced[name]
        if not in_arm[name]:
            return f"{k}"
        return f"{k} ({k - in_arm[name]} in the legs; {in_arm[name]} in the arm: {arm_joints[name]})"
    lines += ["### Bought parts", "",
              "Counted as the CAD places them, plus the arm's five servos that it doesn't place (all but the pan "
              "servo in `arm_base`). *Model* is what this build used: a vendor STEP, or the datasheet box that stands "
              "in until it arrives (`cad/vendor/MANIFEST.md`).", "",
              "| Part | Count | Mass each (g) | Model | Numbers from |", "|---|---|---|---|---|"]
    lines += [f"| {name} | {count(name)} | {spec.mass_g:g} | {status[name]} | {spec.source} |"
              for name, spec in P.VENDOR.items()]
    lines += [f"| so101 | 1 | {links_g:.0f} | {so101_status()} | TheRobotStudio SO-ARM100, `so101_new_calib.xml`: "
              f"the SO-101 follower arm's printed links, its stock base unused (`arm_base` replaces it). "
              f"{links_g:.0f} g is the links with their five servos (official inertials, the STS3250 added): the servo "
              f"rows above count them for buying; don't add their mass again. The pan servo isn't in it: its mass "
              f"counts in the STS3215 row |"]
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
    """step_dir/<part>_x<count>.step per printed part, the part in its print pose; the arm's parts (is_arm_part) go in
    step_dir/ARM_STEP_DIR instead. A print STEP in either folder from an older build (another part or count) is
    removed."""
    step_dir = Path(step_dir)
    arm_dir = step_dir / ARM_STEP_DIR
    step_dir.mkdir(parents=True, exist_ok=True)
    paths = []
    for name, part in parts.items():
        solid = part.solid.moved(part.print_location)       # a copy: the cached part keeps its own label
        solid.label = name
        folder = arm_dir if is_arm_part(name) else step_dir
        folder.mkdir(parents=True, exist_ok=True)
        path = folder / f"{name}_x{PART_COUNTS[name]}.step"
        if not export_step(solid, path):
            raise OSError(f"couldn't write {path}")
        paths.append(path)
    for old in (set(step_dir.glob(_PRINT_STEPS)) | set(arm_dir.glob(_PRINT_STEPS))) - set(paths):
        old.unlink()
    return paths


def write_assembly_step(path: Path, stance: str = ASSEMBLY_STANCE) -> Path:
    """The robot at the stance as one STEP (cad.assembly.assembly_compound)."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    if not export_step(assembly.assembly_compound(stance), path):
        raise OSError(f"couldn't write {path}")
    return path


def _steps(sources: Mapping[str, str]) -> set[str]:
    return {name for name, kind in sources.items() if kind == "step"}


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
        parts = build_all()
        clock.log(f"parts: {len(parts)} printed part types built")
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
