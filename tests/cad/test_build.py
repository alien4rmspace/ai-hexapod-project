"""Task 17: the build (python -m cad.build): checks, print STEPs, the mass file (R45), the BOM in the README."""
import json
import math
import zipfile
from dataclasses import replace
from collections import Counter
from unittest.mock import patch

import pytest
from build123d import Align, Box, Location, import_step

from cad import (arm, assembly, build, checks, jetson_case, mass_report, sim_visuals, so101, turntable, twin_jaw,
                 vendor_parts, wrist_camera)
from cad import params as P
from cad.build import fastener_bom
from cad.checks import CheckResult
from cad.fasteners import bearing_seat
from cad.part import BuiltPart, effective_density, print_bbox
from cad.parts import PART_COUNTS, build_all
from cad.parts import gripper_palm, wrist_cam_bracket
from hexapod.config import JOINT_NAMES, LEG_NAMES

needs_steps = pytest.mark.skipif(not so101.official_steps_present(), reason=arm.official_steps_missing())


def fake_part(screws=(), nuts=0, name="femur", solid=None, print_location=None, loose_nuts=0):
    return BuiltPart(name, Box(10, 10, 10) if solid is None else solid, "PETG", "link",
                     Location() if print_location is None else print_location, {}, list(screws), nuts, [],
                     loose_nuts=loose_nuts)


@pytest.fixture(scope="module")
def all_parts():
    """Every printed part the build makes with the official STEPs here: build_all's and the arm's STEP-built ones."""
    return {**build_all(), **build.arm_step_parts()}


@pytest.fixture(scope="module")
def bom(all_parts):
    return build.bom_markdown(all_parts)


def _row(text, start):
    return next(line for line in text.splitlines() if line.startswith(start))


def _goes_in(row):
    """A fastener row's "Goes in" cell as {part: count}."""
    cell = row.rstrip().rstrip("|").rsplit("|", 1)[1].strip()
    return {name: int(k) for name, k in (item.rsplit(" ", 1) for item in cell.split(", "))}


# --- the brief's tests ---

def test_bom_multiplies_by_counts():
    parts = {"femur": fake_part(screws=[16, 16], nuts=2)}
    with patch.dict(PART_COUNTS, {"femur": 6}, clear=True):
        screws, nuts = fastener_bom(parts)
    assert screws == Counter({16: 12}) and nuts == 12


def test_bom_counts_loose_nuts():
    """A part's loose nuts (on its screws outside any pocket: the URT-2s' bolts, on top of the boards) are in the BOM's
    hex nuts with its pocketed ones."""
    parts = {"deck": fake_part(screws=[8, 8], nuts=1, name="deck", loose_nuts=3)}
    with patch.dict(PART_COUNTS, {"deck": 1}, clear=True):
        screws, nuts = fastener_bom(parts)
    assert screws == Counter({8: 2}) and nuts == 4


def test_hard_failure_exits_nonzero(monkeypatch, capsys):
    monkeypatch.setattr(checks, "run_all", lambda: [CheckResult("bed fit: femur", False, "262 mm", True)])
    assert build.main(["--checks-only"]) == 1
    assert "femur" in capsys.readouterr().out


# --- a failing build (plan Review Focus 4) ---

def test_failing_build_names_the_part_and_writes_nothing(monkeypatch, capsys, tmp_path):
    """A body point below BODY_FLOOR: the full build exits 1, names the check and the part, and writes no STEP,
    render or README (nothing to print from a design that fails a hard check)."""
    rows = [CheckResult("BODY_FLOOR", False, "lowest point z -21.00 (LF_coxa_bracket), BODY_FLOOR -20", True),
            CheckResult("mass: total", True, "4519 g", False)]
    monkeypatch.setattr(checks, "run_all", lambda: rows)
    monkeypatch.setattr(build, "OUT_DIR", tmp_path / "out")
    monkeypatch.setattr(build, "README", tmp_path / "README.md")
    assert build.main([]) == 1
    out = capsys.readouterr().out
    assert "FAIL  hard  BODY_FLOOR" in out
    assert "hard check failed: BODY_FLOOR: lowest point z -21.00 (LF_coxa_bracket)" in out
    assert not (tmp_path / "out").exists() and not (tmp_path / "README.md").exists()


def test_only_the_mass_file_freshness_lets_the_build_go_on():
    """The build refreshes the committed mass file itself (R45), so its stale row alone doesn't stop it; any other
    failing hard row does, and a failing reported row never."""
    stale = CheckResult(checks.JSON_FRESH_ROW, False, "params.py changed since it was written", True)
    bed = CheckResult("bed fit: femur", False, "262 mm", True)
    soft = CheckResult("heaviest item at the far corners (D6)", False, "90 g", False)
    assert build.blocking([stale, soft]) == []
    assert build.blocking([stale, bed, soft]) == [bed]


def test_json_fresh_row_name_is_the_checks():
    names = [r.name for r in checks.mass_checks()]
    assert checks.JSON_FRESH_ROW in names


# --- the mass file (R45) ---

def _sources(monkeypatch, stale, same, built, here):
    monkeypatch.setattr(mass_report, "json_stale", lambda path=None: stale)
    monkeypatch.setattr(mass_report, "json_numbers", lambda path=None: (same, ""))
    monkeypatch.setattr(mass_report, "json_vendor_sources", lambda path=None: built)
    monkeypatch.setattr(mass_report, "vendor_sources", lambda: here)


STEP, BOX = {"sts3215": "step", "jetson": "box"}, {"sts3215": "box", "jetson": "box"}
MORE = {"sts3215": "step", "jetson": "step"}
MESH, NO_MESH = {"sts3215": "step", "jetson_cover": "mesh"}, {"sts3215": "step", "jetson_cover": "box"}


@pytest.mark.parametrize("stale, same, built, here, rewrite", [
    (["params.py changed since it was written"], True, STEP, STEP, True),
    ([], True, STEP, STEP, False),          # OCCT round-off only: leave it, git stays clean
    ([], False, STEP, BOX, False),          # a clone without the vendor STEPs: leave it
    ([], False, STEP, STEP, True),          # the CAD changed outside params.py
    ([], False, STEP, MORE, True),          # a vendor STEP added to cad/vendor/
    ([], False, None, STEP, False),         # sources unrecorded: only the hash decides
    ([], False, MESH, NO_MESH, False),      # a clone without the Jetson case's mesh: leave it
    ([], False, NO_MESH, MESH, True),       # the case's mesh added to cad/vendor/orin_case/
])
def test_mass_file_rewritten_only_when_stale_or_changed(monkeypatch, stale, same, built, here, rewrite):
    _sources(monkeypatch, stale, same, built, here)
    assert bool(build.mass_json_reason()) == rewrite


def test_write_mass_report_keeps_a_matching_file(tmp_path):
    """Real files: a JSON this CAD wrote is left byte for byte (the Markdown is always written); one whose numbers
    moved beyond the freshness tolerance, with the same vendor sources, is rewritten."""
    js, md = tmp_path / "m.json", tmp_path / "m.md"
    mass_report.write(js, md)
    before = js.read_bytes()
    md.unlink()
    assert build.write_mass_report(js, md).startswith("kept")
    assert js.read_bytes() == before and md.exists()
    d = json.loads(before)
    d["total_mass"] *= 1.001
    js.write_text(json.dumps(d, indent=2) + "\n")
    assert build.write_mass_report(js, md).startswith("rewritten")
    assert mass_report.json_numbers(js)[0]


# --- STEP files ---

def test_print_steps_in_their_print_pose(tmp_path):
    """One STEP per printed part, named <part>_x<count>, the part in its print pose (on the bed, z from 0); a STEP left
    from another build is removed."""
    box = Box(10, 20, 30, align=(Align.MIN, Align.MIN, Align.MIN))
    part = fake_part(solid=box, print_location=Location((5, 0, 0), (90, 0, 0)))
    (tmp_path / "gone_x2.step").write_text("old")
    with patch.dict(PART_COUNTS, {"femur": 6}, clear=True):
        paths = build.write_part_steps({"femur": part}, tmp_path)
    assert [p.name for p in paths] == ["femur_x6.step"]
    assert sorted(p.name for p in tmp_path.iterdir()) == ["femur_x6.step"]
    bb = import_step(paths[0]).bounding_box()
    want = box.moved(part.print_location).bounding_box()
    assert (bb.min.Z, bb.size.Z) == pytest.approx((want.min.Z, want.size.Z), abs=1e-6)
    assert bb.size.Y == pytest.approx(30.0, abs=1e-6)              # turned onto its side by the print pose


def test_arm_print_steps_in_their_own_folder(tmp_path):
    """The arm's print STEPs go in step/arm, apart from the hexapod's; an old arm STEP there is removed too. The arm's
    parts built from the official STEPs (ARM_STEP_PARTS) take their counts from there, not PART_COUNTS."""
    part = fake_part(solid=Box(10, 20, 30), print_location=Location((0, 0, 0)))
    (tmp_path / "arm").mkdir()
    (tmp_path / "arm" / "arm_old_x1.step").write_text("old")
    with patch.dict(PART_COUNTS, {"femur": 6, "arm_pan_housing": 1}, clear=True):
        paths = build.write_part_steps({"femur": part, "arm_pan_housing": part, "gripper_palm": part}, tmp_path)
    assert sorted(p.relative_to(tmp_path).as_posix() for p in paths) == [
        "arm/arm_pan_housing_x1.step", "arm/gripper_palm_x1.step", "femur_x6.step"]
    assert sorted(p.name for p in (tmp_path / "arm").iterdir()) == ["arm_pan_housing_x1.step",
                                                                    "gripper_palm_x1.step"]
    assert build.is_arm_part("gripper_palm") and build.is_arm_part("wrist_cam_bracket")
    assert build.is_arm_part("arm_rest_pad") and build.is_arm_part("arm_pan_housing")
    assert not build.is_arm_part("femur") and not build.is_arm_part("body_top")


def test_assembly_step_names_every_instance(tmp_path):
    """The walk-stance STEP: each placed part an instance named by its label (LF_femur, coxa_servo_LF, ...) holding
    its part, named for it (femur, sts3215): copies placed from one solid share a product but not a name. Every solid
    of every part comes back (the rest pad is one part of two solids, ruling S2-2)."""
    path = build.write_assembly_step(tmp_path / "hexapod_walk.step")
    back = import_step(path)
    placed = assembly.robot("walk")
    assert [c.label for c in back.children] == [p.label for p in placed]
    assert [[g.label for g in c.children] for c in back.children] == [[p.kind.split(":", 1)[1]] for p in placed]
    assert len(back.solids()) == sum(len(p.solid.solids()) for p in placed)


# --- the BOM ---

def test_bearing_seats_counted_from_the_solid():
    """A 623 seat is a cylinder of the seat's bore, counted once however OCCT splits its face; two seats on one axis
    at different depths are two."""
    block = Box(40, 40, 20, align=(Align.CENTER, Align.CENTER, Align.MIN))
    one = block - bearing_seat().moved(Location((0, 0, 20 - P.BRG_W)))
    two = one - bearing_seat()
    other = block - Box(5, 5, 5)
    assert [build.bearing_seats(fake_part(solid=s)) for s in (block, one, two, other)] == [0, 1, 2, 0]


@needs_steps
def test_bom_from_the_cad(all_parts, bom):
    """The BOM: screws by length and the nuts (the turntable housing's among them; the arm mount's named on a line of
    their own: the pad's nuts under the housing's flange screws), one 623 per joint, the bought parts as the robot
    places them (the arm's pan STS3215 and the turntable's two 6808s among them, and the arm's other five servos, bought
    as 12 V parts) and the SO-101 arm's links, and every printed part with its count, material, print settings and STEP
    (the arm's in ARM_STEP_DIR)."""
    parts, text = all_parts, bom
    screws, nuts = fastener_bom(parts)
    for n, k in screws.items():
        assert f"| M3 x {n} | {k} |" in text
    housing = parts["arm_pan_housing"]
    for n in set(housing.screws):                                    # the flange's screws down into the pad's nuts
        assert _goes_in(_row(text, f"| M3 x {n} |"))["arm_pan_housing"] == housing.screws.count(n)
    assert _goes_in(_row(text, "| M3 hex nut |"))["arm_pan_housing"] == housing.nuts
    arm_nuts = build.arm_mount_nuts()
    assert arm_nuts == len(turntable.flange_bolts()) == len(housing.screws)
    assert f"| M3 hex nut | {nuts} |" in text
    assert f"Arm mount: {arm_nuts} of those nuts" in text and f"`arm_pan_housing`'s {arm_nuts} flange screws" in text
    assert "arm_base" not in text
    assert f"| 623 ball bearing (3 x 10 x 4) | {len(LEG_NAMES) * len(JOINT_NAMES)} |" in text
    placed = Counter(p.kind.split(":", 1)[1] for p in assembly.robot() if p.kind.startswith("vendor:"))
    assert placed["sts3215"] == 13 and placed["sts3250"] == 6                # 12 in the legs, the arm's pan servo
    assert placed["6808"] == 2                                              # the turntable's two bearings
    for name, k in placed.items():
        if name not in ("sts3215", "sts3250", "6808"):
            assert f"| {name} | {k} |" in text
    assert "| 6808 | 2 (the arm's: the pan turntable's two bearings, in `arm_pan_housing`) |" in text
    assert build.arm_servo_parts() == Counter({"sts3215": 4, "sts3250": 1})
    assert ("| sts3215 | 17 (12 in the legs; 5 in the arm: shoulder_pan in the pan turntable unit, elbow_flex, "
            "wrist_flex, wrist_roll, gripper) |") in text
    assert "| sts3250 | 7 (6 in the legs; 1 in the arm: shoulder_lift) |" in text
    assert "kit supplies" not in text
    links_g = sum(link.inertial.mass for link in so101.links() if link.parent is not None) * 1000
    assert f"| so101 | 1 | {links_g:.0f} | {build.so101_status()} |" in text
    so101_row = next(line for line in text.splitlines() if line.startswith("| so101 |"))
    # No double count, and no undercount: the links' mass holds five servos; the pan servo's is the STS3215 row's.
    assert "with their five servos" in so101_row and "don't add their mass again" in so101_row
    assert "pan servo" in so101_row and "six" not in so101_row
    for name, part in parts.items():
        walls, infill = P.PRINT_SETTINGS[part.print_class]
        k = build.part_count(name)
        assert f"| {name} | {k} | {part.material} | {walls} walls, {infill:.0%} infill |" in text, name
        folder = f"{build.ARM_STEP_DIR}/" if build.is_arm_part(name) else ""
        assert f"`{folder}{name}_x{k}.step`" in text
    assert "horn and case screws" in text                            # the supplied servo screws: named, not counted
    pin = build.pin_hardware()["washers"]
    assert (f"| M3 washer (ISO 7089) | {build.washer_count(parts) + pin} | tibia 12, {build.PIN_PART} {pin} |") in text


def test_washers_under_the_tibia_joint_bolts():
    """ISO 7089 M3 washers: one under each of the yoke's two joint bolt heads, six legs."""
    assert build.washer_count(build_all()) == 12


@needs_steps
def test_one_washer_row(all_parts):
    """One ISO 7089 washer row (R54): the parts' own plus jaw B's pin's two, each part named; with no part's own it
    still holds the pin's. The BOM needs the arm's STEP-built parts (bom_markdown refuses parts without them)."""
    text = build.bom_markdown({**all_parts, "tibia": fake_part(name="tibia")}).split("### Bearings")[0]
    assert [l for l in text.splitlines() if l.startswith("| M3 washer")] == [
        f"| M3 washer (ISO 7089) | 2 | {build.PIN_PART} 2 |"]


# --- Task 9a: the twin-jaw gripper, its claws, the wrist camera and the rest pad (ruling R37) ---

@needs_steps
def test_bom_claw_screws_row(all_parts, bom):
    """The claws' screws' row, its count P.CLAW_SCREWS: the screws the jaws list (BuiltPart.screws, the claw's stack:
    twin_jaw.claw_screw_length), on a row of their own, naming the claws, and not among the screws by length (the
    other parts' M3 x 35s, if any, have the general row)."""
    n = twin_jaw.claw_screw_length()
    row = (f"| M3 x {n} | {P.CLAW_SCREWS} | twin gripper: its claws, through the jaws' near ears into the far ears' "
           "tapped bores (no nuts) |")
    assert row in bom.splitlines() and (n, P.CLAW_SCREWS) == (35, 4)
    assert sorted(k for name in build.CLAW_SCREW_PARTS for k in all_parts[name].screws) == [n] * P.CLAW_SCREWS
    assert [line for line in bom.splitlines() if line.startswith("| M3 x ") and "its claws" in line] == [row]
    assert all(build.plain_fasteners(name, all_parts[name]) == ([], 0) for name in build.CLAW_SCREW_PARTS)
    assert fastener_bom(all_parts)[0][n] == sum(all_parts[name].screws.count(n) * build.part_count(name)
                                                 for name in all_parts if name not in build.CLAW_SCREW_PARTS)


@needs_steps
def test_bom_claw_print_row_and_no_finray(bom):
    """The claws print from our STL: one row, `gripper_claw` x2 in TPU at the "claw" class's walls and infill, its
    mass TWIN_PART_MASSES_G's, in the printed parts' table only (the claw gripper's section names TPU 95A in prose and
    has no table, so the claw can't be counted twice: final review M6); no blade, Fin-Ray or 3MF row, and no M3 x 20
    for the gripper; the gripper's total against the Fin-Ray's recorded slicer figure and the replaced parts' target."""
    walls, infill = P.PRINT_SETTINGS["claw"]
    assert build.ARM_STEP_PARTS[twin_jaw.CLAW] == 2
    assert sum(len(poses) for poses in P.TWIN_CLAW_POSES.values()) == 2
    assert (f"| {twin_jaw.CLAW} | 2 | TPU | {walls} walls, {infill:.0%} infill |") in bom
    assert f"`arm/{twin_jaw.CLAW}_x2.step`" in bom
    lines = bom.splitlines()
    claw_rows = [line for line in lines if line.startswith(f"| {twin_jaw.CLAW} |")]
    assert len(claw_rows) == 1 and claw_rows[0].endswith(
        f"| {P.TWIN_PART_MASSES_G[twin_jaw.CLAW]:.1f} | `arm/{twin_jaw.CLAW}_x2.step` |")
    head = lines.index("### Claw gripper (our own TPU claws)")
    assert not [line for line in lines[head:lines.index("### Fasteners")] if line.startswith("|")]
    assert f"`{twin_jaw.CLAW}` is printed twice, one claw per jaw, in TPU 95A" in bom
    for word in ("blade", "Blade", "finray_", "Fixed Jaw", "Moving Jaw", "FINRAY_PART_MASSES_G"):
        assert word not in bom, word
    assert not [l for l in lines if l.startswith("|") and "3mf" in l.lower()]   # the case cover's 3MF is prose only
    assert not [l for l in lines if l.startswith("|") and "Fin-Ray" in l]       # the Fin-Ray is named in prose only
    assert not [l for l in lines if l.startswith("| M3 x 20 |") and "gripper" in l]
    assert (f"{twin_jaw.gripper_mass_g():.1f} g (`twin_jaw.gripper_mass_g`" in bom
            and f"{P.TWIN_FINRAY_SLICER_G:g} g" in bom and f"{P.TWIN_MASS_TARGET_G:.1f} g" in bom
            and "`TWIN_FINRAY_SLICER_G`" in bom and "`TWIN_MASS_TARGET_G`" in bom)
    assert "claws" in bom and f"{twin_jaw.CLAW}` is printed twice" in bom
    assert "Our `gripper_palm` is ASA, `gripper_jaw_a` and `gripper_jaw_b` PETG." in bom


@needs_steps
def test_bom_gripper_and_pad_rows(all_parts, bom):
    """The arm's STEP-built parts in the printed-parts table: the palm in ASA and the two jaws in PETG at the link class
    and the claw (printed twice) in TPU at its own class, their masses P.TWIN_PART_MASSES_G; the rest pad in TPU at the
    "pad" class, one print of its two pads, its mass from its part, its bond named; the turntable's shoulder bracket in
    ASA at the link class, one print, its mass from its part; their print STEPs in ARM_STEP_DIR. The filament totals
    count them."""
    assert set(build.ARM_STEP_PARTS) == {*so101.TWIN_MESHES, "arm_rest_pad", "arm_shoulder_bracket"}
    assert set(build.ARM_STEP_PARTS) <= set(all_parts)
    assert not set(build.ARM_STEP_PARTS) & set(PART_COUNTS)
    for name in so101.TWIN_MESHES:
        part, k = all_parts[name], build.part_count(name)
        bb, (walls, infill) = print_bbox(part), P.PRINT_SETTINGS[part.print_class]
        assert (part.material, part.print_class) == {twin_jaw.CLAW: ("TPU", "claw"), "gripper_palm": ("ASA", "link")
                                                     }.get(name, ("PETG", "link"))
        assert (f"| {name} | {k} | {part.material} | {walls} walls, {infill:.0%} infill | {bb.size.X:.1f} x "
                f"{bb.size.Y:.1f} x {bb.size.Z:.1f} | {P.TWIN_PART_MASSES_G[name]:.1f} | `arm/{name}_x{k}.step` |") in bom
    pad = all_parts["arm_rest_pad"]
    bb, g = print_bbox(pad), mass_report.solid_inertial(pad.solid, effective_density(pad)).mass / mass_report.KG_PER_G
    assert (f"| arm_rest_pad | 1 | TPU | 3 walls, 15% infill | {bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f} | "
            f"{g:.1f} | `arm/arm_rest_pad_x1.step` |") in bom
    assert len(pad.solid.solids()) == len(P.ARM_REST_PAD_AT) == 2
    pad_line = _row(bom, "`arm_rest_pad` is one print of its 2 pads")
    assert P.ARM_REST_PAD_BOND in pad_line and "`ARM_REST_PAD_BOND`" in pad_line
    bracket = all_parts["arm_shoulder_bracket"]
    bb = print_bbox(bracket)
    g = mass_report.solid_inertial(bracket.solid, effective_density(bracket)).mass / mass_report.KG_PER_G
    assert (build.part_count("arm_shoulder_bracket"), bracket.material, bracket.print_class) == (1, "ASA", "link")
    walls, infill = P.PRINT_SETTINGS["link"]
    assert (f"| arm_shoulder_bracket | 1 | ASA | {walls} walls, {infill:.0%} infill | {bb.size.X:.1f} x "
            f"{bb.size.Y:.1f} x {bb.size.Z:.1f} | {g:.1f} | `arm/arm_shoulder_bracket_x1.step` |") in bom
    grams = Counter()
    for name, part in all_parts.items():
        each = (P.TWIN_PART_MASSES_G[name] if name in P.TWIN_PART_MASSES_G else
                mass_report.solid_inertial(part.solid, effective_density(part)).mass / mass_report.KG_PER_G)
        grams[part.material] += build.part_count(name) * each
    line = _row(bom, "Filament for one robot")
    assert all(f"{grams[m]:.0f} g of {m}" in line for m in ("PETG", "ASA", "TPU"))
    assert "blade" not in line


@needs_steps
def test_bom_pin_stack_and_the_palms_boss_nuts(all_parts, bom):
    """Jaw B's pin on rows of its own, each naming it: one M3 bolt of twin_jaw.pin_bolt_length() mm, one nyloc, two
    washers; the palm's other nuts, the camera bosses' two (camera ruling C4), and the shoulder bracket's three, one
    on each of the hub's bolts, in the hex nut count; the camera bracket's screws into them and into the camera named
    under the table."""
    n = twin_jaw.pin_bolt_length()
    rows = [_row(bom, f"| M3 x {n} (jaw B's pin) | 1 |"), _row(bom, "| M3 nyloc nut (ISO 10511) | 1 |"),
            _row(bom, "| M3 washer (ISO 7089) |")]
    assert all("the gripper's pin" in r and "gripper_palm" in r for r in rows[:2])
    assert _goes_in(rows[2])["gripper_palm"] == 2 and "the gripper's pin" in bom
    assert sum("washer" in k for k in twin_jaw.pin_stack()) == 2
    hex_row = _row(bom, "| M3 hex nut |")
    assert _goes_in(hex_row)["gripper_palm"] == len(P.CAMERA_BOSSES) == 2
    nuts = fastener_bom(all_parts)[1]
    assert f"| M3 hex nut | {nuts} |" in bom and nuts == sum(_goes_in(hex_row).values())
    assert _goes_in(hex_row)["arm_shoulder_bracket"] == all_parts["arm_shoulder_bracket"].nuts == 3
    assert nuts == fastener_bom(build_all())[1] + len(P.CAMERA_BOSSES) + all_parts["arm_shoulder_bracket"].nuts
    boss, cam = gripper_palm.camera_boss_screw(), wrist_cam_bracket.camera_screw()
    assert _goes_in(_row(bom, f"| M3 x {cam} |"))["wrist_cam_bracket"] == 2
    assert _goes_in(_row(bom, f"| M3 x {boss} |"))["wrist_cam_bracket"] == 2
    assert len(P.CAMERA_BACK_HOLES) == len(P.CAMERA_BOSSES) == 2
    assert (f"`wrist_cam_bracket`: 2 M3 x {cam} into the camera's back holes, 2 M3 x {boss} down into the nuts in "
            "`gripper_palm`'s bosses (2 of the hex nuts)") in bom


@needs_steps
def test_bom_camera_and_its_cable(bom):
    """The wrist camera counted 1, the arm's (unplaced, like its five servos), its model Orbbec's STEP read by
    cad.wrist_camera; and the cable's row: USB 3 A-to-C, at least the route's length in tenths of a metre up, its C end
    right-angle (ruling P14), the head at most P.CAMERA_PLUG_HEAD_T_MAX thick for the +x notch (C1), or an adapter."""
    assert build.arm_unplaced_parts() == Counter({"sts3215": 4, "sts3250": 1, "gemini_336": 1})
    spec = P.VENDOR["gemini_336"]
    assert (f"| gemini_336 | 1 (the arm's: the wrist camera, on `wrist_cam_bracket`) | {spec.mass_g:g} | "
            f"{build.vendor_status()['gemini_336']} | {spec.source} |") in bom
    row = _row(bom, "| USB 3 A-to-C cable |")
    mm = wrist_camera.cable_length_mm()
    assert f"at least {math.ceil(mm / 100) / 10:g} m" in row and f"{mm:.0f} mm" in row
    assert "right-angle" in row and "ruling P14" in row and "adapter" in row and "nothing is bought" in row
    assert f"at most {P.CAMERA_PLUG_HEAD_T_MAX:g} mm thick" in row and "+x notch" in row


@pytest.mark.parametrize("verified", [True, False])
def test_vendor_status_names_the_cameras_step(monkeypatch, verified):
    """The camera's model is Orbbec's STEP, read by cad.wrist_camera (its VENDOR file is "", R1), or its fetch."""
    monkeypatch.setattr(wrist_camera, "verified", lambda: verified)
    text = build.vendor_status()["gemini_336"]
    assert (text == "Orbbec STEP (`cad.wrist_camera`)") == verified
    assert (wrist_camera.FETCH in text) == (not verified)


def test_manifest_lists_the_cameras_step():
    """cad/vendor/MANIFEST.md's row for the camera's STEP: its size and sha256 the ones cad.wrist_camera checks, where
    it came from and when, its licence, and that it stays out of git."""
    text = (build.README.parent / "vendor" / "MANIFEST.md").read_text(encoding="utf-8")
    row = _row(text, "| `gemini_336.step` (")
    assert row.startswith(f"| `gemini_336.step` ({wrist_camera.SIZE} B) |") and f"`{wrist_camera.SHA256}`" in row
    assert "`Gemini336_CAD_Files_V2.0.zip`" in row and "\"Download CAD Files (Gemini 330 Series)\"" in row
    assert "| 2026-12-03 |" in row and "| not stated; not redistributed |" in row and "present; gitignored" in row


@needs_steps
def test_bom_so101_row_names_what_its_mass_holds(bom):
    """The so101 row: the gripper links rebuilt as the twin-jaw gripper with our TPU claws, the wrist camera and its
    bracket; its mass holds the printed rows and the camera's row, said plainly so no one adds them twice (camera C5
    minor #1); the servo and pan-servo sentences kept."""
    row = _row(bom, "| so101 |")
    assert "Fin-Ray" not in row and "twin-jaw" in row
    assert "the gripper links rebuilt as the twin-jaw gripper with our TPU claws" in row
    assert "with the wrist camera and its bracket" in row
    for name in (*so101.TWIN_MESHES, "wrist_cam_bracket", "arm_rest_pad", "gemini_336"):
        assert f"`{name}`" in row, name
    assert "blade" not in row and "claws" in row and "inside this mass" in row and "don't add their mass again" in row
    assert "with their five servos" in row and "its mass counts in the STS3215 row" in row


def test_the_readme_waits_for_the_arm_steps(monkeypatch, capsys, tmp_path):
    """Ruling R37: the README is never written from a fresh clone's files. Without the official STEPs the build makes
    none of the arm's STEP-built parts, the gripper's part rows fail hard (checks.gripper_part_rows), and the build
    stops before it writes anything; bom_markdown itself refuses parts without them, naming the fetch."""
    missing = f"the SO-101 STEPs aren't in cad/vendor/so101/step: {arm.FETCH}"
    monkeypatch.setattr(so101, "official_steps_present", lambda: False)
    monkeypatch.setattr(arm, "official_steps_missing", lambda: missing)
    assert build.arm_step_parts() == {}
    rows = checks.gripper_part_rows()
    assert [r.name for r in rows] == list(checks.GRIPPER_PART_ROWS) and build.blocking(rows) == rows
    monkeypatch.setattr(checks, "run_all", lambda: rows)
    monkeypatch.setattr(build, "OUT_DIR", tmp_path / "out")
    monkeypatch.setattr(build, "README", tmp_path / "README.md")
    assert build.main([]) == 1
    assert "a hard check failed: the build stops" in capsys.readouterr().out
    assert not (tmp_path / "out").exists() and not (tmp_path / "README.md").exists()
    with pytest.raises(FileNotFoundError, match="gripper_palm") as err:
        build.bom_markdown(build_all())
    assert arm.FETCH in str(err.value)


def test_vendor_status_follows_the_files():
    status = build.vendor_status()
    assert set(status) == set(P.VENDOR)
    for name, text in status.items():
        assert text.startswith("STEP") == vendor_parts.load(name).from_step, name


@pytest.mark.parametrize("meshes", ["all", "official", "none"])
@pytest.mark.parametrize("steps", ["", f"the SO-101 STEPs aren't in cad/vendor/so101/step: {arm.FETCH}",
                                   f"the wrist camera's STLs aren't in cad/vendor/so101/assets: {so101.CAMERA_FETCH}"])
def test_so101_status_follows_the_files(tmp_path, monkeypatch, meshes, steps):
    """The SO-101's line: its meshes (the URDF's visuals) or the collision boxes in their place, and its STEPs (the
    arm's checks, the robot's STEP and renders) or what is missing; the way to get whichever is missing: the official
    fetch, or the twin-jaw gripper's STLs with its claws (so101.TWIN_FETCH). The meshes are empty files in
    tmp_path: every one links() names, the official ones alone (no twin parts), or none."""
    names = {m.name for link in so101.links() for m in link.meshes}
    official = names - set(so101.TWIN_MESHES)
    for name in {"all": names, "official": official, "none": set()}[meshes]:
        (tmp_path / f"{name}.stl").write_bytes(b"")
    monkeypatch.setattr(so101, "ASSETS_DIR", tmp_path)
    monkeypatch.setattr(arm, "steps_missing", lambda: steps)
    text = build.so101_status()
    assert ("official meshes" in text) == (meshes == "all") and ("collision boxes" in text) == (meshes != "all")
    assert ("official STEPs" in text) == (not steps) and steps in text
    assert (so101.FETCH in text) == (meshes == "none" or so101.FETCH in steps)
    assert (so101.TWIN_FETCH in text) == (meshes != "all")
    assert "twin-jaw gripper" in text and "Fin-Ray gripper's in the URDF" not in text   # its meshes, or their fetch
    # the twin gripper's meshes present with its claws, or their fetch named
    assert ("with its claws" in text) == (meshes == "all")


def test_the_build_writes_the_sim_visuals(monkeypatch, tmp_path):
    """Step 9: the sim's CAD visuals (cad.sim_visuals) go into OUT_DIR/sim_visuals with the renders, mujoco or not."""
    written = []
    monkeypatch.setattr(build, "OUT_DIR", tmp_path / "out")
    for name, value in {"write_part_steps": [], "write_renders": [], "write_mass_report": "m", "_mass_text": "m",
                        "_stiffness_text": "s", "bom_markdown": ""}.items():
        monkeypatch.setattr(build, name, lambda *a, _v=value, **k: _v)
    monkeypatch.setattr(build, "write_assembly_step", lambda path: path)
    monkeypatch.setattr(build, "_size", lambda path: "x")
    monkeypatch.setattr(build, "write_bom", lambda readme, text: None)
    monkeypatch.setattr(assembly, "arm_note", lambda: "")
    monkeypatch.setattr(checks, "mass_checks", lambda: [])
    monkeypatch.setattr(sim_visuals, "write", lambda out_dir: written.append(out_dir) or out_dir / "visuals.json")
    build._write_all({}, [], build._Clock())
    assert written == [tmp_path / "out" / "sim_visuals"]


def test_build_says_what_models_the_arm(monkeypatch, capsys):
    """The build's first lines give the SO-101's vendor status with the bought parts'."""
    monkeypatch.setattr(checks, "run_all", lambda: [CheckResult("fine", True, "ok", True)])
    assert build.main(["--checks-only"]) == 0
    assert f"    so101: {build.so101_status()}" in capsys.readouterr().out


def test_bom_block_rewritten_between_markers(tmp_path):
    readme = tmp_path / "README.md"
    readme.write_text(f"# Title\n\nbefore\n\n{build.BOM_START}\nold\n{build.BOM_END}\n\nafter\n")
    build.write_bom(readme, "| new |\n")
    text = readme.read_text()
    assert text == f"# Title\n\nbefore\n\n{build.BOM_START}\n| new |\n{build.BOM_END}\n\nafter\n"
    build.write_bom(readme, "| new |\n")
    assert readme.read_text() == text
    readme.write_text("no markers\n")
    with pytest.raises(ValueError):
        build.write_bom(readme, "| new |\n")


def test_readme_has_the_bom_markers():
    text = build.README.read_text(encoding="utf-8")
    assert text.count(build.BOM_START) == 1 and text.count(build.BOM_END) == 1
    assert text.index(build.BOM_START) < text.index(build.BOM_END)


# --- error containment (Minor 3) and the STEP-trimmed prints (R47) ---

def _boom():
    raise ValueError("the femur is 3.00 mm thick, too thin")


def _fine():
    return [CheckResult("fine", True, "ok", True)]


def test_a_gatherer_that_raises_is_a_failing_hard_row(monkeypatch, capsys):
    """run_all turns a gatherer's exception into a hard FAIL row naming it and the error, runs the rest, and the
    table still prints; python -m cad.checks and the build exit 1."""
    monkeypatch.setattr(checks, "CHECKS", [_fine, _boom, _fine])
    rows = checks.run_all()
    assert [r.name for r in rows] == ["fine", "checks ran: _boom", "fine"]
    bad = rows[1]
    assert bad.hard and not bad.ok and bad.value == "raised ValueError: the femur is 3.00 mm thick, too thin"
    assert checks.main() == 1
    out = capsys.readouterr().out
    assert "FAIL  hard  checks ran: _boom" in out and "PASS  hard  fine" in out
    assert build.main(["--checks-only"]) == 1
    assert "hard check failed: checks ran: _boom: raised ValueError" in capsys.readouterr().out


def test_a_part_that_cannot_be_built_fails_the_build(monkeypatch, capsys, tmp_path):
    """build_all raising (a parameter no part can be built with) is logged, the checks still run and print, and the
    build exits 1 and writes nothing."""
    def no_parts():
        raise ValueError("the femur is too thin")
    monkeypatch.setattr(build, "build_all", no_parts)
    monkeypatch.setattr(checks, "CHECKS", [_fine])
    monkeypatch.setattr(build, "OUT_DIR", tmp_path / "out")
    monkeypatch.setattr(build, "README", tmp_path / "README.md")
    assert build.main([]) == 1
    out = capsys.readouterr().out
    assert "parts: building failed, ValueError: the femur is too thin" in out and "PASS  hard  fine" in out
    assert not (tmp_path / "out").exists() and not (tmp_path / "README.md").exists()


def test_the_build_warns_loudly_without_the_trim_step(monkeypatch, capsys):
    """R47: a missing STEP that print parts are trimmed to gets a WARNING line naming their print STEPs; none when
    every such STEP is here."""
    monkeypatch.setattr(vendor_parts, "step_shaped_prints_missing", lambda: {})
    build._warn_step_shaped(build._Clock())
    assert "WARNING" not in capsys.readouterr().out
    monkeypatch.setattr(vendor_parts, "step_shaped_prints_missing",
                        lambda: {"sts3215": vendor_parts.STEP_SHAPED_PRINTS["sts3215"]})
    build._warn_step_shaped(build._Clock())
    out = capsys.readouterr().out
    assert "WARNING, print geometry: STS3215_03a.step isn't in cad/vendor/" in out
    assert "femur_x6.step" in out and "body_top_x1.step" in out and "body_servo_pad_x6.step" in out


# --- the Jetson case's magnet mount (2026-12-06 jetson-case design) ---

@needs_steps
def test_bom_lists_the_magnet_mount(all_parts, bom):
    """The BOM holds the 8 magnets (deck 4 and cover 4), the deck's countersunk M3 x 10s, the deck posts, the cover's
    print line and what isn't listed; the hex nuts include the deck's and the adapter frame's loose nuts."""
    lines = bom.splitlines()
    assert "| 6 x 2 mm N52 disc magnet | 8 | deck 4 (glued, 1 mm proud), Jetson case cover 4 (glued at assembly) |" in lines
    assert "| M3 x 10 countersunk (ISO 10642) | 4 | deck 4 |" in lines
    assert f"| deck_post | 4 | ASA |" in bom and PART_COUNTS["deck_post"] == 4
    cover = next(l for l in lines if jetson_case.OUT_NAME in l)
    assert f"`cad/out/step/{jetson_case.OUT_NAME}`" in cover and "`cad/vendor/orin_case/`" in cover
    assert f"{P.CASE_COVER_MASS_G:g} g" in cover and "base" in cover
    not_listed = next(l for l in lines if l.startswith("Not listed:"))
    assert "epoxy" in not_listed and "foam tape" in not_listed
    assert "countersunk screws (ISO 10642)" in bom

    deck, frame = all_parts["deck"], all_parts["adapter_frame"]
    assert (deck.loose_nuts, frame.loose_nuts) == (10, 8)
    without = {**all_parts, "deck": replace(deck, loose_nuts=0)}
    assert fastener_bom(all_parts)[1] - fastener_bom(without)[1] == deck.loose_nuts * PART_COUNTS["deck"]
    assert f"| M3 hex nut | {fastener_bom(all_parts)[1]} |" in bom
    assert build.countersunk_bom(all_parts) == Counter({10: 4})


def test_case_cover_needs_the_case_download(tmp_path, monkeypatch):
    """Without the user's verified case download the build writes no cover (a clone never has it)."""
    monkeypatch.setattr(jetson_case, "verified", lambda: False)
    assert build.write_case_cover(tmp_path) is None
    assert list(tmp_path.iterdir()) == []


@pytest.mark.skipif(not jetson_case.verified(), reason=f"no case 3MF: {jetson_case.FETCH}")
def test_case_cover_written_with_the_print_steps(tmp_path):
    """With the download, the build writes the magnet cover into the step folder, beside the print STEPs."""
    path = build.write_case_cover(tmp_path)
    assert path == tmp_path / jetson_case.OUT_NAME
    assert zipfile.is_zipfile(path) and "3D/3dmodel.model" in zipfile.ZipFile(path).namelist()


def test_countersunk_bom_multiplies_by_counts():
    part = fake_part(name="deck")
    part.countersunk = [10, 10, 12]
    with patch.dict(PART_COUNTS, {"deck": 2}, clear=True):
        assert build.countersunk_bom({"deck": part}) == Counter({10: 4, 12: 2})
