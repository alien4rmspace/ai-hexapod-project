"""Task 17: the build (python -m cad.build): checks, print STEPs, the mass file (R45), the BOM in the README."""
import json
from collections import Counter
from unittest.mock import patch

import pytest
from build123d import Align, Box, Location, import_step

from cad import arm, assembly, build, checks, finray, mass_report, so101, vendor_parts
from cad import params as P
from cad.build import fastener_bom
from cad.checks import CheckResult
from cad.fasteners import bearing_seat
from cad.part import BuiltPart
from cad.parts import PART_COUNTS, build_all
from hexapod.config import JOINT_NAMES, LEG_NAMES


def fake_part(screws=(), nuts=0, name="femur", solid=None, print_location=None):
    return BuiltPart(name, Box(10, 10, 10) if solid is None else solid, "PETG", "link",
                     Location() if print_location is None else print_location, {}, list(screws), nuts, [])


# --- the brief's tests ---

def test_bom_multiplies_by_counts():
    parts = {"femur": fake_part(screws=[16, 16], nuts=2)}
    with patch.dict(PART_COUNTS, {"femur": 6}, clear=True):
        screws, nuts = fastener_bom(parts)
    assert screws == Counter({16: 12}) and nuts == 12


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


@pytest.mark.parametrize("stale, same, built, here, rewrite", [
    (["params.py changed since it was written"], True, STEP, STEP, True),
    ([], True, STEP, STEP, False),          # OCCT round-off only: leave it, git stays clean
    ([], False, STEP, BOX, False),          # a clone without the vendor STEPs: leave it
    ([], False, STEP, STEP, True),          # the CAD changed outside params.py
    ([], False, STEP, MORE, True),          # a vendor STEP added to cad/vendor/
    ([], False, None, STEP, False),         # sources unrecorded: only the hash decides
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


def test_bom_from_the_cad():
    """The BOM: screws by length and the nuts (the arm base's among them; the arm mount's named on a line of their
    own, with the collar's through-bolts), one 623 per joint, the bought parts as the robot places them (the arm's pan
    STS3215 among them, and the arm's other five servos, bought as 12 V parts) and the SO-101 arm's links, and every printed part
    with its count, material, print settings and STEP."""
    parts = build_all()
    text = build.bom_markdown(parts)
    screws, nuts = fastener_bom(parts)
    for n, k in screws.items():
        assert f"| M3 x {n} | {k} |" in text
    base = parts["arm_base"]
    for n in set(base.screws):                                       # the flange's 4 and the collar's 2 through-bolts
        assert f"arm_base {base.screws.count(n)}" in next(line for line in text.splitlines()
                                                          if line.startswith(f"| M3 x {n} |"))
    assert f"arm_base {base.nuts} |" in next(line for line in text.splitlines() if line.startswith("| M3 hex nut |"))
    arm_nuts = build.arm_mount_nuts()
    assert arm_nuts == P.ARM_MOUNT_HOLES
    assert f"| M3 hex nut | {nuts} |" in text
    assert f"Arm mount: {arm_nuts} of those nuts" in text and "`arm_base`'s 4 screws" in text
    assert f"`arm_base_collar`'s {base.nuts} through-bolts" in text
    assert f"| 623 ball bearing (3 x 10 x 4) | {len(LEG_NAMES) * len(JOINT_NAMES)} |" in text
    placed = Counter(p.kind.split(":", 1)[1] for p in assembly.robot() if p.kind.startswith("vendor:"))
    assert placed["sts3215"] == 13 and placed["sts3250"] == 6                # 12 in the legs, the arm's pan servo
    for name, k in placed.items():
        if name not in ("sts3215", "sts3250"):
            assert f"| {name} | {k} |" in text
    assert build.arm_servo_parts() == Counter({"sts3215": 4, "sts3250": 1})
    assert ("| sts3215 | 17 (12 in the legs; 5 in the arm: shoulder_pan in `arm_base`, elbow_flex, wrist_flex, "
            "wrist_roll, gripper) |") in text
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
        assert (f"| {name} | {PART_COUNTS[name]} | {part.material} | {walls} walls, {infill:.0%} infill |"
                in text), name
        assert f"`{name}_x{PART_COUNTS[name]}.step`" in text
    assert "horn and case screws" in text                            # the supplied servo screws: named, not counted


def test_vendor_status_follows_the_files():
    status = build.vendor_status()
    assert set(status) == set(P.VENDOR)
    for name, text in status.items():
        assert text.startswith("STEP") == vendor_parts.load(name).from_step, name


@pytest.mark.parametrize("meshes", ["all", "official", "none"])
@pytest.mark.parametrize("steps", ["", f"the SO-101 STEPs aren't in cad/vendor/so101/step: {arm.FETCH}",
                                   f"the Fin-Ray gripper's STLs aren't in cad/vendor/so101/assets: {finray.FETCH}"])
def test_so101_status_follows_the_files(tmp_path, monkeypatch, meshes, steps):
    """The SO-101's line: its meshes (the URDF's visuals) or the collision boxes in their place, and its STEPs (the
    arm's checks, the robot's STEP and renders) or what is missing; the way to get whichever is missing: the official
    fetch, the twin-jaw gripper's STLs (so101.TWIN_FETCH), or the Fin-Ray STLs from the user's 3MF (finray.FETCH). The
    meshes are empty files in tmp_path: every one links() names, the official ones alone (no 3MF, no twin parts), or
    none."""
    names = {m.name for link in so101.links() for m in link.meshes}
    official = names - set(so101.FINRAY_MESHES) - set(so101.TWIN_MESHES)
    for name in {"all": names, "official": official, "none": set()}[meshes]:
        (tmp_path / f"{name}.stl").write_bytes(b"")
    monkeypatch.setattr(so101, "ASSETS_DIR", tmp_path)
    monkeypatch.setattr(arm, "steps_missing", lambda: steps)
    text = build.so101_status()
    assert ("official meshes" in text) == (meshes == "all") and ("collision boxes" in text) == (meshes != "all")
    assert ("official STEPs" in text) == (not steps) and steps in text
    assert (so101.FETCH in text) == (meshes == "none" or so101.FETCH in steps)
    assert (finray.FETCH in text) == (meshes != "all" or finray.FETCH in steps)
    assert (so101.TWIN_FETCH in text) == (meshes != "all")
    assert "twin-jaw gripper" in text and "Fin-Ray gripper's in the URDF" not in text   # its meshes, or their fetch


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
    raise ValueError("the lidar mast is 3.00 mm tall, too short")


def _fine():
    return [CheckResult("fine", True, "ok", True)]


def test_a_gatherer_that_raises_is_a_failing_hard_row(monkeypatch, capsys):
    """run_all turns a gatherer's exception into a hard FAIL row naming it and the error, runs the rest, and the
    table still prints; python -m cad.checks and the build exit 1."""
    monkeypatch.setattr(checks, "CHECKS", [_fine, _boom, _fine])
    rows = checks.run_all()
    assert [r.name for r in rows] == ["fine", "checks ran: _boom", "fine"]
    bad = rows[1]
    assert bad.hard and not bad.ok and bad.value == "raised ValueError: the lidar mast is 3.00 mm tall, too short"
    assert checks.main() == 1
    out = capsys.readouterr().out
    assert "FAIL  hard  checks ran: _boom" in out and "PASS  hard  fine" in out
    assert build.main(["--checks-only"]) == 1
    assert "hard check failed: checks ran: _boom: raised ValueError" in capsys.readouterr().out


def test_a_part_that_cannot_be_built_fails_the_build(monkeypatch, capsys, tmp_path):
    """build_all raising (a parameter no part can be built with) is logged, the checks still run and print, and the
    build exits 1 and writes nothing."""
    def no_parts():
        raise ValueError("the lidar mast is too short")
    monkeypatch.setattr(build, "build_all", no_parts)
    monkeypatch.setattr(checks, "CHECKS", [_fine])
    monkeypatch.setattr(build, "OUT_DIR", tmp_path / "out")
    monkeypatch.setattr(build, "README", tmp_path / "README.md")
    assert build.main([]) == 1
    out = capsys.readouterr().out
    assert "parts: building failed, ValueError: the lidar mast is too short" in out and "PASS  hard  fine" in out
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
