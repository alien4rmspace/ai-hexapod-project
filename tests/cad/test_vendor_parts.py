import math

import pytest
from build123d import Align, Cylinder, Location

from cad import params as P
from cad import vendor_parts

SERVOS = {"sts3215": P.STS3215_GEOM, "sts3250": P.STS3250_GEOM}


def _housing(name, solid):
    """The housing alone: a servo loses what stands above its top inside the horn diameter,
    what hangs below its bottom under the output axis (rear boss and idler horn) and the
    cable connectors below its bottom."""
    g = SERVOS.get(name)
    if g is None:
        return solid
    r, h = g.horn_d / 2 + 0.5, g.body[2]
    top = (Align.CENTER, Align.CENTER, Align.MIN)
    bottom = (Align.CENTER, Align.CENTER, Align.MAX)
    horn = Cylinder(r, 50, align=top)
    rear = Cylinder(r, 50, align=bottom).moved(Location((0, 0, -h)))
    cables = Cylinder(10, 50, align=bottom).moved(Location((g.cable_exit[0], g.cable_exit[1], -h)))
    return solid - horn - rear - cables


def test_missing_step_falls_back_to_box(tmp_path, monkeypatch, request):
    monkeypatch.setattr(vendor_parts, "VENDOR_DIR", tmp_path)
    vendor_parts.load.cache_clear()
    request.addfinalizer(vendor_parts.load.cache_clear)  # don't leave the box cached for later tests
    vp = vendor_parts.load("sts3215")
    assert not vp.from_step and vp.mass_g == 55.0
    s = vp.solid.bounding_box().size
    assert (s.X, s.Y, s.Z) == pytest.approx(P.STS3215_GEOM.body, abs=0.01)


@pytest.mark.parametrize("name", ["sts3215", "sts3250"])
def test_step_matches_datasheet(name):
    vp = vendor_parts.load(name)
    if not vp.from_step:
        pytest.skip(f"{name}: no STEP yet")
    s = _housing(name, vp.solid).bounding_box().size
    assert (s.X, s.Y, s.Z) == pytest.approx(P.VENDOR[name].size, abs=0.5)


def test_servo_frame_convention():
    vp = vendor_parts.load("sts3215")
    far_end = P.STS3215_GEOM.body[0] - P.STS3215_GEOM.shaft_from_end
    assert not vp.solid.is_inside((far_end - 5, 0, 1)) and vp.solid.is_inside((5, 0, -5))
    assert vp.solid.bounding_box().min.X == pytest.approx(-P.STS3215_GEOM.shaft_from_end, abs=0.5)


def test_sts3215_geom_matches_step():
    vp = vendor_parts.load("sts3215")
    if not vp.from_step:
        pytest.skip("sts3215: no STEP yet")
    g, s = P.STS3215_GEOM, vp.solid
    # horn: top face at horn_h, rim at horn_d / 2
    r = g.horn_d / 2
    assert s.is_inside((r - 1, 0, g.horn_h - 0.2)) and not s.is_inside((r - 1, 0, g.horn_h + 0.2))
    assert not s.is_inside((r + 0.5, 0, g.horn_h - 0.2))
    # horn bolt holes on the bolt circle (at 45 deg to x in this STEP), horn material either side
    for k in range(g.horn_bolts):
        a = math.radians(45 + 360 / g.horn_bolts * k)
        for rr, solid in ((g.horn_bolt_circle / 2, False), (g.horn_bolt_circle / 2 + 2, True)):
            assert s.is_inside((rr * math.cos(a), rr * math.sin(a), g.horn_h - 0.5)) is solid
    # case holes: open 0.5 mm into the hole, housing material one hole diameter beside it
    for x, y, z in g.case_holes:
        dz = -0.5 if z > -g.body[2] / 2 else 0.5
        assert not s.is_inside((x, y, z + dz))
        assert s.is_inside((x + g.case_hole_d, y, z + dz))
    # cable exit: mouth of the connector recess in the bottom cover, between the two connectors
    x, y, z = g.cable_exit
    assert not s.is_inside((x, y, z + 0.5)) and not s.is_inside((x, y, z - 0.5))  # recess, open below
    assert s.is_inside((x + 4, y, z + 0.5))                                        # cover on its far-end side
    for py in (-7.6, -5.2, -2.8, 2.8, 5.2, 7.6):                                   # connector pins below it
        assert s.is_inside((x, y + py, z - 1))


def test_vendor_sizes():
    assert P.VENDOR["sts3215"].size == P.STS3215_GEOM.body
    assert P.VENDOR["sts3250"].size == P.STS3250_GEOM.body
    assert P.VENDOR["sts3250"].file == "" and "unverified" in P.VENDOR["sts3250"].source
    assert P.VENDOR["jetson"].file == "" and "wanted as is" in P.VENDOR["jetson"].source   # the case's inside
    assert P.VENDOR["battery"].size == (P.BATT_L, P.BATT_W, P.BATT_H)


def test_unknown_part():
    with pytest.raises(KeyError):
        vendor_parts.load("nope")


# --- the guard on the way in (Minor 9) and the prints trimmed to a STEP (R47) ---

def _spec(file: str) -> P.VendorSpec:
    return P.VENDOR["jetson"]._replace(file=file)


def test_a_multi_solid_step_is_fused_into_one(tmp_path):
    from build123d import Box, Compound, export_step
    a, b = Box(10, 10, 10), Box(10, 10, 10).moved(Location((5, 0, 0)))          # overlapping: 1500 mm^3 together
    export_step(Compound([a, b]), tmp_path / "two.step")
    with pytest.warns(UserWarning, match="two.step: 2 solids in the STEP, fused into one"):
        vp = vendor_parts._load("jetson", _spec("two.step"), tmp_path)
    assert vp.from_step and len(vp.solid.solids()) == 1
    assert vp.solid.volume == pytest.approx(1500.0, rel=1e-6)


def test_a_step_of_apart_solids_keeps_the_largest(tmp_path):
    from build123d import Box, Compound, export_step
    small, big = Box(10, 10, 10), Box(20, 20, 20).moved(Location((100, 0, 0)))
    export_step(Compound([small, big]), tmp_path / "apart.step")
    with pytest.warns(UserWarning, match="apart.step: 2 solids .* the largest"):
        solid = vendor_parts.step_solid(tmp_path / "apart.step")
    assert len(solid.solids()) == 1 and solid.volume == pytest.approx(8000.0, rel=1e-6)


def test_a_step_without_a_solid_falls_back_to_the_box(tmp_path):
    from build123d import Box, Shell, export_step
    export_step(Shell(Box(10, 10, 10).faces()[:3]), tmp_path / "shell.step")   # an open shell: no volume
    with pytest.warns(UserWarning, match="shell.step: no solid with volume"):
        vp = vendor_parts._load("jetson", _spec("shell.step"), tmp_path)
    assert not vp.from_step
    s = vp.solid.bounding_box().size
    assert (s.X, s.Y, s.Z) == pytest.approx(P.VENDOR["jetson"].size, abs=1e-6)
    assert vp.solid.volume > 0                                   # cad.mass_report's density divides by it


def test_step_shaped_prints_are_the_ones_the_step_trims(tmp_path):
    """R47: built without any vendor STEP (cad/vendor/ pointed at an empty folder, in a fresh process so this
    session's cached parts stay as they are), exactly the printed parts STEP_SHAPED_PRINTS lists for the STEPs here
    change."""
    import json
    import subprocess
    import sys
    import textwrap
    from pathlib import Path
    from cad.parts import build_all
    here = {name for name in vendor_parts.STEP_SHAPED_PRINTS if vendor_parts.load(name).from_step}
    if not here:
        pytest.skip("no vendor STEP that printed parts are trimmed to is in cad/vendor/")
    code = textwrap.dedent("""
        import json, sys
        from pathlib import Path
        from cad import vendor_parts
        vendor_parts.VENDOR_DIR = Path(sys.argv[1])
        from cad.parts import build_all
        print(json.dumps({name: part.solid.volume for name, part in build_all().items()}))
    """)
    repo = Path(__file__).resolve().parents[2]
    res = subprocess.run([sys.executable, "-c", code, str(tmp_path)], cwd=repo, capture_output=True, text=True,
                         timeout=600)
    assert res.returncode == 0, res.stderr
    boxed = json.loads(res.stdout.strip().splitlines()[-1])
    stepped = {name: part.solid.volume for name, part in build_all().items()}
    changed = {name for name, v in stepped.items() if abs(v - boxed[name]) > P.COLLISION_VOL}
    assert changed == {p for name in here for p in vendor_parts.STEP_SHAPED_PRINTS[name]}


def test_step_shaped_text_names_the_print_steps(monkeypatch):
    """R47: with the STS3215 STEP missing, the row and the build's loud line name the print STEPs that change."""
    assert set(vendor_parts.STEP_SHAPED_PRINTS["sts3215"]) == {"femur", "body_top", "body_servo_pad"}
    monkeypatch.setattr(vendor_parts, "step_shaped_prints_missing",
                        lambda: {"sts3215": vendor_parts.STEP_SHAPED_PRINTS["sts3215"]})
    text = vendor_parts.step_shaped_text()
    assert "STS3215_03a.step isn't in cad/vendor/" in text
    for name in ("femur_x6.step", "body_top_x1.step", "body_servo_pad_x6.step"):
        assert name in text
