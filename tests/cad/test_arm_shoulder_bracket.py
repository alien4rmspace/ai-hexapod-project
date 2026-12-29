"""The new shoulder bracket (spec 5.6 of the 2026-12-10 arm turntable design): the stock Rotation_Pitch_SO101 kept
above arm z TT_BRACKET_CUT_Z with a flange fused under the cut on the hub's top face, its holes and nut pockets at the
hub's bolts; on the shoulder link in the stock bracket's place, with the parts that turn inside the unit; its STLs;
and a fresh clone without the STEPs (Review Focus 3)."""
import math
import struct

import numpy as np
import pytest
from build123d import Align, Box, Cylinder, Location

from cad import arm, so101, turntable, urdf
from cad import params as P
from cad.fasteners import nut_wall_violations
from cad.parts import PART_COUNTS, arm_pan_hub, arm_shoulder_bracket, build_all

needs_steps = pytest.mark.skipif(not so101.official_steps_present(), reason=arm.official_steps_missing())

STOCK = "rotation_pitch_so101_v1"
FAR = 400.0          # mm: a box this wide holds the whole bracket (not a part dimension)


def _vol(shape) -> float:
    """A boolean's volume, 0 for an empty result."""
    return 0.0 if shape is None or not shape.solids() else shape.volume


def _half_space_above(z: float):
    """Everything above arm z `z`, in the stock bracket's mesh frame."""
    box = Box(FAR, FAR, FAR, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Location((0.0, 0.0, z)))
    return box.moved(turntable.arm_to_mesh(STOCK))


def _in_arm_frame(shape):
    """A shape in the stock bracket's mesh frame, in the arm frame."""
    return shape.moved(turntable.arm_to_mesh(STOCK).inverse())


def _zcyl(r: float, z0: float, z1: float, x: float = 0.0, y: float = 0.0):
    return Cylinder(r, z1 - z0, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Location((x, y, z0)))


def _rotation(loc: Location) -> np.ndarray:
    t = loc.wrapped.Transformation()
    return np.array([[t.Value(i, j) for j in (1, 2, 3)] for i in (1, 2, 3)])


@needs_steps
def test_stock_interface_kept():
    """Spec 5.6: every face above the cut is the stock bracket's: half a millimetre over it, the new bracket is the
    stock one, nothing taken and nothing added."""
    stock = arm.step_solid(STOCK)                 # not a copy: the bracket keeps its faces (_stock_kept)
    new = arm_shoulder_bracket.build().solid
    above = _half_space_above(P.TT_BRACKET_CUT_Z + 0.5)
    assert _vol(stock & above) == pytest.approx(_vol(new & above), abs=1.0)
    assert _vol((stock & above) - new) < 1.0


@needs_steps
def test_flange_meets_the_hub():
    """The flange's underside is the bracket's lowest face, on the hub's top (TT_HUB_TOP_Z, a flange's thickness under
    the cut), flat over the hub's top and the clamp ring's ribs all the way round (the ring turns on the hub); an M3
    hole through it at each hub bolt, clear of the stock bracket up past the hub's M3 x 10's tip; the nut's pocket
    M3_NUT_DEPTH deep in its top face, walled, with its way in from the side free."""
    part = arm_shoulder_bracket.build()
    solid = _in_arm_frame(part.solid)
    z_bot, z_cut = P.TT_BRACKET_CUT_Z - P.TT_FLANGE_T, P.TT_BRACKET_CUT_Z
    pz = P.BODY_TOP_Z + P.ARM_BASE_PAN_Z
    assert solid.bounding_box().min.Z == pytest.approx(z_bot, abs=1e-6)        # nothing lower
    assert z_bot == pytest.approx(P.TT_HUB_TOP_Z - pz, abs=1e-9)

    # flat: a 0.1 mm slab on the underside out to the ring's ribs (and its slip), but for the bolts' holes
    r = (P.TT_CLAMP_D + P.FIT_SLIP) / 2
    assert r >= P.TT_CLAMP_D / 2
    slab = _zcyl(r, z_bot, z_bot + 0.1)
    holes = 0.1 * math.pi * (P.M3_CLEAR / 2) ** 2 * len(turntable.hub_bolts())
    assert _vol(solid & slab) == pytest.approx(slab.volume - holes, rel=1e-3)

    # the bolts: the M3 x 10, head on the web's underside, clears the bracket from under the flange to its tip
    tip = P.TT_HUB_TOP_Z - P.TT_CLAMP_T + arm_pan_hub.bolt_screw() - pz
    assert tip == pytest.approx(z_cut + 2.0, abs=1e-9)
    assert part.screws == [] and part.nuts == len(turntable.hub_bolts()) == len(part.nut_pockets) == 3
    for (x, y), pocket in zip(turntable.hub_bolts(), part.nut_pockets):
        assert _vol(solid & _zcyl(P.M3_D / 2, z_bot - 1.0, tip + 1.0, x, y)) < 1e-6
        at = turntable.arm_to_mesh(STOCK).inverse() * pocket        # the pocket's opening, arm frame
        assert (at.position - (x, y, z_cut)).length < 1e-6
        assert (at * Location((0, 0, 1))).position.Z == pytest.approx(z_cut - 1.0, abs=1e-6)   # +z down, in
        # the nut, M3_NUT_DEPTH under the top face on the pocket's floor, clears the bracket
        nut = _zcyl(P.M3_NUT_AF / 2, z_cut - P.M3_NUT_DEPTH + 0.01, z_cut - P.M3_NUT_DEPTH + P.M3_NUT_H, x, y)
        assert _vol(solid & nut) < 1e-6
    for way in arm_shoulder_bracket.nut_ways():
        assert _vol(solid & way) < 1e-6
    assert nut_wall_violations(part.solid, part.nut_pockets) == []


@needs_steps
def test_flange_outline_covers_the_cut():
    """The flange's outline holds the stock bracket's section at the cut (the kept web stands wholly on it), and reaches
    no further than that section ahead and the ribs' disc behind and beside (its box is theirs: their convex hull)."""
    part = arm_shoulder_bracket.build()
    solid = _in_arm_frame(part.solid)
    z_cut = P.TT_BRACKET_CUT_Z
    stock = _in_arm_frame(arm.step_solid(STOCK))
    under = Box(FAR, FAR, 0.1, align=(Align.CENTER, Align.CENTER, Align.MAX)).moved(Location((0.0, 0.0, z_cut)))
    over = Box(FAR, FAR, 0.1, align=(Align.CENTER, Align.CENTER, Align.MIN)).moved(Location((0.0, 0.0, z_cut)))
    section = _vol(stock & over)
    assert section > 0.0
    flange_top = (solid & under)
    lifted = flange_top.moved(Location((0.0, 0.0, 0.1)))
    assert _vol((stock & over) - lifted) < 1e-3                 # the section stands on the flange
    bb = flange_top.bounding_box()
    sb = (stock & over).bounding_box()
    r = (P.TT_CLAMP_D + P.FIT_SLIP) / 2
    assert bb.max.X == pytest.approx(sb.max.X, abs=1e-6) and bb.min.X == pytest.approx(-r, abs=1e-6)
    assert max(abs(bb.min.Y), abs(bb.max.Y)) == pytest.approx(r, abs=1e-6)


@needs_steps
def test_flange_clears_the_housing():
    """The flange is the lowest thing that turns outside the hub: the fixed housing stays ARM_SWEEP_CLEAR under it at
    every pan angle (a turn about the pan axis keeps heights)."""
    from cad.parts import arm_pan_housing
    solid = _in_arm_frame(arm_shoulder_bracket.build().solid)
    housing = arm_pan_housing.build().solid
    assert solid.bounding_box().min.Z - housing.bounding_box().max.Z >= P.ARM_SWEEP_CLEAR


def test_turntable_meshes_are_the_bracket_and_the_turning_parts():
    assert so101.TURNTABLE_MESHES == ("arm_shoulder_bracket", *turntable.TURNING_PARTS)
    assert "python -m cad.turntable" in so101.TURNTABLE_FETCH


def test_turning_parts_sit_at_the_arm_frame():
    """R2: so101 is stdlib-only, so it places the turning parts' meshes from the XML (pos 0, the shoulder body's quat
    conjugated); that pose is the arm frame's in the shoulder link, `link_locations(0)["shoulder"].inverse() *
    pan_output()`, to 1e-6 mm and 1e-9."""
    want = arm.link_locations([0.0] * len(so101.joint_names()))[arm.SHOULDER].inverse() * arm.pan_output()
    shoulder = next(l for l in so101.links() if l.name == arm.SHOULDER)
    placed = [m for m in shoulder.meshes if m.name in turntable.TURNING_PARTS]
    assert sorted(m.name for m in placed) == sorted(turntable.TURNING_PARTS)
    for m in placed:
        assert not m.collision
        got = arm.frame(m.pos, m.quat)
        assert (got.position - want.position).length < 1e-6
        assert np.abs(_rotation(got) - _rotation(want)).max() < 1e-9
        to_mesh = turntable.arm_to_mesh(m.name)                    # the arm frame is the part's own
        assert to_mesh.position.length < 1e-6 and np.abs(_rotation(to_mesh) - np.eye(3)).max() < 1e-9


def test_shoulder_bracket_takes_the_stock_pose():
    """The bracket's entries are the stock bracket's, renamed: same poses, same classes (a visual and a collision)."""
    official = next(l for l in so101.official_links() if l.name == arm.SHOULDER)
    shoulder = next(l for l in so101.links() if l.name == arm.SHOULDER)
    stock = [(m.pos, m.quat, m.collision) for m in official.meshes if m.name == STOCK]
    assert len(stock) == 2
    assert [(m.pos, m.quat, m.collision) for m in shoulder.meshes if m.name == "arm_shoulder_bracket"] == stock
    others = [m for m in official.meshes if m.name != STOCK]
    assert [m for m in shoulder.meshes if m.name not in so101.TURNTABLE_MESHES] == others
    assert shoulder.meshes == so101.turntable_meshes()


@needs_steps
def test_shoulder_link_carries_the_new_bracket():
    names = [m.name for m in next(l for l in so101.links() if l.name == "shoulder").meshes]
    assert "rotation_pitch_so101_v1" not in names and "arm_shoulder_bracket" in names
    assert all(n in names for n in turntable.TURNING_PARTS)


@needs_steps
def test_mesh_solids_and_placements():
    """arm.mesh_solid builds the bracket from its module and each turning part from turntable.part_solid; the
    shoulder's placements count them all as solids, the bracket once (its visual and collision entries share a pose)."""
    assert arm.mesh_solid("arm_shoulder_bracket").volume == pytest.approx(arm_shoulder_bracket.build().solid.volume)
    for name in turntable.TURNING_PARTS:
        got, want = arm.mesh_solid(name), turntable.part_solid(name)
        assert got.volume == pytest.approx(want.volume)
        assert (got.center() - want.center()).length < 1e-6
    labels = [label for label, _ in arm._placements(arm._links()[arm.SHOULDER])]
    assert all(labels.count(n) == 1 for n in so101.TURNTABLE_MESHES) and STOCK not in labels


@needs_steps
def test_bracket_part_record():
    """ARM_MATERIAL (ASA) at the "link" class, one solid, printed upright (the arm frame moved, not turned) on its flange's
    underside, inside the bed."""
    from cad.part import fits_bed
    part = arm_shoulder_bracket.build()
    assert (part.name, part.material, part.print_class) == ("arm_shoulder_bracket", "ASA", "link")
    assert len(part.solid.solids()) == 1
    assert fits_bed(part)
    upright = part.print_location * turntable.arm_to_mesh(STOCK)       # the arm frame in the print pose
    assert np.abs(_rotation(upright) - np.eye(3)).max() < 1e-9
    assert upright.position.Z == pytest.approx(-(P.TT_BRACKET_CUT_Z - P.TT_FLANGE_T), abs=1e-6)


def test_main_without_steps_names_the_fetch(monkeypatch, tmp_path, capsys):
    """`python -m cad.turntable` without the official STEPs names what's missing and how to fetch it, returns 1 and
    writes nothing."""
    monkeypatch.setattr(so101, "STEP_DIR", tmp_path / "step")
    monkeypatch.setattr(so101, "ASSETS_DIR", tmp_path / "assets")
    assert turntable.main([]) == 1
    missing = arm.official_steps_missing()
    assert missing and missing in capsys.readouterr().out
    assert not list(tmp_path.rglob("*.stl"))


def _stl_box(path) -> tuple[np.ndarray, np.ndarray]:
    """A binary STL's vertex bounding box (min, max), in its own units."""
    data = path.read_bytes()
    n = struct.unpack_from("<I", data, 80)[0]
    assert len(data) == 84 + 50 * n, path
    rec = np.dtype([("normal", "<f4", 3), ("v", "<f4", (3, 3)), ("attr", "<u2")])
    v = np.frombuffer(data, dtype=rec, count=n, offset=84)["v"].reshape(-1, 3).astype(float)
    return v.min(axis=0), v.max(axis=0)


@needs_steps
def test_turntable_stls_are_current():
    """Each TURNTABLE_MESHES STL in so101.ASSETS_DIR (python -m cad.turntable writes them, in m, each in its mesh
    frame) spans its solid's (arm.mesh_solid) bounding box over 1000 to within the mesh's deflection,
    urdf.VISUAL_TOL[0] / 1000 m (as test_twin_jaw's)."""
    tol, slack = urdf.VISUAL_TOL[0] / 1000, 1e-6
    for name in so101.TURNTABLE_MESHES:
        path = so101.ASSETS_DIR / f"{name}.stl"
        assert path.is_file(), f"{path} is missing: {so101.TURNTABLE_FETCH}"
        lo, hi = _stl_box(path)
        box = arm.mesh_solid(name).bounding_box()
        want_lo, want_hi = np.array(tuple(box.min)) / 1000, np.array(tuple(box.max)) / 1000
        spans = (np.all(lo >= want_lo - slack) and np.all(lo <= want_lo + tol + slack)
                 and np.all(hi <= want_hi + slack) and np.all(hi >= want_hi - tol - slack))
        assert spans, f"{path.name} spans {lo}..{hi} m, the part {want_lo}..{want_hi}: stale, {so101.TURNTABLE_FETCH}"


@pytest.mark.skipif(not so101.assets_present(), reason=so101.assets_missing())
def test_assets_missing_names_the_turntable_fetch(monkeypatch, tmp_path):
    """Without the turntable's STLs the assets aren't present, and assets_missing names TURNTABLE_FETCH, once (the
    SO-101's meshes clause leaves them out), as test_so101's rest pad test."""
    for stl in so101.ASSETS_DIR.glob("*.stl"):
        if stl.stem not in so101.TURNTABLE_MESHES:
            (tmp_path / stl.name).write_bytes(stl.read_bytes())
    monkeypatch.setattr(so101, "ASSETS_DIR", tmp_path)
    assert not so101.assets_present()
    missing = so101.assets_missing()
    assert so101.TURNTABLE_FETCH in missing and missing.count(so101.TURNTABLE_FETCH) == 1
    assert so101.FETCH not in missing and so101.CAMERA_FETCH not in missing


def test_build_all_needs_no_steps(tmp_path, monkeypatch):     # Review Focus 3
    monkeypatch.setattr(so101, "STEP_DIR", tmp_path)            # a clone without the STEPs
    assert arm.official_steps_missing() != ""
    assert "arm_shoulder_bracket" not in PART_COUNTS            # build_all() never asks for it
    assert set(build_all()) == set(PART_COUNTS)
    with pytest.raises(FileNotFoundError):
        arm_shoulder_bracket.build.__wrapped__()                # uncached: build() is functools.cache'd
    assert next(l for l in so101.links() if l.name == "shoulder").inertial   # parsing needs no STEP
