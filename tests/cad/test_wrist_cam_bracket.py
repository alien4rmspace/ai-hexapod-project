"""The wrist camera's bracket and the palm's two bosses (Task C4 of the 2026-12-03 wrist-camera plan; spec C2, C5,
[M6], [M8]; rulings P2, P3, P14, P17): the printed part, its holes and screws, its clearances from the jaws and the
wrist, the rays it must not hide, its strength at 5 g and its STL."""
import math
import struct

import numpy as np
import pytest
from build123d import Axis, Face, Plane, Vector
from pytest import approx

from cad import arm, checks, so101, twin_jaw, wrist_camera
from cad import params as P
from cad.finray_fit import _mesh_of, mesh_distance
from cad.parts import PART_COUNTS, gripper_palm, wrist_cam_bracket

needs_steps = pytest.mark.skipif(not so101.official_steps_present(), reason=arm.official_steps_missing())
needs_camera = pytest.mark.skipif(bool(wrist_camera.missing()), reason=wrist_camera.missing())
STL = so101.ASSETS_DIR / "wrist_cam_bracket.stl"


def _tris() -> np.ndarray:
    """The bracket (its solid tessellated in the gripper frame: its mesh pose is the identity) and its four screws'
    heads (wrist_camera.bracket_tris at the stored pose; ruling P19), mm."""
    return wrist_camera.bracket_tris(wrist_camera.stored_pose())


def _on_axis(axis: Axis, point) -> float:
    """mm: how far point lies from the axis's line."""
    p, d = np.array(tuple(axis.position)), np.array(tuple(axis.direction))
    return float(np.linalg.norm(np.cross(np.asarray(point, dtype=float) - p, d)))


# --- the part's record ---

def test_bracket_is_a_printed_part():
    """cad.build builds it and lists it in the BOM: one, ASA (the user's print, 2026-12-07), one solid; its nuts are
    the palm's."""
    part = wrist_cam_bracket.build()
    assert PART_COUNTS["wrist_cam_bracket"] == 1
    assert (part.name, part.material) == ("wrist_cam_bracket", "ASA")
    assert part.solid.is_valid and len(part.solid.solids()) == 1
    assert part.nuts == 0 and part.nut_pockets == []


@needs_steps
def test_bracket_prints_like_the_palm():
    """Ruling R10: the palm's print class."""
    assert wrist_cam_bracket.build().print_class == gripper_palm.build().print_class


def test_bracket_holes_on_the_camera():
    """The datums camera_hole_* lie on the camera's back holes at the stored pose, along its optical axis; boss_* on
    P.CAMERA_BOSSES, along +y."""
    part = wrist_cam_bracket.build()
    m = wrist_camera.pose_matrix(wrist_camera.stored_pose())
    for k, hole in enumerate(P.CAMERA_BACK_HOLES):
        axis = part.datums[f"camera_hole_{k}"]
        want = m[:3, :3] @ np.asarray(hole) + m[:3, 3]
        assert isinstance(axis, Axis)
        assert tuple(axis.position) == approx(tuple(want), abs=0.01), k
        assert tuple(axis.direction) == approx(tuple(m[:3, 2]), abs=1e-9), k
    for k, boss in enumerate(P.CAMERA_BOSSES):
        axis = part.datums[f"boss_{k}"]
        assert isinstance(axis, Axis)
        assert tuple(axis.position) == approx(boss, abs=0.01), k
        assert tuple(axis.direction) == approx((0.0, 1.0, 0.0), abs=1e-9), k


def test_holes_fit_the_users_camera():
    """The user's camera: its back holes 46 mm apart (their test plate fitted at 46 on 2026-12-07; Orbbec's STEP and
    drawing say 45)."""
    assert P.CAMERA_HOLE_SPACING == approx(46.0)
    assert P.CAMERA_BACK_HOLES[1][0] - P.CAMERA_BACK_HOLES[0][0] == approx(P.CAMERA_HOLE_SPACING, abs=1e-9)


def _camera_point(m: np.ndarray, x: float, y: float, z: float) -> Vector:
    """A camera-frame point (mm) in the gripper frame, at the pose matrix m."""
    return Vector(*(m[:3, :3] @ np.array([x, y, z]) + m[:3, 3]))


def test_plate_is_thick_with_sunk_heads():
    """The user's call (2026-12-07): the plate CAMERA_PLATE_T (5 mm) thick, so the web joins it on more, and the camera
    screws' heads sunk CAMERA_HEAD_SINK into it, so the plate and the heads stand no taller than the search's slab
    (CAMERA_BRACKET_T + M3_HEAD_H) and the camera keeps its pose. Each head seats on its counterbore's floor,
    CAMERA_BRACKET_T off the camera's back face; the plate is whole across its thickness between the holes."""
    assert P.CAMERA_PLATE_T == approx(5.0)
    assert P.CAMERA_HEAD_SINK == approx(P.CAMERA_PLATE_T - P.CAMERA_BRACKET_T)
    assert P.CAMERA_PLATE_T <= P.CAMERA_BRACKET_T + P.M3_HEAD_H
    solid = wrist_cam_bracket.build().solid
    m = wrist_camera.pose_matrix(wrist_camera.stored_pose())
    back = P.CAMERA_BACK_HOLES[0][2]
    cb = (P.M3_HEAD_D + P.FIT_SLIP) / 2
    sink = back - P.CAMERA_BRACKET_T - P.CAMERA_HEAD_SINK / 2          # camera z: halfway down the counterbore
    under = back - P.CAMERA_BRACKET_T / 2                             # camera z: halfway through the plate under it
    for x, y, _ in P.CAMERA_BACK_HOLES:
        r = (P.M3_CLEAR / 2 + cb) / 2                                 # between the hole's wall and the counterbore's
        assert not solid.is_inside(_camera_point(m, x + r, y, sink)), ("counterbore open", x)
        assert solid.is_inside(_camera_point(m, x + r, y, under)), ("seat under the head", x)
        assert not solid.is_inside(_camera_point(m, x, y, under)), ("hole open", x)
        assert solid.is_inside(_camera_point(m, x + cb + 0.25, y, sink)), ("counterbore walled", x)
    for z in (back - 0.25, back - P.CAMERA_PLATE_T + 0.25):
        assert solid.is_inside(_camera_point(m, 0.0, P.CAMERA_BACK_HOLES[0][1], z)), ("plate between the holes", z)
    assert not solid.is_inside(_camera_point(m, 0.0, P.CAMERA_BACK_HOLES[0][1], back - P.CAMERA_PLATE_T - 0.25))


def test_camera_screws_never_bottom_out():
    """Two M3 x 6 into the camera's threads, no longer than the plate under the head and the thread; the two boss
    screws reach through the foot and the boss's top wall into the nut (cad.fasteners.screw_length)."""
    part = wrist_cam_bracket.build()
    assert sorted(part.screws)[:2] == [6, 6] and 6 - P.CAMERA_BRACKET_T <= P.CAMERA_HOLE_THREAD
    assert len(part.screws) == 4 and sorted(part.screws)[2:] == [gripper_palm.camera_boss_screw()] * 2


@needs_steps
def test_palm_carries_the_bosses():
    """[M6]: the palm stands a boss at each P.CAMERA_BOSSES point, solid CAMERA_BOSS_H / 2 out along its axis (the
    screw's hole is blind, in the boss's top half); its nuts are the pin's nyloc and the bosses' two, every slot
    walled; the bracket's holes are walled (cad.checks.part_checks' rows)."""
    palm = gripper_palm.build()
    solid = palm.solid.moved(twin_jaw.palm_location())
    for x, y, z in P.CAMERA_BOSSES:
        assert solid.is_inside(Vector(x, y + P.CAMERA_BOSS_H / 2, z)), (x, y, z)
    assert palm.nuts == 3 and len(palm.nut_pockets) == 3
    rows = {r.name: r for r in checks.part_checks()}
    for name in ("nut walls: gripper_palm", "walls: wrist_cam_bracket"):
        assert rows[name].ok, (name, rows[name].value)


# --- clearances (spec C5; rulings P2, P3) ---

@needs_camera
def test_bosses_clear_the_wrist_and_jaws():
    """Ruling P3: the bosses alone (gripper_palm.camera_bosses, tessellated in the gripper frame) stand ARM_STOW_CLEAR
    off the wrist over the roll's range and off both fingers over the gripper's."""
    tris = _mesh_of(gripper_palm.camera_bosses())
    roll = wrist_camera.wrist_roll_clearance_mm(tris)
    jaw = wrist_camera.jaw_clearance_mm(tris)
    assert roll >= P.ARM_STOW_CLEAR, roll
    assert jaw[0] >= P.ARM_STOW_CLEAR, jaw


@needs_camera
def test_package_carries_the_screws_heads():
    """Ruling P19: camera_package's "part" carries the bracket's four screws' heads (bracket_tris), so the tests below
    hold them too: each boss screw's head M3_HEAD_D square and M3_HEAD_H tall on the foot's outer face (the bosses'
    tops + CAMERA_BRACKET_T) on its boss's axis."""
    pose = wrist_camera.stored_pose()
    points = [t.reshape(-1, 3) for t in (wrist_camera.bracket_tris(pose), wrist_camera.camera_package(pose, "part"))]
    foot, r = P.CAMERA_BOSSES[0][1] + P.CAMERA_BOSS_H + P.CAMERA_BRACKET_T, P.M3_HEAD_D / 2
    for x, _, z in P.CAMERA_BOSSES:
        for corner in ((x - r, foot, z - r), (x + r, foot + P.M3_HEAD_H, z + r)):
            for pts in points:
                assert np.isclose(pts, corner, rtol=0.0, atol=1e-9).all(axis=1).any(), (x, corner)
    with pytest.raises(ValueError, match="stored pose"):
        wrist_camera.bracket_tris(wrist_camera.make_pose(1, -1, 10.0, (-0.5, 70.0, 20.0)))


@needs_camera
def test_camera_clears_both_jaws():
    """The camera with its bracket, its screws' heads, plug and cable (camera_package's "part") clears both jaws by
    ARM_STOW_CLEAR at every degree of gripper_degrees(), its ends included."""
    got = wrist_camera.jaw_clearance_mm(wrist_camera.camera_package(wrist_camera.stored_pose(), "part"))
    assert got[0] >= P.ARM_STOW_CLEAR, got


@needs_camera
def test_camera_clears_the_wrist_at_every_roll():
    """... and the wrist by ARM_STOW_CLEAR over the roll joint's range (ruling P2)."""
    got = wrist_camera.wrist_roll_clearance_mm(wrist_camera.camera_package(wrist_camera.stored_pose(), "part"))
    assert got >= P.ARM_STOW_CLEAR, got


@needs_camera
def test_bracket_under_the_package_top():
    """[M6]: nothing of the bracket or its screws' heads rises over the search's slab package (itself under the flex
    axis)."""
    pose = wrist_camera.stored_pose()
    part = wrist_camera.camera_package(pose, "part", cable=False)[..., 2].max()
    slab = wrist_camera.camera_package(pose, cable=False)[..., 2].max()
    assert part <= slab + 1e-6, (part, slab)


@needs_camera
def test_bracket_leaves_the_plug_room():
    """Ruling P14: the bracket and its screws' heads don't meet the right-angle plug's head or the cable's run."""
    head, run = wrist_camera.plug_tris(wrist_camera.stored_pose())
    tris = _tris()
    assert mesh_distance(tris, head) > 0.0
    assert mesh_distance(tris, run) > 0.0


def test_part_package_needs_the_stored_pose():
    """The bracket is built for the stored pose: camera_package's "part" refuses any other, and an unknown bracket."""
    other = wrist_camera.make_pose(1, -1, 10.0, (-0.5, 70.0, 20.0))
    with pytest.raises(ValueError, match="stored pose"):
        wrist_camera.camera_package(other, "part")
    with pytest.raises(ValueError, match="bracket"):
        wrist_camera.camera_package(wrist_camera.stored_pose(), "box")


# --- the rays it must not hide ([M6], [M8]) ---

@needs_camera
def test_bracket_hides_no_ray():
    """[M6]: no ray grasp_view casts (grasp_rays: each lens to the gap at every open degree and to every pick's item)
    crosses the bracket or its screws' heads."""
    pose = wrist_camera.stored_pose()
    starts, ends = wrist_camera.grasp_rays(pose)
    hit = wrist_camera.segments_hit(starts, ends, _tris())
    m = wrist_camera.pose_matrix(pose)
    origins = wrist_camera.lens_points(pose) + wrist_camera.RAY_START * m[:3, 2]
    lens = np.argmin(np.linalg.norm(starts[:, None, :] - origins[None], axis=2), axis=1)
    counts = [int(hit[lens == k].sum()) for k in range(len(origins))]
    assert not hit.any(), f"the bracket hides rays (RGB, depth -x, depth +x): {counts} of {len(hit)}"


@needs_camera
def test_bracket_keeps_the_colour_frame_clear():
    """[M8], ruling P17: with the jaws open, no ray of the colour lens's frame grid crosses the bracket or its screws'
    heads."""
    starts, ends = wrist_camera.open_view_rays(wrist_camera.stored_pose())[0]
    hit = wrist_camera.segments_hit(starts, ends, _tris())
    assert not hit.any(), f"the bracket is in the colour frame: {int(hit.sum())} of {len(hit)} rays"


# --- strength ([M6]) ---

def test_section_stress_by_hand():
    """A 10 x 4 mm section (here on a tilted plane), 1 N at 20 mm out along its normal from its centroid: the axial
    1/40 and the bending 6.20/(10.4^2) and 6.20/(4.10^2), at a corner, all at right angles: sqrt of their squares."""
    plane = Plane(origin=(3.0, -2.0, 5.0), x_dir=(1.0, -1.0, 0.0), z_dir=(1.0, 1.0, 1.0))
    section = Face.make_rect(10.0, 4.0, plane)
    n = np.array(tuple(plane.z_dir))
    at = np.array(tuple(plane.origin)) + 20.0 * n / np.linalg.norm(n)
    want = math.sqrt((1 / 40) ** 2 + (6 * 20 / (10 * 4 ** 2)) ** 2 + (6 * 20 / (4 * 10 ** 2)) ** 2)
    assert want == approx(0.8082, abs=1e-4)
    assert wrist_cam_bracket.worst_stress_mpa(section, at, 1.0) == approx(want, abs=1e-9)


@needs_camera
def test_bracket_holds_5g():
    """[M6]: at P.CAMERA_BRACKET_G_LOAD the root's worst stress is within ASA_STRENGTH_MPA / 2 (ASA across its layers,
    halved again for margin: the PETG rule was its in-layer yield halved); the bosses lie on ROOT_PLANE's -normal
    side, the camera's holes on its +normal side."""
    stress = wrist_cam_bracket.root_stress_mpa()
    assert stress <= P.ASA_STRENGTH_MPA / 2, f"the bracket's root: {stress:.2f} MPa at {P.CAMERA_BRACKET_G_LOAD:g} g"
    point, normal = (np.asarray(v, dtype=float) for v in wrist_cam_bracket.ROOT_PLANE)
    assert np.linalg.norm(normal) == approx(1.0, abs=1e-12)
    datums = wrist_cam_bracket.build().datums
    for k in range(2):
        assert (np.array(tuple(datums[f"boss_{k}"].position)) - point) @ normal < 0, k
        assert (np.array(tuple(datums[f"camera_hole_{k}"].position)) - point) @ normal > 0, k


# --- the STL ---

@needs_camera
def test_bracket_stl_is_current():
    """wrist_cam_bracket.stl (python -m cad.wrist_camera: metres, the gripper frame) is the built bracket: its bounding
    box equals the solid's to 1e-5 m."""
    data = STL.read_bytes()
    n = struct.unpack("<I", data[80:84])[0]
    pts = np.array([struct.unpack_from("<9f", data, 84 + 50 * i + 12) for i in range(n)]).reshape(-1, 3)
    bb = wrist_cam_bracket.build().solid.bounding_box()
    want = np.array([[bb.min.X, bb.min.Y, bb.min.Z], [bb.max.X, bb.max.Y, bb.max.Z]]) / 1000.0
    got = np.array([pts.min(axis=0), pts.max(axis=0)])
    assert got == approx(want, abs=1e-5), f"{STL.name} is stale: run python -m cad.wrist_camera"
