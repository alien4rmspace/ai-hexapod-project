"""The stowed arm's rest (spec "The rest" of the 2026-12-04 arm stow fold design; rulings SR1, SR2, SR9, S2-1 to
S2-3): where the folding forearm meets the upper arm, the TPU rest pad bonded there (two solids, one on each of the
upper arm's cheeks, their outer faces in one plane), the seat it makes and the lifts it clears the shoulder over."""
import math

import numpy as np
import pytest
from build123d import Axis, Vector
from pytest import approx

from cad import arm, so101
from cad import params as P
from hexapod import arm as shared

needs_steps = pytest.mark.skipif(not so101.steps_present(), reason=arm.steps_missing())

RAYS = (10, 5)            # rays per pad: a grid this many along by this many across its outer face (50)
OUT = 1.0                 # mm: each ray starts this far out of the outer face


def _pad():
    from cad.parts import arm_rest_pad
    return arm_rest_pad.build()


def _axes() -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """The pads' (along, across, normal) unit axes: across is the elbow axis, normal ARM_REST_PAD_NORMAL."""
    from cad import arm_rest
    across, normal = arm_rest.elbow_axis(), np.array(P.ARM_REST_PAD_NORMAL)
    return np.cross(across, normal), across, normal


def _solids() -> list:
    """The pad's solids, the low cheek's (-z, along the elbow axis) first: ARM_REST_PAD_SIZE's and _AT's order."""
    return sorted(_pad().solid.solids(), key=lambda s: s.center().Z)


def _outer_face(solid):
    """The pad solid's outer face: of its faces facing along ARM_REST_PAD_NORMAL, the one farthest out along it."""
    n = Vector(*P.ARM_REST_PAD_NORMAL)
    faces = [f for f in solid.faces() if f.normal_at(f.center()).dot(n) > 1 - 1e-9]
    return max(faces, key=lambda f: f.center().dot(n))


def _rays(solid, size) -> list[tuple[np.ndarray, list[float]]]:
    """RAYS' grid over the solid's outer face (its size (along, across) about the face's centre): each point, and how
    far in (along -normal) the ray from it meets the solid's surface, the outer face's own hit left out."""
    along, across, normal = _axes()
    centre = np.array(tuple(_outer_face(solid).center()))
    out = []
    for i in range(RAYS[0]):
        for j in range(RAYS[1]):
            u, v = (i + 0.5) / RAYS[0] - 0.5, (j + 0.5) / RAYS[1] - 0.5
            p = centre + u * size[0] * along + v * size[1] * across
            hits = solid.find_intersection_points(Axis(tuple(p + OUT * normal), tuple(-normal)))
            depth = sorted(float(np.dot(p - np.array(tuple(h[0] if isinstance(h, tuple) else h)), normal))
                           for h in hits)
            out.append((p, [d for d in depth if d > 1e-4]))
    return out


@needs_steps
def test_pad_is_tpu_and_thick_enough():
    """The pad (ruling S2-2): two valid TPU solids in the "pad" class, one per cheek; each outer face spans its
    ARM_REST_PAD_SIZE entry (along, across) to 0.1 mm, the two in one plane normal to ARM_REST_PAD_NORMAL, and every
    ray from 50 points of it along -normal meets the pad's back MIN_WALL in or deeper. Its print pose puts both outer
    faces on the bed."""
    part = _pad()
    assert part.name == "arm_rest_pad" and part.material == "TPU" and part.print_class == "pad"
    assert P.PRINT_SETTINGS["pad"] == (3, 0.15)          # its own since R72: the feet print solid
    assert part.screws == [] and part.nuts == 0 and part.nut_pockets == []
    assert part.solid.is_valid
    solids = _solids()
    assert len(solids) == 2 == len(P.ARM_REST_PAD_SIZE) == len(P.ARM_REST_PAD_AT)
    along, across, normal = _axes()
    planes = []
    for k, (solid, size) in enumerate(zip(solids, P.ARM_REST_PAD_SIZE)):
        face = _outer_face(solid)
        v = np.array([(p.X, p.Y, p.Z) for p in face.vertices()])
        assert np.ptp(v @ along) == approx(size[0], abs=0.1), (k, np.ptp(v @ along), size)
        assert np.ptp(v @ across) == approx(size[1], abs=0.1), (k, np.ptp(v @ across), size)
        planes.append(float(np.array(tuple(face.center())) @ normal))
        rays = _rays(solid, size)
        assert all(depth for _, depth in rays), f"pad {k}: a ray from its outer face misses its back"
        thin = min(depth[0] for _, depth in rays)
        assert thin >= P.MIN_WALL, f"pad {k} is {thin:.2f} mm thick somewhere, under MIN_WALL {P.MIN_WALL}"
    assert planes[0] == approx(planes[1], abs=1e-6), planes          # the forearm meets a line across both
    bed = part.solid.moved(part.print_location)
    assert bed.bounding_box().min.Z == approx(0.0, abs=1e-6)
    for solid in solids:
        assert _outer_face(solid).moved(part.print_location).center().Z == approx(0.0, abs=1e-6)


@needs_steps
def test_pad_sits_on_the_part_without_cutting_it():
    """The pad takes nothing of ARM_REST_LINK's official solids (each shares at most 1e-3 mm^3 with it), and its back
    is the part's own surface: per pad, at least half of its 50 rays leave the pad within 0.2 mm of the part."""
    from cad.parts import arm_rest_pad
    from cad.paths import hits
    official = arm_rest_pad.official_solids()
    assert {label for label, _ in official} == {"upper_arm_so101_v1", "sts3215_03a_v1"}
    for label, s in official:
        assert hits(s, _pad().solid) <= 1e-3, label
    for k, (solid, size) in enumerate(zip(_solids(), P.ARM_REST_PAD_SIZE)):
        along, across, normal = _axes()
        backs = [p - depth[0] * normal for p, depth in _rays(solid, size)]
        near = sum(min(s.distance_to(Vector(*b)) for _, s in official) <= 0.2 for b in backs)
        assert near >= len(backs) / 2, f"pad {k}: {near} of {len(backs)} back points on the part"


@needs_steps
def test_seat_is_inside_the_official_range():
    """The seat with the pad in place is within the elbow's official range (<= 96.8 deg), and ARM_REST_SEAT_DEG is
    fold_contact()'s to 0.05 deg."""
    from cad import arm_rest
    got = arm_rest.fold_contact().seat_deg
    assert P.ARM_REST_SEAT_DEG <= 96.8, f"ARM_REST_SEAT_DEG {P.ARM_REST_SEAT_DEG} is past the elbow's 96.8"
    assert got <= math.degrees(shared.joint_limits()[arm_rest.ELBOW, 1])
    assert got == approx(P.ARM_REST_SEAT_DEG, abs=0.05), (
        f"ARM_REST_SEAT_DEG in params.py is stale: it is {P.ARM_REST_SEAT_DEG}, fold_contact() measures {got:.3f}")


@needs_steps
def test_forearm_meets_the_pad_first():
    """Closing the elbow, the forearm meets the pad before anything else of the upper arm, on both pads (a line across
    both; ruling S2-2), and at the seat the rest of the upper arm stays ARM_STOW_CLEAR off it (rule 1's fold
    clearance, SR9), whatever the other joints (the forearm's parent is the upper arm), with the gripper open (SR10)."""
    from cad import arm_rest
    c = arm_rest.fold_contact()
    assert c.mesh == "arm_rest_pad"
    solids = _solids()
    assert len(c.points_mm) == 2
    for k, p in enumerate(c.points_mm):                                   # one on each pad, low cheek's first
        assert solids[k].distance_to(Vector(*p)) <= 1e-3, (k, p)
    q = (0.0, -80.0, c.seat_deg, 0.0, 0.0, arm.open_gripper_deg())
    gap = arm_rest.fold_clearance(q)
    assert gap.mm >= P.ARM_STOW_CLEAR, gap
    assert "arm_rest_pad" not in gap.a + gap.b
    assert (gap.a, gap.b) not in arm_rest.joint_pairs()


@needs_steps
def test_fold_clearance_leaves_out_the_pad_and_the_joint_pairs():
    """fold_clearance holds the forearm's solids to the upper arm's but the pad and the joint pairs: with the elbow at
    0 (where the joint pair touches) it still finds a gap."""
    from cad import arm_rest
    gap = arm_rest.fold_clearance((0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
    assert gap.mm > 0.0 and gap.a.startswith("lower_arm ") and gap.b.startswith("upper_arm ")


@needs_steps
def test_pad_clears_the_shoulder_over_the_lift():
    """The pad keeps ARM_SWEEP_CLEAR to the shoulder's solids at every lift from the joint's lower limit to
    ARM_REST_LIFT_MAX_DEG (ruling S2-3): the shoulder is the upper arm's parent, so nothing else checks the pair."""
    from cad import arm_rest
    assert arm_rest.pad_lift_clearance() >= P.ARM_SWEEP_CLEAR


@needs_steps
def test_lift_max_is_params():
    """ARM_REST_LIFT_MAX_DEG is the highest lift at which the pad keeps ARM_SWEEP_CLEAR to the shoulder, every lift
    from the lower limit up, floored to 5 deg (arm_rest.pad_lift_max; ruling S2-3); the joint's own limit stays."""
    from cad import arm_rest
    got = arm_rest.pad_lift_max()
    assert got == P.ARM_REST_LIFT_MAX_DEG, (
        f"ARM_REST_LIFT_MAX_DEG in params.py is stale: it is {P.ARM_REST_LIFT_MAX_DEG}, pad_lift_max() measures {got}")
    assert got % 5 == 0
    lift = shared.ARM_JOINTS.index("shoulder_lift")
    assert np.degrees(shared.joint_limits()[lift]) == approx((-100.0, 100.0), abs=0.01)


def test_pick_waypoints_lift_within_the_max():
    """Every pick waypoint the sim commands (PickScript's down, above and lift, at every pick target) has its lift at
    or under ARM_REST_LIFT_MAX_DEG, where the pad keeps ARM_SWEEP_CLEAR to the shoulder (ruling S2-3)."""
    lift = shared.ARM_JOINTS.index("shoulder_lift")
    up = np.array([0.0, 0.0, 1.0])
    worst = -math.inf
    for c in shared.pick_targets():
        down = shared.grasp_ik(c)
        above = shared.grasp_ik(c + shared.PICK_ABOVE * up, down.q)
        raised = shared.grasp_ik(c + P.ARM_LIFT / 1000 * up, down.q)
        for name, ik in (("down", down), ("above", above), ("lift", raised)):
            assert ik.ok, (name, c)
            worst = max(worst, math.degrees(ik.q[lift]))
    assert worst <= P.ARM_REST_LIFT_MAX_DEG, f"a pick waypoint lifts {worst:.2f} deg, past ARM_REST_LIFT_MAX_DEG"


@needs_steps
def test_rest_contacts_are_params():
    """ARM_REST_BARE is fold_contact(pad=False)'s point and normal, ARM_REST_CONTACT fold_contact()'s: the mid-point of
    the two pads' contact points, on their outer faces' plane, and that plane's outward normal (ruling S2-2). Each
    point to 0.1 mm, each normal to 1e-3."""
    from cad import arm_rest
    bare, pad = arm_rest.fold_contact(pad=False), arm_rest.fold_contact()
    for name, got, want in (("ARM_REST_BARE", bare, P.ARM_REST_BARE), ("ARM_REST_CONTACT", pad, P.ARM_REST_CONTACT)):
        msg = f"{name} in params.py is stale: it is {want}, fold_contact measures {got.point_mm}, {got.normal}"
        assert got.point_mm == approx(want[0], abs=0.1), msg
        assert got.normal == approx(want[1], abs=1e-3), msg
    assert bare.mesh == "upper_arm_so101_v1"
    assert pad.point_mm == approx(tuple(np.mean(pad.points_mm, axis=0)), abs=1e-9)
    assert pad.normal == approx(P.ARM_REST_PAD_NORMAL, abs=1e-6)
    plane = float(np.array(tuple(_outer_face(_solids()[0]).center())) @ np.array(P.ARM_REST_PAD_NORMAL))
    for p in (*pad.points_mm, P.ARM_REST_CONTACT[0]):
        assert float(np.dot(p, P.ARM_REST_PAD_NORMAL)) == approx(plane, abs=1e-3), p


@needs_steps
def test_pad_normal_is_params():
    """ARM_REST_PAD_NORMAL is ARM_REST_BARE's normal less its part along the elbow axis, normalised
    (arm_rest.pad_normal): the pads' outer faces stand square to the forearm's closing, which turns about that axis, the
    upper arm's z."""
    from cad import arm_rest
    assert arm_rest.elbow_axis() == approx((0.0, 0.0, 1.0), abs=1e-9)
    got = arm_rest.pad_normal()
    assert got == approx(P.ARM_REST_PAD_NORMAL, abs=1e-6), (
        f"ARM_REST_PAD_NORMAL in params.py is stale: it is {P.ARM_REST_PAD_NORMAL}, pad_normal() measures {got}")
    assert np.linalg.norm(P.ARM_REST_PAD_NORMAL) == approx(1.0, abs=1e-6)
    assert np.dot(P.ARM_REST_PAD_NORMAL, arm_rest.elbow_axis()) == approx(0.0, abs=1e-9)


@needs_steps
def test_rest_inertial_is_params():
    """ARM_REST_INERTIAL is the pad's (both solids) at its printed density (cad.part.effective_density), in the upper
    arm's frame, SI (arm_rest.rest_inertial)."""
    from cad import arm_rest
    from cad.part import effective_density
    got, want = arm_rest.rest_inertial(), P.ARM_REST_INERTIAL
    msg = "ARM_REST_INERTIAL in params.py is stale: re-measure it with arm_rest.rest_inertial()"
    assert got.mass == approx(want[0], abs=1e-6), msg
    assert got.com == approx(want[1], abs=1e-6), msg
    assert got.inertia == approx(want[2], abs=1e-9), msg
    assert got.mass == approx(_pad().solid.volume * 1e-9 * effective_density(_pad()), rel=1e-9)


@needs_steps
def test_rest_box_is_params():
    """ARM_REST_COLLISION is the two pads' boxes (arm_rest.fit_collision_box), low cheek's first, to 0.1 mm."""
    from cad import arm_rest
    got, want = arm_rest.fit_collision_box(), P.ARM_REST_COLLISION
    msg = f"ARM_REST_COLLISION in params.py is stale: it is {want}, fit_collision_box() measures {got}"
    assert len(got) == len(want) == 2, msg
    for g, w in zip(got, want):
        assert g[0] == w[0] == "box", msg
        for a, b in zip(g[1:], w[1:]):
            assert a == approx(b, abs=0.1), msg


@needs_steps
def test_rest_box_covers_the_pad():
    """Every vertex of the pad's tessellation lies inside ARM_REST_COLLISION's boxes."""
    from cad.mesh_geom import _mesh_of
    from tests.arm_meshes import primitive_distance
    v = _mesh_of(_pad().solid).reshape(-1, 3)
    out = np.min([primitive_distance(b, v) for b in P.ARM_REST_COLLISION], axis=0)
    assert out.max() < 0.01, f"the pad's vertices lie up to {out.max():.3f} mm outside ARM_REST_COLLISION"


def test_upper_arm_collision_ends_with_the_rest_boxes():
    """The pad's two boxes are appended last to ARM_REST_LINK's collision shapes (as the camera's, ruling P24)."""
    assert len(P.ARM_REST_COLLISION) == 2
    assert P.ARM_COLLISION[P.ARM_REST_LINK][-2:] == P.ARM_REST_COLLISION
    assert len(P.ARM_COLLISION[P.ARM_REST_LINK]) == 4


@needs_steps
def test_joint_pairs():
    """The one forearm-to-upper-arm pair under 1 mm apart with the elbow at 0: they meet at the elbow (SR9)."""
    from cad import arm_rest
    assert arm_rest.joint_pairs() == {("lower_arm under_arm_so101_v1", "upper_arm sts3215_03a_v1")}


@needs_steps
def test_write_assets(tmp_path):
    """write_assets writes arm_rest_pad.stl: binary, metres, in the upper arm's frame, the pad's volume."""
    from cad import arm_rest
    path = arm_rest.write_assets(tmp_path)
    assert path == tmp_path / "arm_rest_pad.stl"
    tris = arm._stl_triangles(path)
    assert arm._signed_volume(tris) * 1e9 == approx(_pad().solid.volume, rel=0.02)
    bb = _pad().solid.bounding_box()
    assert tris.reshape(-1, 3).min(axis=0) * 1000 == approx((bb.min.X, bb.min.Y, bb.min.Z), abs=0.2)


# --- rule 5: the holding torque with the rest (S3; ruling SR4) ---

GRAVITY_STUB = np.array([0.0, 0.30, -0.20, 0.10, 0.0, 0.0])
LEVER_STUB = np.array([0.0, 0.0, -0.1, 0.0, 0.0, 0.0])


def _seated(elbow_deg: float = P.ARM_REST_SEAT_DEG) -> np.ndarray:
    return np.array([0.0, -80.0, elbow_deg, -10.0, -90.0, 30.0])


def _stub(monkeypatch, gravity=GRAVITY_STUB, lever=LEVER_STUB):
    from cad import arm_rest
    monkeypatch.setattr(shared, "holding_torques", lambda q, item_kg=0.0: np.array(gravity, dtype=float))
    monkeypatch.setattr(arm_rest, "rest_lever", lambda q: np.array(lever, dtype=float))


def test_lever_by_hand(monkeypatch):
    """The pad's contact 100 mm from the elbow axis on the upper arm, its normal against the forearm's closing
    motion there: the elbow's lever is -0.1 m (closing is +q), every other joint's 0."""
    from cad import arm_rest
    t = shared.link_transforms(np.radians(_seated()))
    # in the upper arm's frame the elbow's axis is z and the forearm turns about the joint's origin; a point 0.1 m
    # from it along x moves along +y (z-axis turn) when closing, so the normal faces -y
    elbow_at = np.linalg.inv(t["upper_arm"]) @ t["lower_arm"]
    origin = elbow_at[:3, 3]      # at the seat: the elbow's origin in the upper arm's frame (the turn leaves it fixed)
    point = origin + np.array([0.1, 0.0, 0.0])
    monkeypatch.setattr(P, "ARM_REST_CONTACT", (tuple(point * 1000.0), (0.0, -1.0, 0.0)))
    lever = arm_rest.rest_lever(_seated())
    assert lever[shared.ARM_JOINTS.index("elbow_flex")] == approx(-0.1, abs=1e-6)
    others = np.delete(lever, shared.ARM_JOINTS.index("elbow_flex"))
    assert np.abs(others).max() <= 1e-9


def test_rest_hold_intervals(monkeypatch):
    from cad import arm_rest
    _stub(monkeypatch)
    hold = arm_rest.rest_hold(_seated())
    assert hold.seated and hold.f_seat == approx(2.0) and hold.push_nm == approx(0.20)
    assert hold.f_range == approx((0.0, 4.4255), abs=1e-4) and hold.ok
    assert hold.at_seat == approx([0.0, 0.30, 0.0, 0.10, 0.0, 0.0])
    _stub(monkeypatch, gravity=[0.0, 0.30, -0.20, 0.30, 0.0, 0.0])
    hold = arm_rest.rest_hold(_seated())
    assert not hold.ok and hold.worst == "wrist_flex"
    _stub(monkeypatch, gravity=[0.0, 0.30, -0.04, 0.10, 0.0, 0.0])
    hold = arm_rest.rest_hold(_seated())
    assert hold.push_nm == approx(0.04) and not hold.ok


def test_rest_hold_needs_the_seat(monkeypatch):
    """F4: the elbow's gravity over its cap is held by the rest at the seat, and not 5 deg off it."""
    from cad import arm_rest
    _stub(monkeypatch, gravity=[0.0, 0.30, -0.30, 0.10, 0.0, 0.0])
    hold = arm_rest.rest_hold(_seated())
    assert hold.ok and hold.f_seat == approx(3.0)
    off = arm_rest.rest_hold(_seated(P.ARM_REST_SEAT_DEG - 5.0))
    assert not off.seated and off.f_seat == 0.0 and off.f_range is None and not off.ok
    assert off.worst == "elbow_flex" and off.at_seat == approx(off.gravity)


def test_rest_hold_needs_no_steps(monkeypatch):
    """Review Focus 3: the statics and ARM_REST_CONTACT need no STEPs: at ARM_STOW_DEG the rest holds, with the seat's
    force inside the band of forces that hold every joint (final review M10: it measured 8.69 N in (6.05, 11.34))."""
    from cad import arm_rest
    monkeypatch.setattr(so101, "steps_present", lambda: False)
    hold = arm_rest.rest_hold(P.ARM_STOW_DEG)
    assert hold.ok and hold.seated and hold.f_range is not None, hold
    assert hold.f_range[0] <= hold.f_seat <= hold.f_range[1], (hold.f_seat, hold.f_range)


def test_rest_hold_defaults_unchanged():
    from cad import arm_rest
    a, b = arm_rest.rest_hold(P.ARM_STOW_DEG), arm_rest.rest_hold(P.ARM_STOW_DEG, 0.0, None, None)
    assert a.at_seat == approx(b.at_seat) and a.ok == b.ok


def test_rest_hold_with_the_carry_caps():
    from cad import arm_rest
    q = P.ARM_STOW_DEG
    assert not arm_rest.rest_hold(q, 0.150).ok                       # the wrist at 184 % of its stow cap
    assert arm_rest.rest_hold(q, 0.150, caps=shared.carry_torque_limits()).ok


def test_rest_hold_item_point_at_the_tool_point_is_the_default():
    from cad import arm_rest
    q = P.ARM_STOW_DEG
    tool = shared.tool_transform(np.radians(q))[:3, 3]
    assert arm_rest.rest_hold(q, 0.150, item_point=tool).at_seat == approx(arm_rest.rest_hold(q, 0.150).at_seat)
