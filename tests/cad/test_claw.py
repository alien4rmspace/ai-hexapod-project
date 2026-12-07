"""The claw gripper's TPU claw (the 2026-12-06 claw design, spec K1, K3, K4): one part, drawn in jaw A's mesh frame from
params alone (its outline is the stock moving jaw's, measured once into P.CLAW_STOCK_OUTLINE), printed twice. These pin
its record, its symmetry about its mid-width, its root in the jaw's slot, where its tips land (K3), the angle at which
the two claws meet on the mirror plane (K4), the flatness of its ridge crests (P4) and its faces at the 40 mm hold (the
2026-12-06 ruling: as near parallel as the jaw allows, with nothing of the claw nearer the item)."""
import numpy as np
import pytest
from build123d import Plane, Vector

from cad import arm, claw, so101, twin_jaw
from cad import params as P
from cad.part import fits_bed, overhangs
from cad.parts import gripper_claw

STEPS = pytest.mark.skipif(not so101.official_steps_present(), reason="needs the SO-101 STEPs")


@STEPS
def test_stock_outline_is_measured():
    assert claw.stock_finger_outline() == pytest.approx(np.array(P.CLAW_STOCK_OUTLINE), abs=0.01)  # (approx: no nesting)


def test_claw_builds_from_params_alone(monkeypatch):
    caches = (gripper_claw.build, claw._outline, claw._face_top)   # every cache build() reads through, so an earlier
    monkeypatch.setattr(arm, "step_solid", lambda *a, **k: (_ for _ in ()).throw(AssertionError("read a STEP")))
    for c in caches:                                                # test's fill can't hide a STEP read inside them
        c.cache_clear()
    try:
        assert gripper_claw.build().solid.volume > 0
    finally:
        for c in caches:
            c.cache_clear()


def test_claw_is_its_own_mirror_through_its_mid_width():
    s = gripper_claw.build().solid
    assert (s - s.mirror(Plane.XY)).volume < 1e-3 * s.volume


def test_claw_width_and_walls():
    bb = gripper_claw.build().solid.bounding_box()
    assert (bb.min.Z, bb.max.Z) == pytest.approx((-P.CLAW_WIDTH / 2, P.CLAW_WIDTH / 2), abs=0.01)
    assert min(P.CLAW_WALL, P.CLAW_RIB_T) >= 2 * P.PRINT_LINE_W
    assert P.PRINT_SETTINGS["claw"][0] >= 2


def test_grow_is_measured():
    assert claw.grow_mm() == pytest.approx(P.CLAW_GROW, abs=0.01)


def test_claw_prints_on_its_side_without_supports():
    part = gripper_claw.build()
    assert part.material == "TPU" and part.print_class == "claw"
    assert tuple(part.print_location.orientation) == pytest.approx((0.0, 0.0, 0.0))   # the hinge (mesh z) vertical
    assert fits_bed(part) and overhangs(part) == []


def test_claw_root_fits_the_slot():
    lo, hi = P.CLAW_MOUNT["slot"]
    s = gripper_claw.build().solid
    bb = s.bounding_box()
    assert (bb.min.Z - lo, hi - bb.max.Z) == pytest.approx((P.CLAW_SLOT_CLEAR, P.CLAW_SLOT_CLEAR), abs=0.01)
    for x, y in P.CLAW_MOUNT["lines"]:
        assert not s.is_inside(Vector(x, y, 0.0))                        # the screw's bore
        assert s.is_inside(Vector(x + P.CLAW_CLEAR_R + 0.5, y, 0.0))    # the root's material round it


@STEPS
def test_claw_tips_land_near_the_blades():                                     # K3
    assert abs(claw.tip_z_mm() - P.CLAW_TIP_Z_TARGET) <= P.CLAW_TARGET_TOL
    assert abs(claw.lever_mm() - P.CLAW_LEVER_TARGET) <= P.CLAW_TARGET_TOL


@STEPS
def test_tip_and_lever_agree_with_a_finer_tessellation():                      # Review Focus 5
    v, _ = gripper_claw.build().solid.tessellate(0.01)
    p = np.array([(q.X, q.Y, q.Z) for q in v])
    t = twin_jaw.mesh_frames(0.0)["gripper_jaw_a"]
    assert (p @ t[:3, :3].T + t[:3, 3])[:, 2].min() == pytest.approx(claw.tip_z_mm(), abs=0.05)
    assert np.hypot(p[:, 0], p[:, 1]).max() == pytest.approx(claw.lever_mm(), abs=0.05)


@STEPS
def test_claws_meet_on_the_mirror_plane_in_the_window():                       # K4
    lo, hi = P.CLAW_MEET_DEG
    assert lo <= claw.meet_deg() <= hi


def test_crests_are_flat():                                                    # P4
    c = claw.crest_points()
    centred = c - c.mean(axis=0)
    normal = np.linalg.svd(centred)[2][-1]
    assert np.abs(centred @ normal).max() <= P.CLAW_CREST_FLAT


@STEPS
def test_face_angle_at_the_40mm_hold():                                        # the 2026-12-06 ruling
    assert claw.hold_face_deg() == pytest.approx(P.CLAW_HOLD_FACE_DEG, abs=0.1)


@STEPS
def test_nothing_of_the_claw_stands_past_its_face_at_the_40mm_hold():          # the 2026-12-06 ruling
    assert claw.margin_mm(claw.hold_deg()) >= claw.HOLD_HALF - 0.01
