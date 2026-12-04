import math

import pytest
from build123d import Circle, Cylinder, Location, Pos, Vector

from cad import params as P
from cad.fasteners import NutSlot, nut_wall_violations, screw_length
from cad.part import first_layer_area, overhangs, probe_misses
from cad.parts import foot_cap as cap_mod
from cad.parts import tibia, tibia_shank as sh


@pytest.fixture(scope="module")
def shank():
    return sh.build()


@pytest.fixture(scope="module")
def cap():
    return cap_mod.build()


def _at(loc, x, y, z):
    """A point given in loc's frame, in the tibia frame."""
    return (loc * Location((x, y, z))).position


def _slope(f, s, h=1e-4):
    return (f(s + h) - f(s - h)) / (2 * h)


def test_bow_matches_the_spec():
    assert [round(tibia.bow(s), 6) for s in (0, 85, 152, 168)] == [0, 10, 0, 0]
    for knot in (85.0, 152.0):
        left = (tibia.bow(knot) - tibia.bow(knot - 1e-3)) / 1e-3
        right = (tibia.bow(knot + 1e-3) - tibia.bow(knot)) / 1e-3
        assert left == pytest.approx(right, abs=1e-2)
    peak = max(range(85, 153), key=tibia.bow)                          # one sweep: a single maximum, no bump
    assert peak == 91 and tibia.bow(peak) == pytest.approx(10.36, abs=0.05)
    steep = max(abs(_slope(tibia.bow, s)) for s in range(86, 152))
    assert math.degrees(math.atan(steep)) == pytest.approx(14.4, abs=1.0)


@pytest.mark.parametrize("lean", [8.0, 12.0])
def test_bow_stays_c1_or_refuses(monkeypatch, lean):                    # Review Focus 4
    monkeypatch.setattr(P, "TIBIA_LEAN", lean)
    assert tibia.bow(P.TIBIA_JOINT_S) == pytest.approx(lean)
    assert _slope(tibia.bow, P.TIBIA_JOINT_S + 1e-3) == pytest.approx(lean / P.TIBIA_JOINT_S, abs=1e-3)
    assert _slope(tibia.bow, P.TIBIA_BOW_END - 1e-3) == pytest.approx(0.0, abs=1e-3)
    monkeypatch.setattr(P, "TIBIA_BOW_END", 160.0)                       # past the shoulder: the spigot would tilt
    with pytest.raises(ValueError):
        tibia.bow(90.0)


def test_taper_is_symmetric():
    top = sh.foot_block_top_s()
    assert (sh.half_width(85), sh.half_width(top)) == pytest.approx((13.0, 9.0))
    assert (sh.half_depth(85), sh.half_depth(top)) == pytest.approx((12.0, 9.0))
    assert sh.half_width((85 + top) / 2) == pytest.approx(11.0)


def test_lattice_section_formulas():
    x = sh.lattice_section(85.0)
    a, ch = 25.0, 5.0
    assert x.i_in == pytest.approx(4 * (a * (12 - 2.5) ** 2 + ch**4 / 12))
    assert x.i_lat == pytest.approx(4 * (a * (13 - 2.5) ** 2 + ch**4 / 12))
    k = math.sin(math.radians(60)) ** 2 * math.cos(math.radians(60))
    assert x.ga == pytest.approx(2 * P.PETG_E * 15 * k)


def test_chords_and_open_faces():
    part = sh.build()
    for s in (105.0, 120.0, 135.0):
        p, t, w, d = tibia.axis_point(s), tibia.axis_tangent(s), sh.half_width(s), sh.half_depth(s)
        n = Vector(-t.Z, 0.0, t.X)                                    # the section's +x, square to the axis
        for sx in (-1, 1):
            for sy in (-1, 1):                                        # each chord's centre
                assert part.solid.is_inside(p + n * (sx * (d - 2.5)) + Vector(0, sy * (w - 2.5), 0))
        assert not part.solid.is_inside(p)                            # hollow middle


def test_top_block_edges_round_and_chamfer():
    # spec 7.5: the top block's print-top long edges R SHANK_EDGE_R, its bed-side ones a SHANK_BED_CHAMFER 45 deg
    # chamfer (fix round 1); the chords past it (s 95) stay square
    part, bp = sh.build(), sh.bed_plane()
    bed_y = lambda z: bp.origin.Y - bp.z_dir.Z / bp.z_dir.Y * (z - bp.origin.Z)  # noqa: E731
    for s, square in ((90.0, False), (100.0, True)):
        p, t, d = tibia.axis_point(s), tibia.axis_tangent(s), sh.half_depth(s)
        n = Vector(-t.Z, 0.0, t.X)
        for su in (-1, 1):
            for c in (0.3, 1.5):                                       # this far in from both faces
                q = p + n * (su * (d - c))
                for y in (-bed_y(q.Z) - c, bed_y(q.Z) + c):            # the print-top corner, the bed-side one
                    assert part.solid.is_inside(Vector(q.X, y, q.Z)) == (square or c > 1.0), (s, su, c, y)


def test_idler_face_bridges_within_the_precedent():
    d0 = P.SHANK_D[0]
    assert (d0 - 2 * P.SHANK_CHORD) / math.sin(math.radians(P.SHANK_SIDE_DEG)) <= P.PRINT_BRIDGE_MAX


def test_prints_on_its_horn_face():
    part = sh.build()
    assert first_layer_area(part) >= P.PRINT_FIRST_LAYER_MIN
    assert overhangs(part, bridge=P.PRINT_BRIDGE_MAX) == []


def test_spigot_hull_and_the_cap_wall():
    assert sh.cap_wall_min() >= P.FOOT_CAP_WALL_MIN
    assert sh.cap_wall_min() == pytest.approx(2.49, abs=0.15)          # spec 7.2 said 2.26 for a bed plane at
                                                                        # y -9; the taper puts it at -8.30 (ruling)
    sp, zc, r = sh.spigot_solid(), -(P.TIBIA_LEN - P.FOOT_R), P.TIBIA_SPIGOT_R
    for ang in range(0, 181, 30):                                     # the +y half of the round is whole
        a = math.radians(ang)
        assert sp.is_inside(Vector((r - 0.2) * math.cos(a), (r - 0.2) * math.sin(a), zc + 4.0))
    beyond = sp - Pos(0, 0, zc) * Cylinder(r + 0.8, 4 * P.TIBIA_SPIGOT_L)
    assert beyond.volume < P.CLEAR_VOL                                # the hull's sliver: <= 0.8 mm (spec 7.2)


def test_cap_bolt_head_bears_on_petg():
    # the head sits on the round side (+y, print-up), on a counterbore floor wholly inside the spigot, so it clamps
    # PETG and not the TPU cap (the bed side is flat at the bed plane, 7.7 off the axis there)
    head = sh.build().datums["cap_bolt"]
    assert head.position.Y > 0
    floor = Circle((P.M3_HEAD_D + P.FIT_SLIP) / 2).moved(head)
    assert (sh.spigot_solid() & floor).area == pytest.approx(floor.area, rel=1e-6)


def test_lattice_buckling_margins():
    chord, diag = sh.euler_capacity()
    assert chord / 118.0 == pytest.approx(16.2, rel=0.05)              # spec 8: x16.2
    assert diag / 36.0 == pytest.approx(11.5, rel=0.05)                # spec 8: x11.5


def test_member_forces_statics():
    d, w = P.SHANK_D[0] - P.SHANK_CHORD, P.SHANK_W[0] - P.SHANK_CHORD
    chord, diag = sh.member_forces(1000.0, 0.0, 0.0, 0.0, 0.0, 85.0)
    assert chord == pytest.approx(1000.0 / d / 2) and diag == 0.0


# --- the foot: the spigot, the cap and its cross-bolt (moved here from test_tibia with the foot) ---

def test_cap_is_tpu_and_carries_no_fasteners(cap):
    """The shank owns the cap's cross-bolt and its nut (nuts never sit in TPU)."""
    assert cap.material == "TPU" and cap.print_class == "foot"
    assert cap.screws == [] and cap.nuts == 0 and cap.nut_pockets == []
    assert nut_wall_violations(cap.solid, cap.nut_pockets) == []


def test_cap_and_shank_do_not_overlap():
    assert cap_mod.tibia_overlap() <= P.COLLISION_VOL


def test_cap_tip_is_hemispherical(cap):
    c = cap.datums["foot_centre"]
    for deg in (0, 30, 60, 85):
        a = math.radians(deg)
        for d in (Vector(math.sin(a), 0, -math.cos(a)), Vector(0, math.sin(a), -math.cos(a))):
            assert cap.solid.is_inside(c + d * (P.FOOT_R - 0.2))
            assert not cap.solid.is_inside(c + d * (P.FOOT_R + 0.2))


def test_cap_walls_at_least_2mm(cap):
    """Along rays from the foot axis: TPU from the outer surface to FOOT_CAP_WALL_MIN in, round the
    tip and the sleeve (clear of the cross-bolt's head hole)."""
    assert P.FOOT_CAP_WALL_MIN == pytest.approx(2.0)                    # the brief's cap rule
    probes = cap_mod.wall_probes()
    assert len(probes) == (5 * 8 + 2 * 8) * 3
    assert probe_misses(cap, probes) == []


def test_cap_press_fits_the_spigot(cap):
    """The socket is the shank's spigot grown by FIT_PRESS (diametral): a press fit once printed. The cross-bolt's head
    has its room with TPU round it, and the cap closes the nut's channel (foot_cap.fit_problems)."""
    assert cap_mod.fit_problems() == []


def test_cap_bolt(shank, cap):
    """One M3 cross-bolt along the bed's normal: its head bears on a counterbore floor in the spigot (PETG), print-up
    (+y), and sits in the cap's hole under the cap's surface, retaining the cap; its nut sits in a side-loaded slot in
    the spigot, captured on both faces, the slot's channel closed by the cap once fitted (the head's room and the closed
    channel: test_cap_press_fits_the_spigot)."""
    head, nut = shank.datums["cap_bolt"], shank.nut_pockets[0]
    assert isinstance(nut, NutSlot)
    d = head.z_axis.direction                                            # head -> nut
    assert d.dot(sh.bed_plane().z_dir) == pytest.approx(1)              # along the bed's normal, toward the bed
    assert nut.z_axis.direction.dot(d) == pytest.approx(-1)
    off = nut.position - head.position
    assert (off - d * off.dot(d)).length == pytest.approx(0, abs=1e-6)  # coaxial
    grip = off.dot(d) - P.M3_NUT_DEPTH
    assert shank.screws == [screw_length(grip)]
    assert grip + P.M3_NUT_H + P.M3_PROTRUDE <= shank.screws[0] + 1e-9
    r_seat = (P.M3_CLEAR + P.M3_HEAD_D) / 4                              # under the head, beside the shank
    assert shank.solid.is_inside(_at(head, r_seat, 0, 0.5))              # PETG under the head
    assert P.TIBIA_CAP_BOLT_SEAT + P.M3_HEAD_H <= P.FOOT_R               # head under the cap's surface
    # the screw passes PETG either side of the nut
    for z in (P.TIBIA_CAP_BOLT_SEAT / 2, off.dot(d) + 0.5):
        assert shank.solid.is_inside(_at(head, P.M3_CLEAR / 2 + 0.5, 0, z))


def test_cap_nut_slot_runs_level_in_print(shank):
    """The cap bolt's nut slot runs out the back (-x), level in print: its roof is a flat bridge M3_NUT_AF across."""
    pl, nut = shank.print_location, shank.nut_pockets[0]
    run = (pl * nut * Location((1, 0, 0))).position - (pl * nut).position
    assert run.Z == pytest.approx(0, abs=1e-6)
    assert ((nut * Location((1, 0, 0))).position - nut.position).X == pytest.approx(-1)
    assert P.M3_NUT_AF <= P.PRINT_BRIDGE_MAX


def test_spigot_end_cone_at_45(shank):
    """The spigot's end cone runs at PRINT_OVERHANG_DEG to the foot axis round its +y half and both x sides."""
    r, zc = P.TIBIA_SPIGOT_R, tibia.foot_centre_z()
    c = math.cos(math.radians(P.PRINT_OVERHANG_DEG))
    for d in (Vector(0, 1, 0), Vector(1, 0, 0), Vector(-1, 0, 0)):
        m = (d - Vector(0, 0, 1)) * c                                    # the cone's outward normal
        for t in (0.3, 0.6):
            q = d * (r * (1 - t)) + Vector(0, 0, zc - r * t)
            assert shank.solid.is_inside(q - m * 0.3), (tuple(d), t)
            assert not shank.solid.is_inside(q + m * 0.3), (tuple(d), t)


def test_bed_plane_touches_the_seam_and_the_spigot_flat(shank):
    """The shank's bed plane carries its horn-side face from the seam to the spigot's flat: in print both lie on the
    bed, and nothing stands proud of it."""
    bp, pl = sh.bed_plane(), shank.print_location
    bed_y = lambda z: bp.origin.Y - bp.z_dir.Z / bp.z_dir.Y * (z - bp.origin.Z)  # noqa: E731
    assert shank.solid.moved(pl).bounding_box().min.Z == pytest.approx(0, abs=1e-6)
    for z in (-P.TIBIA_JOINT_S - 3.0, tibia.shoulder_z() - 2.0, tibia.foot_centre_z() + 1.0):   # the top block
        q = Vector(0, bed_y(z), z)                                       # on the bed plane, on the foot axis's plane
        assert (pl * Location(tuple(q))).position.Z == pytest.approx(0, abs=1e-6)
        assert shank.solid.is_inside(q - bp.z_dir * 0.3) and not shank.solid.is_inside(q + bp.z_dir * 0.3), z
