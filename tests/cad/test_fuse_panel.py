"""The fuse's access panel under the floor (spec 2026-12-02 section 4a; plan Task 8; BR4, BR30-BR32)."""
import math

import pytest
from build123d import Location, Vector

from cad import body
from cad import params as P
from cad import vendor_parts
from cad.fasteners import nut_wall_violations
from cad.part import overhangs
from cad.parts import body_bottom, fuse_panel
from cad.paths import hits
from hexapod.config import LEG_NAMES

Z_BOT_OUT, Z_BOT_IN = body.bottom_z()                  # the floor, -11.85 .. -4.85


def _fuse():
    return vendor_parts.load("fuse").solid.moved(body.component_location("fuse"))


def test_floor_between_the_openings():
    gap = body_bottom.fuse_opening().distance_to(body_bottom.xt60_opening())
    assert gap >= P.BODY_BOTTOM_RIM - 1e-6


def test_floor_round_the_notches():
    """BR31: each of the opening's tie notches keeps BODY_BOTTOM_RIM of floor to the nearest hole or opening (the
    panel's bolt holes, the XT60's opening), and M3_NUT_WALL to the nut pockets beside it."""
    fx, fy, *_ = P.COMPONENT_POS["fuse"]
    half = P.VENDOR["fuse"].size[1] / 2
    for sy in (-1, 1):
        notch = body._rect(fx - P.FUSE_PANEL_NOTCH[0] / 2 - P.FIT_SLIP, fx + P.FUSE_PANEL_NOTCH[0] / 2 + P.FIT_SLIP,
                           *sorted((fy + sy * half, fy + sy * (half + P.FUSE_PANEL_NOTCH[1] + P.FIT_SLIP))))
        assert notch.distance_to(body_bottom.xt60_opening()) >= P.BODY_BOTTOM_RIM
        for x, y in fuse_panel.bolt_points():
            assert notch.distance_to(Vector(x, y, 0)) >= P.BODY_BOTTOM_RIM + P.M3_CLEAR / 2, (sy, x, y)
            assert notch.distance_to(Vector(x, y, 0)) >= P.M3_NUT_AF / 2 + P.M3_NUT_WALL, (sy, x, y)


def test_panel_closes_the_opening_and_bears_on_its_edge():
    panel = fuse_panel.build().solid
    bb = panel.bounding_box()
    assert bb.max.Z == pytest.approx(P.BODY_FLOOR_TOP_Z)                       # the plug's top, flush
    assert bb.min.Z == pytest.approx(Z_BOT_OUT - P.FUSE_PANEL_T)
    assert bb.min.Z >= P.BODY_FLOOR                                            # nothing below the floor line
    # just inside the opening's edge, mid-floor height, all round: panel (the plug bears on the edge)
    z = (Z_BOT_OUT + Z_BOT_IN) / 2
    edge = body_bottom.fuse_opening().outer_wire()
    n, misses = 200, []
    for k in range(n):
        p = edge.position_at(k / n)
        inward = [Vector(p.X + dx, p.Y + dy, 0) for dx in (0.25, 0, -0.25) for dy in (0.25, 0, -0.25)]
        q = next(v for v in inward if body_bottom.fuse_opening().distance_to(v) == 0
                 and edge.distance_to(v) >= 0.2)
        if not panel.is_inside(Vector(q.X, q.Y, z)):
            misses.append((round(q.X, 2), round(q.Y, 2)))
    assert misses == []
    # a MIN_WALL ring of plug inside the opening's edge, under the floor's full height, all round
    ring = body.prism(body_bottom.fuse_opening(), Z_BOT_OUT + 0.1, Z_BOT_IN - 0.1)
    assert hits(ring, panel) > 0
    assert body.body_solid_overlaps() == []


def test_panel_bolts():
    pts = fuse_panel.bolt_points()
    assert len(pts) >= 4
    # going round the opening (by angle about its centre), each bolt's distance to the next
    c = body_bottom.fuse_opening().center()
    ring = sorted(pts, key=lambda p: math.atan2(p[1] - c.Y, p[0] - c.X))
    steps = [math.dist(a, b) for a, b in zip(ring, ring[1:] + ring[:1])]
    assert max(steps) <= P.FUSE_PANEL_BOLT_PITCH, steps
    panel, bottom = fuse_panel.build(), body_bottom.build()
    z_under = Z_BOT_OUT - P.FUSE_PANEL_T
    for x, y in pts:
        assert not body_bottom.fuse_opening().distance_to(Vector(x, y, 0)) == 0       # in the floor, not the opening
        seat = body.head_seat(panel.solid, x, y, z_under - 1.0, up=True)
        assert seat == pytest.approx(z_under + P.M3_HEAD_H, abs=0.06), (x, y)    # flush
        assert not panel.solid.is_inside(Vector(x, y, z_under + P.FUSE_PANEL_T - 0.5))   # the hole
        assert not bottom.solid.is_inside(Vector(x, y, (Z_BOT_OUT + Z_BOT_IN) / 2))       # through the floor
        assert not bottom.solid.is_inside(Vector(x + 2.0, y, Z_BOT_IN - 0.5))             # its nut's pocket
    pockets = [p for p in bottom.nut_pockets
               if any(math.dist((p.position.X, p.position.Y), q) < 1e-6 for q in pts)]
    assert len(pockets) == len(pts)
    for p in pockets:
        assert p.position.Z == pytest.approx(Z_BOT_IN)                         # opening on the floor's top face
        assert tuple(p.z_axis.direction) == pytest.approx((0, 0, -1))          # down into it
    assert nut_wall_violations(bottom.solid, pockets) == []
    assert panel.screws and len(panel.screws) == len(pts) and panel.nuts == 0


def test_panel_counterbores_and_tie_slots_keep_min_wall():
    """MIN_WALL of panel round each bolt head's counterbore (cad.fasteners.counterbore: M3_HEAD_D + FIT_SLIP across)
    to the panel's edge, which its own params and the wall foot bolts' cuts set apart; and round each tie slot to its
    tab's edge (the plug: the fuse's seat FIT_SLIP / 2 inside the opening)."""
    edge = fuse_panel.outline().outer_wire()
    for x, y in fuse_panel.bolt_points():
        wall = edge.distance_to(Vector(x, y, 0)) - (P.M3_HEAD_D + P.FIT_SLIP) / 2
        assert wall >= P.MIN_WALL, (x, y, wall)
    plug = body_bottom.fuse_seat(P.FIT_SLIP / 2).outer_wire()
    for slot in fuse_panel.tie_slots():
        assert slot.distance_to(plug) >= P.MIN_WALL, (slot.center(), slot.distance_to(plug))


def test_panel_bolts_clear_of_the_idler_arms():
    """Review Focus 3: no panel bolt's head (and a mm round it) lies where a bracket's idler arm sweeps under the
    bottom plate, so each is reached with the legs on."""
    for x, y in fuse_panel.bolt_points():
        for n in LEG_NAMES:
            assert not body.under_horn_arm((body.hip_location(n).inverse() * Location((x, y, 0))).position,
                                           P.M3_HEAD_D / 2 + 1.0), (x, y, n)


def test_panel_clear_of_the_wall_bolts_the_xt60_and_the_arm_pad():
    """BR32: the panel leaves every wall foot bolt's head reachable (M3_HEAD_D / 2 + MIN_WALL round it), keeps
    off the XT60's opening and the arm pad's footprint."""
    panel = fuse_panel.build().solid
    for x, y in body_bottom.wall_bolt_holes():
        assert fuse_panel.outline().distance_to(Vector(x, y, 0)) >= P.M3_HEAD_D / 2 + P.MIN_WALL - 1e-6, (x, y)
    assert hits(body.prism(body_bottom.xt60_opening(), P.BODY_FLOOR, Z_BOT_IN), panel) < P.CLEAR_VOL
    assert panel.bounding_box().max.X <= P.ARM_PAD_X - P.ARM_PAD_HALF + 1e-6


def test_panel_drops_out_with_the_fuse():
    """Review Focus 5: the panel and the fuse on it lowered 0 .. 30 mm in 2 mm steps meet no other body solid or
    keep-out (the bottom plate included)."""
    panel, fuse = fuse_panel.build().solid, _fuse()
    others = [(label, s) for label, s, _ in body.body_solids() if label not in ("fuse_panel", "fuse")]
    others += [(k.name, k.shape) for k in body.keep_out_parts() + body.component_keep_outs()]
    bad = []
    for d in range(0, 31, 2):
        down = Location((0, 0, -d))
        for moving in (panel.moved(down), fuse.moved(down)):
            bad += [(d, label) for label, o in others if hits(moving, o) >= P.CLEAR_VOL]
    assert bad == []


def test_fuse_rides_on_the_panel():
    panel = fuse_panel.build().solid
    fb = _fuse().bounding_box()
    assert fb.min.Z == pytest.approx(P.BODY_FLOOR_TOP_Z)
    fx, fy, *_ = P.COMPONENT_POS["fuse"]
    for x, y in ((fb.min.X + 1, fb.min.Y + 1), (fb.max.X - 1, fb.max.Y - 1), (fx - 10, fy), (fx + 10, fy)):
        assert panel.is_inside(Vector(x, y, P.BODY_FLOOR_TOP_Z - 0.5)), (x, y)     # under the fuse: plug
    slots = fuse_panel.tie_slots()
    assert len(slots) == 2
    ys = sorted(s.center().Y for s in slots)
    assert ys[0] < fb.min.Y and ys[1] > fb.max.Y                               # either side of the fuse
    for s in slots:
        c = s.center()
        assert s.distance_to(body._rect(fb.min.X, fb.max.X, fb.min.Y, fb.max.Y)) == pytest.approx(P.DECK_TIE_GAP)
        assert body_bottom.fuse_opening().distance_to(c) == 0                  # in a tab, inside the opening
        for z in (Z_BOT_OUT - P.FUSE_PANEL_T + 0.2, Z_BOT_OUT - 1.0, P.BODY_FLOOR_TOP_Z - 0.2):
            assert not panel.is_inside(Vector(c.X, c.Y, z)), (c, z)            # through the panel
        bb = s.bounding_box()
        assert (bb.size.X, bb.size.Y) == pytest.approx((P.FEMUR_TIE_SLOT[1], P.FEMUR_TIE_SLOT[0]))


def test_fuse_panel_prints_and_its_bom():
    part = fuse_panel.build()
    assert part.name == "fuse_panel" and part.material == P.BODY_MATERIAL and part.print_class == "frame"
    assert overhangs(part) == []
    bb = part.solid.moved(part.print_location).bounding_box()
    assert bb.min.Z == pytest.approx(0.0)
    assert part.solid.moved(part.print_location).faces().sort_by().first.area > 0    # on its underside


def test_python_m_cad_body_shows_the_panel(monkeypatch, capsys, tmp_path):
    """`python -m cad.body` draws every printed body part in a colour of its own, the fuse panel's too, and prints
    each one's size and mass, the fuse panel's included (the renders and the legs' height are stubbed: slow)."""
    printed = {kind for *_, kind in body.body_parts() if kind.startswith("printed:")}
    assert "printed:fuse_panel" in printed
    assert all(body.colour(kind) != body._OTHER_RGBA for kind in printed)
    monkeypatch.setattr(body, "render", lambda out_dir: [])
    monkeypatch.setattr(body, "leg_max_z", lambda: 0.0)
    assert body.main(["--out", str(tmp_path)]) == 0
    assert "fuse_panel: bbox" in capsys.readouterr().out
