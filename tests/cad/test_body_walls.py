"""The closed box's wall layout (cad.body_walls): the walls, W3's door, the arches, the bolt points and their bosses,
and their lattice webs."""
import math

import pytest
from build123d import Align, Box, Face, Location, Vector, Wire, extrude

from cad import body, body_walls
from cad import params as P
from cad import vendor_parts
from cad.part import BuiltPart, overhangs
from cad.parts import body_top
from cad.parts.femur import _box

Z_FOOT, Z_TOP = body.bottom_z()[1], body.top_z()[0]      # the walls stand from the floor's top to the top plate


def _along(w, x, y):
    return x if w.along_x else y


def _holds(w, boss) -> bool:
    """Ruling 18: a foot bolt bolts every wall its boss straddles (the boss spans the wall's centre line), its point
    within the wall's span +- BODY_WALL_T, so a junction's bolt counts for each wall."""
    b = boss.point
    lo, hi = (boss.y0, boss.y1) if w.along_x else (boss.x0, boss.x1)
    s0, s1 = w.span
    return lo <= w.line <= hi and s0 - P.BODY_WALL_T <= _along(w, b.x, b.y) <= s1 + P.BODY_WALL_T


def _cleared(arch) -> list[float]:
    """The tops (body z) of the leads and servo pads an arch passes over: what meets its wall's footprint, foot to
    top, within the arch's span."""
    obstacles = [k.shape for k in body.keep_out_parts() + body.component_keep_outs()
                 if k.name.endswith(("_body_lead", "_deck_lead"))]
    obstacles += [s for label, s, _ in body.body_solids() if label.startswith("body_servo_pad_")]
    tops = []
    for w in body_walls.walls():
        if w.name != arch.wall:
            continue
        x0, x1, y0, y1 = (arch.s0, arch.s1, w.y0, w.y1) if w.along_x else (w.x0, w.x1, arch.s0, arch.s1)
        box = _box(x0, x1, y0, y1, Z_FOOT, Z_TOP)
        for s in obstacles:
            common = box & s
            if common is not None and common.volume > P.CLEAR_VOL:
                tops.append(common.bounding_box().max.Z)
    return tops


# --- the brief's tests ---

def test_layout_has_no_problems():
    assert body_walls.layout_problems() == []


def test_walls_mirror():
    names = [w.name for w in body_walls.walls()]
    assert names.count("W1") == 2 and names.count("W3") == 1 and len(names) == 18


def test_arches_only_where_the_concept_needs_them():     # openings that overlap on one wall merge into one arch
    a = body_walls.arches()
    assert {x.wall for x in a} == {"W1", "W4"} and len(a) == 4
    for x in a:            # Ruling 15: body z, BODY_ARCH_CLEAR over the highest lead or pad it passes over
        tops = _cleared(x)
        assert tops, x
        run = max(0.0, x.s1 - x.s0 - P.PRINT_TEARDROP_MIN_D) / 2     # a roof wider than a bridge rises at 45 deg
        rise = run / math.tan(math.radians(P.PRINT_OVERHANG_DEG))
        assert max(tops) + P.BODY_ARCH_CLEAR - 1e-6 <= x.z_top <= max(tops) + P.BODY_ARCH_CLEAR + rise + 1e-6, x


def test_door_passes_the_xt60_pair():
    assert body_walls.door() == pytest.approx((-33.0, -5.0))


@pytest.mark.parametrize("wall", body_walls.walls(), ids=lambda w: f"{w.name}_x{w.x0:g}..{w.x1:g}_y{w.y0:g}..{w.y1:g}")
def test_foot_bolts_every_50_mm(wall):
    """Along each stretch of the wall (W3's two, either side of its door): foot points at most BODY_WALL_BOLT_PITCH
    apart and one within BODY_WALL_BOSS[0] of each end. Ruling 17's one exception: W3's +y stretch has the IMU in front
    of it and the battery rail behind, so no boss stands at its door end; from where one would (flush with the door,
    BODY_WALL_BOSS[0] / 2 past its edge) to its first boss is held to BODY_WALL_BOLT_PITCH instead."""
    feet = [b for b in body_walls.bosses() if b.point.kind == "foot" and _holds(wall, b)]
    s0, s1 = wall.span
    stretches = [(s0, s1)]
    if wall.name == "W3":
        d0, d1 = body_walls.door()
        stretches = [(s0, d0), (d1, s1)]
    for a, b in stretches:
        s = sorted(_along(wall, f.point.x, f.point.y) for f in feet
                   if a - P.BODY_WALL_T <= _along(wall, f.point.x, f.point.y) <= b + P.BODY_WALL_T)
        assert s, (a, b)
        assert all(q - p <= P.BODY_WALL_BOLT_PITCH + 1e-6 for p, q in zip(s, s[1:])), s
        assert b - s[-1] <= P.BODY_WALL_BOSS[0] + 1e-6, s
        if wall.name == "W3" and a == body_walls.door()[1]:
            assert s[0] - (a + P.BODY_WALL_BOSS[0] / 2) <= P.BODY_WALL_BOLT_PITCH + 1e-6, s
        else:
            assert s[0] - a <= P.BODY_WALL_BOSS[0] + 1e-6, s


def test_deck_posts_bolt_into_w5_and_w6():
    for x, y in P.DECK_POSTS:
        assert any(b.kind == "deck" and b.wall in ("W5", "W6") and (b.x, b.y) == (x, y)
                   for b in body_walls.bolt_points())


def test_imu_clears_w3():
    """The BNO085's box at COMPONENT_POS is 1.5 mm ahead of W3's front face (x -9)."""
    imu = vendor_parts.load("bno085").solid.moved(body.component_location("bno085")).bounding_box()
    w3 = next(w for w in body_walls.walls() if w.name == "W3")
    assert imu.min.X - w3.x1 == pytest.approx(1.5, abs=1e-3)


# --- the rulings' bosses (16-18) ---

def test_bosses_at_the_foot_and_under_the_plate():
    """Foot bolts have foot bosses; the deck posts' and W4's spare bolts have bosses under the top plate. Each nut
    slot's channel runs along x or y on its boss's free side (Rulings 21, 22), and its boss keeps the slot's walled hex
    round it: BODY_WALL_BOSS (12 x 12) where the channel runs across the wall, BODY_WALL_BOSS_MIN (11.32 along the
    channel, 9.8 across it) where it runs along it, as BODY_WALL_BOSS has no room there. Those are the two W1/W3
    corners (Ruling 17: along W3, out across W1, each straddling both walls) and on each W4 its rear end's bolt (the
    rear servo ahead of it, the idler arm outboard) and its middle one (the rear servo's pad behind it, the corner
    leg's riser outboard), with the spare bolts over them."""
    bosses = body_walls.bosses()
    assert {b.point.kind for b in bosses} == {"foot", "deck", "spare"}
    assert sum(b.point.kind == "spare" for b in bosses) == 2 * P.BODY_SPARE_BOLTS
    small = []
    for b in bosses:
        cx, cy = b.point.channel
        assert (abs(cx), abs(cy)) in ((1, 0), (0, 1)), b
        size = (b.x1 - b.x0, b.y1 - b.y0)
        if sorted(size) == pytest.approx(sorted(P.BODY_WALL_BOSS_MIN)):
            small.append(b)
            assert size[0 if cx else 1] == pytest.approx(max(P.BODY_WALL_BOSS_MIN)), b    # the long way along it
        else:
            assert size == pytest.approx(P.BODY_WALL_BOSS), b
    kinds = sorted((b.point.wall, b.point.kind) for b in small)
    assert kinds == sorted([("W3", "foot")] * 2 + [("W4", "foot")] * 4 + [("W4", "spare")] * 4)
    for b in small:
        if b.point.wall == "W3":
            assert all(any(_holds(w, b) for w in body_walls.walls() if w.name == n) for n in ("W1", "W3")), b


def test_walls_print_without_supports():
    """Walls-up, as body_top prints (on its top face): the arches' roofs face up, the foot bosses' shoulders slope at
    PRINT_OVERHANG_DEG and the top bosses stand on the plate, so nothing overhangs (Ruling 16)."""
    solid = body_walls.solid()
    turn = Location((0, 0, 0), (180, 0, 0))
    bb = solid.moved(turn).bounding_box()
    part = BuiltPart(name="body_walls", solid=solid, material="PETG", print_class="frame",
                     print_location=Location((-bb.min.X, -bb.min.Y, -bb.min.Z)) * turn, datums={}, screws=[], nuts=0,
                     nut_pockets=[])
    assert overhangs(part) == []


# --- Task 7: the lattice webs ---

def _opening(w, face):
    """A lattice opening (a Face in the wall's plane: X along the wall, Y body z) as the prism it cuts through the
    wall, body frame."""
    pts = [(v.X, v.Y) for v in face.vertices()]
    cs, cz = sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts)
    pts.sort(key=lambda p: math.atan2(p[1] - cz, p[0] - cs))
    a0 = w.y0 if w.along_x else w.x0
    loop = [Vector(s, a0, z) if w.along_x else Vector(a0, s, z) for s, z in pts]
    d = (0.0, 1.0, 0.0) if w.along_x else (1.0, 0.0, 0.0)
    return extrude(Face(Wire.make_polygon(loop, close=True)), amount=P.BODY_WALL_T, dir=d)


def _channel_box(boss):
    """The 10 mm past a boss's face that its nut channel keeps free (tests/cad/test_body.py's channel test)."""
    p = boss.point
    slot = body_top.wall_nut_slot(p)
    d = slot.x_axis.direction
    reach = {(1, 0): boss.x1 - p.x, (-1, 0): p.x - boss.x0, (0, 1): boss.y1 - p.y,
             (0, -1): p.y - boss.y0}[(round(d.X), round(d.Y))]
    return Box(10.0, P.M3_NUT_AF, P.M3_NUT_DEPTH, align=(Align.MIN, Align.CENTER, Align.MIN)).moved(
        slot * Location((reach, 0, 0)))


def _clear_wall_caches():
    for f in (body_walls._pieces, body_walls.solid, body_top.build):
        f.cache_clear()


def test_lattice_prints_without_supports():
    assert overhangs(body_top.build()) == []


def test_lattice_struts_and_keep_zones():
    """Every pair of openings in a wall is BODY_LATTICE_STRUT apart across the 45 deg strut between them (their gap is
    the strut's width x sqrt 2). Every opening is BODY_LATTICE_KEEP from each boss (its shoulder and its nut channel's
    way out included), the wall's ends, the walls that meet it, its arches and W3's door, and BODY_LATTICE_RIM inside
    its top and foot. Its edges slope at 45 deg to z (PRINT_OVERHANG_DEG)."""
    k = P.BODY_LATTICE_KEEP - 1e-6
    bosses = [(b, body_walls._boss_solid(b), _channel_box(b)) for b in body_walls.bosses()]
    walls = body_walls.walls()
    total = 0
    for w in walls:
        faces = body_walls.lattice_openings(w)
        total += len(faces)
        cuts = [_opening(w, f) for f in faces]
        s0, s1 = w.span
        box = _box(w.x0, w.x1, w.y0, w.y1, Z_FOOT, Z_TOP)
        meets = [v for v in walls if v != w and _box(v.x0, v.x1, v.y0, v.y1, Z_FOOT, Z_TOP).distance_to(box) < 1e-6]
        for f, cut in zip(faces, cuts):
            bb = f.bounding_box()
            assert bb.min.X >= s0 + k and bb.max.X <= s1 - k, (w, bb)                  # the wall's ends
            assert bb.min.Y >= Z_FOOT + P.BODY_LATTICE_RIM - 1e-6, (w, bb)               # its foot and top strips
            assert bb.max.Y <= Z_TOP - P.BODY_LATTICE_RIM + 1e-6, (w, bb)
            for e in f.edges():
                d = (e.end_point() - e.start_point()).normalized()
                assert abs(abs(d.Y) - math.sin(math.radians(45))) < 1e-6, (w, e)
            for b, boss, channel in bosses:
                assert cut.distance_to(boss) >= k, (w, b)
                assert cut.distance_to(channel) >= k, (w, b, "channel")
            for v in meets:
                assert cut.distance_to(_box(v.x0, v.x1, v.y0, v.y1, Z_FOOT, Z_TOP)) >= k, (w, v)
            for a in body_walls.arches():
                if a.wall == w.name and a.s0 < s1 and s0 < a.s1:
                    x0, x1, y0, y1 = (a.s0, a.s1, w.y0, w.y1) if w.along_x else (w.x0, w.x1, a.s0, a.s1)
                    assert cut.distance_to(_box(x0, x1, y0, y1, Z_FOOT, a.z_top)) >= k, (w, a)
            if w.name == "W3":
                d0, d1 = body_walls.door()
                assert bb.max.X <= d0 - k or bb.min.X >= d1 + k, (w, bb)
        for i, a in enumerate(cuts):
            for b in cuts[i + 1:]:
                assert a.distance_to(b) >= P.BODY_LATTICE_STRUT * math.sqrt(2) - 1e-6, w
    assert total > 0


def test_lattice_lightens_the_walls(monkeypatch):
    """body_top with the lattice is over 2.5 % lighter than with every wall's lattice flag off (2.9 % measured at
    CELL 20, KEEP 3, Ruling 29). The plan's 15 % is out of reach: one row of diamonds at mid-height opens at most
    ~29 % of a wall's face (CELL <= 38 - 2 x RIM = 26, pitch CELL + STRUT x sqrt 2), about 12 % of body_top even with
    no keep zones, and the walls are dense with bosses, junctions and arches."""
    on = body_top.build().solid.volume
    monkeypatch.setattr(P, "BODY_WALLS", tuple(e[:6] + (False,) for e in P.BODY_WALLS))
    _clear_wall_caches()
    try:
        off = body_top.build().solid.volume
    finally:
        monkeypatch.undo()
        _clear_wall_caches()
    assert on < 0.975 * off, (on, off)
